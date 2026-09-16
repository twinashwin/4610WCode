/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/replay.cpp                                                         */
/*                                                                            */
/*  See motion/replay.h for why this exists. This file is the format.          */
/*                                                                            */
/*  THE FILE IS A CONTRACT with tools/replay-mcl.py. Three kinds of line:      */
/*                                                                            */
/*    #p <name> <value>     one tuning constant, read live at begin()          */
/*    #seed <x> <y> <spread> <rng> <why>                                       */
/*    <csv>                 one update, columns named by the `t_ms,...` header */
/*                                                                            */
/*  Everything the replay needs is in the file, including the geometry and the */
/*  gains, because the laptop that reads it six weeks later will not have this */
/*  build of config/tuning.cpp and should not need it.                         */
/*                                                                            */
/*  ADDING A COLUMN: append it, never insert. The reader indexes by header     */
/*  name, so appending is free and reordering is not.                          */
/*                                                                            */
/*  COST. One Writer flush per ~2 KB, which at 40 ms updates and ~200 bytes a  */
/*  line is one flash write every ten updates, on the MCL task -- not on any   */
/*  control loop. The task's own budget already absorbs a millisecond of       */
/*  filter time per update; a flush of the same order lands in the same place. */
/*  It is still a debug feature: leave mcl_replay_log false for a match.       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "motion/internal.h"
#include "motion/replay.h"
#include "sdcard.h"
#include <stdio.h>

namespace replay {

static sd::Writer w;
static bool open_now = false;

bool active() { return open_now; }

// One parameter line. A macro so the name in the file is literally the name in
// the source -- a hand-typed string is a rename away from lying.
#define P(name) w.line("#p %s %.9g", #name, (double)(name))

void begin(const char* label) {
  end();
  if (!mcl_replay_log) return;
  int idx = sd::runIndex();
  if (idx <= 0) return;   // no card

  char fname[16];
  snprintf(fname, sizeof(fname), "MCL%05d.CSV", idx);

  // Truncate the first time this session, append after that. A routine that
  // turns MCL off and on again -- around a section where the walls are
  // blocked, say -- gets both stretches in one file instead of losing the
  // first one to the second open.
  static bool opened_before = false;
  if (!w.open(fname, !opened_before)) return;
  opened_before = true;
  open_now = true;

  w.line("#run %s", label ? label : "");
  w.line("#battery %.2f", Brain.Battery.voltage(volt));

  // ---- The filter's own knobs ----
  P(mcl_particles);
  P(mcl_update_msec);
  P(mcl_noise_per_in);
  P(mcl_noise_per_deg);
  P(mcl_noise_floor_in);
  P(mcl_sigma_in);
  P(mcl_sigma_slope);
  P(mcl_outlier_floor);
  P(mcl_max_range_in);
  P(mcl_max_incidence_deg);
  P(mcl_corner_margin_in);
  P(mcl_gate_short_in);
  P(mcl_gate_long_in);
  P(mcl_resample_neff_frac);
  P(mcl_inject_frac);
  P(mcl_inject_spread_in);
  P(mcl_bad_updates_reseed);
  P(mcl_gain);
  P(mcl_max_step_in);
  P(mcl_seed_spread_in);
  P(mcl_reseed_jump_in);

  // ---- Geometry the ray-cast and the cone model need ----
  P(field_half_size);
  P(wall_reset_cone_half_angle_deg);

  // ---- Odometry, so the pose can be re-integrated from the wheels ----
  P(using_horizontal_tracker);
  P(using_vertical_tracker);
  P(horizontal_tracker_diameter);
  P(vertical_tracker_diameter);
  P(horizontal_tracker_dist_from_center);
  P(vertical_tracker_dist_from_center);
  P(wheel_distance_in);
  P(distance_between_wheels);
  P(odom_heading_epsilon_rad);
  P(odom_min_delta_in);
  // The odometry loop runs at motion_tick_msec while this capture samples at
  // mcl_update_msec, so an offline re-integration of the wheels is a coarser
  // arc approximation than the robot's own. Recorded so the tool can say by
  // how much rather than the reader having to guess.
  P(motion_tick_msec);

  // ---- The sensor table, in the column order the CSV uses ----
  // Emitted from motion::wallSensorConfig() rather than from the four pairs of
  // globals, so the log cannot disagree with the code about which offset
  // belongs to which beam.
  static const char* const ws_name[motion::WS_COUNT] = {"front", "right",
                                                        "back", "left"};
  for (int s = 0; s < motion::WS_COUNT; s++) {
    motion::WallSensorConfig c = motion::wallSensorConfig(s);
    w.line("#sensor %d %s %.6g %.6g %.6g", s, ws_name[s], c.off_x, c.off_y,
           c.angle_offset_deg);
  }

  w.line("t_ms,dt_s,mdx,mdy,px,py,h,omega,"
         "det0,d0,det1,d1,det2,d2,det3,d3,"
         "vert_deg,horiz_deg,left_deg,right_deg,imu_deg,"
         "est_x,est_y,neff,beams,fix_dx,fix_dy,rng,event");
}

#undef P

void logSeed(double x, double y, double spread_in, uint32_t rng_before,
             const char* why) {
  if (!open_now) return;
  w.line("#seed %.4f %.4f %.4f %u %s", x, y, spread_in,
         (unsigned)rng_before, why ? why : "");
}

void logUpdate(const Sample& s) {
  if (!open_now) return;
  // PRECISION IS PART OF THE CONTRACT. `replay-mcl.py --verify` re-runs this
  // filter offline and checks it reproduces est_x/est_y, so anything that
  // feeds the estimate has to be written to more digits than the check's
  // tolerance. Heading is the tight one: at 40 in of range, a thousandth of a
  // degree is already 7e-4 in of predicted distance.
  w.line("%.0f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.2f,"
         "%d,%.3f,%d,%.3f,%d,%.3f,%d,%.3f,"
         "%.3f,%.3f,%.3f,%.3f,%.4f,"
         "%.4f,%.4f,%.3f,%d,%.4f,%.4f,%u,%d",
         s.t_ms, s.dt_s, s.motion_dx, s.motion_dy, s.pose_x, s.pose_y,
         s.heading_deg, s.omega_deg_s,
         s.det[0], s.dist_in[0], s.det[1], s.dist_in[1],
         s.det[2], s.dist_in[2], s.det[3], s.dist_in[3],
         s.vert_deg, s.horiz_deg, s.left_deg, s.right_deg, s.imu_rot_deg,
         s.est_x, s.est_y, s.neff, s.beams, s.fix_dx, s.fix_dy,
         (unsigned)s.rng, s.event);
}

void end() {
  if (!open_now) return;
  open_now = false;
  w.close();
  printf("# replay capture closed: %s, %ld bytes\n", w.filename(),
         (long)w.written());
}

}  // namespace replay
