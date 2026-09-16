/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/replay.h                                                           */
/*                                                                            */
/*  The localization black box: everything that went INTO odometry and MCL     */
/*  during a run, written to the SD card, so the whole thing can be re-run on  */
/*  a laptop afterwards with different numbers in it.                          */
/*                                                                            */
/*  WHY THIS AND NOT mcl_log. mcl_log prints what the filter DECIDED. That     */
/*  tells you the estimate wandered; it cannot tell you what it would have     */
/*  done with mcl_sigma_in at 1.5, because the evidence has already been       */
/*  reduced to an answer. Tuning a particle filter by re-driving the run and   */
/*  hoping the same thing goes wrong is not tuning, it is waiting.             */
/*                                                                            */
/*  So this logs INPUTS: the odometry delta with the filter's own corrections  */
/*  already subtracted, the heading, and the four wall sensors RAW -- before   */
/*  any gate. Ungated on purpose: which beams the gates threw away is one of   */
/*  the things worth changing offline, so the log cannot be allowed to have    */
/*  made that decision already.                                                */
/*                                                                            */
/*  It also logs the raw tracking-wheel and drive encoder counts, which the    */
/*  filter itself never looks at. That is what makes this an ODOMETRY capture  */
/*  as well: tools/replay-mcl.py can re-integrate the pose from the wheels and */
/*  compare it against the pose the robot actually had, which is how you tell  */
/*  a localization problem from a tracking-wheel problem.                      */
/*                                                                            */
/*  AND it logs what the firmware's own filter produced from those same        */
/*  inputs, plus the RNG state at the top of every update. That pair is the    */
/*  reason to believe the offline port at all: run it with the logged          */
/*  parameters and the logged RNG and it must reproduce the logged estimate    */
/*  exactly. `replay-mcl.py --verify` does precisely that. A port that has     */
/*  quietly drifted from mcl.cpp is worse than no port.                        */
/*                                                                            */
/*  Gated by `mcl_replay_log` in config/tuning.cpp. No card, no flag, no cost  */
/*  beyond one branch per update.                                             */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MOTION_REPLAY_H__
#define __MOTION_REPLAY_H__

#include <stdint.h>

namespace replay {

// What ended this update. The offline replay has to take the same branch the
// firmware took, and several of them exit before the filter does any work.
enum Event {
  EV_UPDATE = 0,    // a normal, complete update
  EV_NO_BEAMS = 1,  // every sensor failed the gates; the cloud coasted
  EV_JUMP = 2,      // the pose moved further than a robot can; re-seeded
  EV_LOST = 3,      // whole cloud stuck at the outlier floor; re-seeded wide
  EV_COLLAPSE = 4   // total weight underflow; re-seeded wide
};

// One filter update, from the inputs it saw to the answer it gave.
struct Sample {
  double t_ms;
  double dt_s;

  // ---- Filter inputs ----
  // The odometry delta with MCL's own corrections already removed -- the
  // motion the cloud is supposed to follow. See the correction ledger in
  // mcl.cpp; getting this wrong offline reproduces the exact bug the ledger
  // exists to prevent.
  double motion_dx, motion_dy;
  double pose_x, pose_y;      // the fused pose this update ran against
  double heading_deg;
  double omega_deg_s;

  // Wall sensors, in WS_FRONT / WS_RIGHT / WS_BACK / WS_LEFT order, RAW:
  // detected flag and inches, straight off the device, no gate applied.
  int det[4];
  double dist_in[4];

  // ---- Raw odometry, for re-integrating the pose offline ----
  double vert_deg, horiz_deg;   // tracking wheels
  double left_deg, right_deg;   // drive encoder group averages
  double imu_rot_deg;           // the free-running accumulator, not .heading()

  // ---- What the firmware's filter did with all of the above ----
  double est_x, est_y;
  double neff;
  int beams;
  double fix_dx, fix_dy;   // correction posted into the pose, 0 if none

  // RNG state at the TOP of this update, before any draw. The hook that lets
  // the offline port run in lockstep instead of merely nearby.
  uint32_t rng;

  int event;   // one of Event
};

// Open a capture for this run. Writes the header and a full parameter block --
// every constant the offline replay needs, read from the live tuning globals,
// so a capture is self-describing and a laptop never has to be told which
// build it came from. No-op unless mcl_replay_log is set and a card is in.
void begin(const char* label);

// True while a capture is open. Callers use it to skip gathering inputs they
// would otherwise have to go and read.
bool active();

// Record a (re)seed of the particle cloud: where, how wide, and the RNG state
// going in. The offline port replays the same scatter from this.
void logSeed(double x, double y, double spread_in, uint32_t rng_before,
             const char* why);

void logUpdate(const Sample& s);

// Flush and close. Called when MCL is disabled, and safe to call when nothing
// is open.
void end();

}  // namespace replay

#endif  // __MOTION_REPLAY_H__
