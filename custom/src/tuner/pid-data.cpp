/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/pid-data.cpp                                                        */
/*                                                                            */
/*  See tuner/pid-data.h. Output layout (read by tools/piddata.py):           */
/*                                                                            */
/*    #p name value          every setting the offline analysis needs         */
/*    #m n kind target rep batt_v start_x start_y start_h                      */
/*    d,n,t_ms,err,out,hout,L,R,x,y,h,vel,omega,l_rpm,r_rpm                   */
/*    ...one row per control tick...                                          */
/*    #e n reason elapsed_ms final_err overshoot settle_ms rows               */
/*                                                                            */
/*  NOTHING IS PLUGGED INTO THE BRAIN. Every tick is kept in RAM while the     */
/*  robot moves -- printing then would change the loop timing it measures.    */
/*  With piddata_print_each_move (default), each move is printed right after  */
/*  it ends, while the robot stands still, and reaches the Mac through the    */
/*  controller's USB cable and the radio. Otherwise everything waits for the  */
/*  end. Either way, when the moves are done the robot stops and waits: A on  */
/*  the controller (or a tap on the brain screen) prints the whole run again, */
/*  B ends the routine.                                                       */
/*                                                                            */
/*  Printing goes in small bursts (piddata_print_burst lines per 10 ms) so    */
/*  the brain's serial buffer is not overrun. The `rows` count in each #e     */
/*  line lets the reader spot any lines that were lost anyway.                */
/*                                                                            */
/*  err/out are the main PID's error and UNCLAMPED volts (degrees for a turn, */
/*  inches for a drive); L/R are the volts actually commanded after clamps    */
/*  and slew; vel/omega are the odometry thread's filtered robot speeds;      */
/*  l_rpm/r_rpm are the motors' own velocity readings. P, I and D are not     */
/*  logged -- they are rebuilt offline from err, t_ms and the #p gains.       */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "telemetry.h"
#include "tuner/pid-data.h"
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace tuner {

// ============================================================================
// Storage
// ============================================================================

struct Tick {
  float t, err, out, hout, L, R, x, y, h, vel, om, lr, rr;
};

struct Move {
  char kind[6];
  float target;
  int rep;
  float batt, x0, y0, h0;
  const char* reason;
  float elapsed, final_err, overshoot, settle;
  int first;  // index of its first tick
  int count;  // ticks kept
  int dropped;  // ticks that did not fit
};

static const int MAX_MOVES = 200;
static Move moves[MAX_MOVES];
static int move_n = 0;

// Allocated once, on the first run, and kept: piddata_max_ticks of them, or
// fewer if the brain will not give that much.
static Tick* ticks = nullptr;
static int tick_cap = 0;
static int tick_n = 0;

static bool capturing = false;
static double move_t0 = 0;

static void onTick(double err, double pid_out, double /*head_target*/,
                   double hout, double left_v, double right_v) {
  if (!capturing || move_n == 0) return;
  Move& m = moves[move_n - 1];
  if (tick_n >= tick_cap) { m.dropped++; return; }
  Tick& k = ticks[tick_n++];
  m.count++;
  k.t = Brain.timer(msec) - move_t0;
  k.err = err; k.out = pid_out; k.hout = hout; k.L = left_v; k.R = right_v;
  k.x = x_pos; k.y = y_pos; k.h = getInertialHeading();
  k.vel = robot_vel_in_s; k.om = robot_omega_deg_s;
  k.lr = left_chassis.velocity(rpm); k.rr = right_chassis.velocity(rpm);
}

static bool allocate() {
  if (ticks) return true;
  int want = piddata_max_ticks;
  while (want >= 1000) {
    ticks = (Tick*)malloc(sizeof(Tick) * want);
    if (ticks) { tick_cap = want; return true; }
    want /= 2;
  }
  return false;
}

// ============================================================================
// The moves
// ============================================================================

static bool beginMove(const char* kind, double target, int rep) {
  if (move_n >= MAX_MOVES) return false;
  Move& m = moves[move_n++];
  snprintf(m.kind, sizeof(m.kind), "%s", kind);
  m.target = target;
  m.rep = rep;
  m.batt = Brain.Battery.voltage(volt);
  m.x0 = x_pos; m.y0 = y_pos; m.h0 = getInertialHeading();
  m.reason = "(cut off)";
  m.elapsed = m.final_err = m.overshoot = 0;
  m.settle = -1;
  m.first = tick_n;
  m.count = 0;
  m.dropped = 0;
  move_t0 = Brain.timer(msec);
  capturing = true;
  return true;
}

static void printMove(int i);

static void endMove() {
  capturing = false;
  const telemetry::MoveStats& st = telemetry::lastMove();
  Move& m = moves[move_n - 1];
  m.reason = st.reason;
  m.elapsed = st.elapsed_msec;
  m.final_err = st.final_err;
  m.overshoot = st.peak_overshoot;
  m.settle = st.settle_msec;

  // Print it now, while the robot stands still, if asked to. The time spent
  // printing counts toward the pause.
  double t_end = Brain.timer(msec);
  if (piddata_print_each_move) printMove(move_n - 1);
  double spent = Brain.timer(msec) - t_end;
  if (spent < piddata_pause_msec) wait(piddata_pause_msec - spent, msec);
}

static int listCount(const double* list, int cap) {
  int n = 0;
  while (n < cap && list[n] > 0) n++;
  return n;
}

// ============================================================================
// Printing
// ============================================================================

// Every output line goes through here. After every piddata_print_burst lines,
// a 10 ms pause, so the serial buffer drains instead of overflowing.
static int burst_count = 0;
static void out(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vprintf(fmt, ap);
  va_end(ap);
  printf("\n");
  if (++burst_count >= piddata_print_burst) {
    burst_count = 0;
    wait(10, msec);
  }
}

static double battery_start = 0;

static void printParams() {
  out("#p battery_start %.3f", battery_start);
  out("#p turn_kp %.6g", turn_kp);
  out("#p turn_ki %.6g", turn_ki);
  out("#p turn_kd %.6g", turn_kd);
  out("#p distance_kp %.6g", distance_kp);
  out("#p distance_ki %.6g", distance_ki);
  out("#p distance_kd %.6g", distance_kd);
  out("#p heading_correction_kp %.6g", heading_correction_kp);
  out("#p heading_correction_ki %.6g", heading_correction_ki);
  out("#p heading_correction_kd %.6g", heading_correction_kd);
  out("#p turn_tolerance_deg %.6g", turn_tolerance_deg);
  out("#p turn_big_tolerance_scale %.6g", turn_big_tolerance_scale);
  out("#p turn_settle_rate_deg_s %.6g", turn_settle_rate_deg_s);
  out("#p turn_small_settle_msec %.6g", turn_small_settle_msec);
  out("#p turn_big_settle_msec %.6g", turn_big_settle_msec);
  out("#p turn_integral_range_deg %.6g", turn_integral_range_deg);
  out("#p turn_integral_max_volts %.6g", turn_integral_max_volts);
  out("#p drive_tolerance_in %.6g", drive_tolerance_in);
  out("#p drive_big_tolerance_scale %.6g", drive_big_tolerance_scale);
  out("#p drive_settle_rate_in_s %.6g", drive_settle_rate_in_s);
  out("#p drive_small_settle_msec %.6g", drive_small_settle_msec);
  out("#p drive_big_settle_msec %.6g", drive_big_settle_msec);
  out("#p drive_integral_range_in %.6g", drive_integral_range_in);
  out("#p drive_integral_max_volts %.6g", drive_integral_max_volts);
  out("#p heading_integral_range_deg %.6g", heading_integral_range_deg);
  out("#p min_output %.6g", min_output);
  out("#p max_slew_accel_fwd %.6g", max_slew_accel_fwd);
  out("#p max_slew_decel_fwd %.6g", max_slew_decel_fwd);
  out("#p max_slew_accel_rev %.6g", max_slew_accel_rev);
  out("#p max_slew_decel_rev %.6g", max_slew_decel_rev);
  out("#p pid_nominal_tick_s %.6g", pid_nominal_tick_s);
  out("#p pid_d_filter_alpha %.6g", pid_d_filter_alpha);
  out("#p wheel_distance_in %.6g", wheel_distance_in);
  out("#p move_limit_msec %.6g", piddata_move_limit_msec);
}

static void printHeader() {
  printf("\n# ================ PID DATA (records, does not tune) ================\n");
  printParams();
}

static void printMove(int i) {
  const Move& m = moves[i];
  out("#m %d %s %.2f %d %.2f %.2f %.2f %.2f", i + 1, m.kind, m.target, m.rep,
      m.batt, m.x0, m.y0, m.h0);
  for (int j = m.first; j < m.first + m.count; j++) {
    const Tick& k = ticks[j];
    out("d,%d,%.0f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.0f,%.0f",
        i + 1, k.t, k.err, k.out, k.hout, k.L, k.R, k.x, k.y, k.h, k.vel, k.om,
        k.lr, k.rr);
  }
  out("#e %d %s %.0f %.3f %.3f %.0f %d%s", i + 1, m.reason, m.elapsed,
      m.final_err, m.overshoot, m.settle, m.count,
      m.dropped ? " (ran out of memory, later ticks not kept)" : "");
}

static void printSummary() {
  printf("\n# ---- PID DATA: one row per move ----\n");
  printf("#  n kind  target  reason            ms  final  over  settle\n");
  for (int i = 0; i < move_n; i++) {
    const Move& m = moves[i];
    out("# %2d %-5s %7.1f  %-16s %5.0f  %5.2f %5.2f  %6.0f%s", i + 1, m.kind,
        m.target, m.reason, m.elapsed, m.final_err, m.overshoot, m.settle,
        strcmp(m.reason, "arrived") == 0 ? "" : "  !!");
  }
  printf("# ================ PID DATA END ================\n\n");
}

static void printAll() {
  printHeader();
  for (int i = 0; i < move_n; i++) printMove(i);
  printSummary();
}

static void screen(const char* l1, const char* l2, const char* l3) {
  Brain.Screen.clearScreen(black);
  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(white);
  Brain.Screen.printAt(10, 30, false, "%s", l1);
  Brain.Screen.printAt(10, 60, false, "%s", l2);
  Brain.Screen.printAt(10, 90, false, "%s", l3);
  controller_1.Screen.clearScreen();
  controller_1.Screen.setCursor(1, 1);
  controller_1.Screen.print("%s", l1);
  controller_1.Screen.setCursor(2, 1);
  controller_1.Screen.print("%s", l2);
}

// ============================================================================
// The routine
// ============================================================================

void recordPidData(bool turns) {
  printf("\n# PID DATA (%s): recording, will print when done\n",
         turns ? "turns" : "drives");
  battery_start = Brain.Battery.voltage(volt);
  if (battery_start < 12.0) {
    printf("# REFUSING TO RUN: battery at %.2f V; wants a fresh pack (>= 12.0 V).\n",
           battery_start);
    screen("PID DATA: battery low", "needs >= 12.0 V", "");
    return;
  }
  if (!allocate()) {
    printf("# REFUSING TO RUN: could not get memory for the ticks.\n");
    screen("PID DATA: no memory", "", "");
    return;
  }

  bool saved_heading_hold = heading_correction;
  // The heading-hold thread drives the chassis between moves, which would put
  // its corrections into every move's first ticks. See tuner/pidtune.cpp.
  heading_correction = false;

  move_n = 0;
  tick_n = 0;
  if (piddata_print_each_move) printHeader();
  telemetry::setTickSink(onTick);
  screen(turns ? "PID DATA TURN: recording" : "PID DATA DRIVE: recording",
         "B at a pause = stop", "");
  controller_1.rumble("---");
  wait(2000, msec);

  int n_turn = turns ? listCount(piddata_turn_angles_deg, 8) : 0;
  int n_drive = turns ? 0 : listCount(piddata_drive_in, 8);
  double home = getInertialHeading();
  bool stop = false;

  for (int rep = 1; rep <= piddata_repeats && !stop; rep++) {
    telemetry::setSettleBand(turn_tolerance_deg);
    for (int i = 0; i < n_turn && !stop; i++) {
      double a = piddata_turn_angles_deg[i];
      if (controller_1.ButtonB.pressing() || !beginMove("turn", a, rep)) { stop = true; break; }
      turnToAngle(home + a, vex::turnType::right, piddata_move_limit_msec);
      endMove();
      if (controller_1.ButtonB.pressing() || !beginMove("turn", -a, rep)) { stop = true; break; }
      turnToAngle(home, vex::turnType::left, piddata_move_limit_msec);
      endMove();
    }

    telemetry::setSettleBand(drive_tolerance_in);
    for (int i = 0; i < n_drive && !stop; i++) {
      double d = piddata_drive_in[i];
      correct_angle = home;
      if (controller_1.ButtonB.pressing() || !beginMove("drive", d, rep)) { stop = true; break; }
      driveTo(d, piddata_move_limit_msec);
      endMove();
      correct_angle = home;
      if (controller_1.ButtonB.pressing() || !beginMove("drive", -d, rep)) { stop = true; break; }
      driveTo(-d, piddata_move_limit_msec);
      endMove();
    }
  }

  telemetry::setTickSink(nullptr);
  capturing = false;
  heading_correction = saved_heading_hold;
  stopChassis(vex::coast);

  // Printed as it went: close it off now, so tools/capture.py stops.
  if (piddata_print_each_move) printSummary();

  // Then wait: A prints the whole run again (all of it, or for the first
  // time if it was not printed as it went). B was probably still held if it
  // stopped the run, so wait for it to be let go first.
  while (controller_1.ButtonB.pressing()) wait(20, msec);
  char l2[40];
  snprintf(l2, sizeof(l2), "%d moves, %d ticks", move_n, tick_n);
  controller_1.rumble("..");
  int prints = piddata_print_each_move ? 1 : 0;
  while (true) {
    screen(prints ? "PID DATA: printed" : "PID DATA: done", l2,
           prints ? "A=print again B=end" : "USB + capture.py, A=print B=end");
    printf("# PID DATA: %d moves recorded. A prints all of it%s, B ends.\n",
           move_n, prints ? " again" : "");
    while (!controller_1.ButtonA.pressing() && !Brain.Screen.pressing() &&
           !controller_1.ButtonB.pressing()) {
      wait(20, msec);
    }
    if (controller_1.ButtonB.pressing()) break;
    while (controller_1.ButtonA.pressing() || Brain.Screen.pressing()) wait(20, msec);
    screen("PID DATA: printing...", l2, "");
    printAll();
    prints++;
  }
  screen("PID DATA: ended", l2, "");
}

}  // namespace tuner
