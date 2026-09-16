/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/sysid.cpp                                                           */
/*                                                                            */
/*  ####################################################################      */
/*  #  SPACE REQUIREMENTS -- READ BEFORE RUNNING characterize()        #      */
/*  #                                                                  #      */
/*  #  The linear tests need a CLEAR STRAIGHT LANE about 110 inches    #      */
/*  #  long and 30 inches wide. Start with the robot backed against    #      */
/*  #  one wall facing the far one. The field is 140.5 in across, so   #      */
/*  #  90 in of travel plus the robot plus a 20 in margin fits -- but  #      */
/*  #  only from a wall, not from the middle.                          #      */
/*  #                                                                  #      */
/*  #  The angular tests need the robot's footprint plus a foot. Run   #      */
/*  #  them from field centre.                                         #      */
/*  #                                                                  #      */
/*  #  RUN THE WHOLE SEQUENCE WITH A HUMAN ON THE DISABLE SWITCH.      #      */
/*  #  Press controller button B at any point to abort.                #      */
/*  ####################################################################      */
/*                                                                            */
/*  What this measures: the drivetrain's voltage model                        */
/*                                                                            */
/*      V = kS*sgn(v) + kV*v + kA*a                                           */
/*                                                                            */
/*  kS is the voltage that goes nowhere -- static friction and the motors'    */
/*  own stiction. kV is the voltage that buys speed. kA is the extra voltage  */
/*  that buys acceleration. The quasistatic ramps hold acceleration near zero */
/*  so kS and kV separate cleanly; the dynamic steps supply the acceleration  */
/*  that makes the kA column something other than noise.                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "tuner/sysid.h"
#include "sdcard.h"
#include <cmath>
#include <cstdio>

namespace tuner {

// ============================================================================
// Regression
// ============================================================================

void Regression::reset() {
  s11 = s12 = s13 = s22 = s23 = s33 = 0;
  b1 = b2 = b3 = 0;
  syy = sy = 0;
  n = 0;
}

void Regression::add(double v, double a, double volts) {
  double sig = (v > 0) - (v < 0);
  s11 += sig * sig;   // = 1 for every sample with a nonzero velocity
  s12 += sig * v;
  s13 += sig * a;
  s22 += v * v;
  s23 += v * a;
  s33 += a * a;
  b1  += sig * volts;
  b2  += v * volts;
  b3  += a * volts;
  sy  += volts;
  syy += volts * volts;
  n++;
}

bool Regression::solve(FeedforwardFit& out) const {
  out.kS = out.kV = out.kA = 0;
  out.r2 = 0;
  out.rms_resid = 0;
  out.samples = n;
  out.ok = false;
  if (n < 20) return false;

  // Symmetric 3x3 by Cramer's rule. A matrix library would be three hundred
  // lines to save these nine.
  double det = s11 * (s22*s33 - s23*s23)
             - s12 * (s12*s33 - s23*s13)
             + s13 * (s12*s23 - s22*s13);

  // Scale the singularity test to the magnitudes involved rather than testing
  // against a bare epsilon -- the entries here span orders of magnitude, so an
  // absolute threshold means nothing. A near-zero determinant almost always
  // means the dynamic tests produced no acceleration and `a` is a column of
  // zeros, which makes kA unidentifiable.
  double scale = fabs(s11 * s22 * s33);
  if (scale < 1e-12 || fabs(det) < 1e-9 * scale) return false;

  out.kS = ( b1 * (s22*s33 - s23*s23)
           - s12 * (b2*s33 - s23*b3)
           + s13 * (b2*s23 - s22*b3) ) / det;
  out.kV = ( s11 * (b2*s33 - b3*s23)
           - b1  * (s12*s33 - s13*s23)
           + s13 * (s12*b3 - b2*s13) ) / det;
  out.kA = ( s11 * (s22*b3 - b2*s23)
           - s12 * (s12*b3 - b2*s13)
           + b1  * (s12*s23 - s22*s13) ) / det;

  // Residual sum of squares expanded in terms of the sums already accumulated,
  // since the samples themselves are long gone.
  double ss_res = syy
                - 2.0 * (out.kS*b1 + out.kV*b2 + out.kA*b3)
                + out.kS*out.kS*s11 + out.kV*out.kV*s22 + out.kA*out.kA*s33
                + 2.0 * (out.kS*out.kV*s12 + out.kS*out.kA*s13 + out.kV*out.kA*s23);
  if (ss_res < 0) ss_res = 0;   // rounding, when the fit is near perfect

  double ss_tot = syy - sy*sy/n;
  out.r2 = (ss_tot > 1e-9) ? (1.0 - ss_res / ss_tot) : 0.0;
  out.rms_resid = sqrt(ss_res / n);
  out.ok = true;
  return true;
}

// ============================================================================
// Self test -- no robot required
// ============================================================================

void selfTest() {
  Regression r;
  const double KS = 1.0, KV = 0.2, KA = 0.005;
  for (int i = 0; i < 400; i++) {
    // Sweep both signs of velocity and a spread of accelerations, so all three
    // columns are populated and the matrix is well conditioned -- exactly what
    // the real test protocol is trying to achieve on the field.
    double v = -50.0 + i * 0.25;
    double a = ((i % 7) - 3) * 20.0;
    if (fabs(v) < 1.0) continue;     // sgn(0) is meaningless, same as the gate
    r.add(v, a, KS * ((v > 0) - (v < 0)) + KV * v + KA * a);
  }
  FeedforwardFit f;
  bool ok = r.solve(f);
  printf("# Regression self-test: %s\n", ok ? "solved" : "SINGULAR");
  printf("#   expect kS=%.6f kV=%.6f kA=%.6f\n", KS, KV, KA);
  printf("#   got    kS=%.6f kV=%.6f kA=%.6f  r2=%.6f n=%d\n",
         f.kS, f.kV, f.kA, f.r2, f.samples);
  bool pass = ok && fabs(f.kS - KS) < 1e-4 && fabs(f.kV - KV) < 1e-6
                 && fabs(f.kA - KA) < 1e-7;
  printf("# Regression self-test: %s\n", pass ? "PASS" : "*** FAIL ***");
}

// ============================================================================
// Test harness
// ============================================================================

// Ring of recent filtered velocities, so acceleration can be taken as a central
// difference over +/-3 ticks (~60 ms) rather than tick to tick. A single-tick
// difference of a filtered signal is almost entirely filter ripple.
static const int RING = 7;
static double v_ring[RING];
static double t_ring[RING];
static int ring_n = 0, ring_head = 0;

static void ringReset() { ring_n = 0; ring_head = 0; }

static void ringPush(double v, double t) {
  v_ring[ring_head] = v;
  t_ring[ring_head] = t;
  ring_head = (ring_head + 1) % RING;
  if (ring_n < RING) ring_n++;
}

// The centre sample of the ring, and the acceleration there. Returns false
// until the ring has filled -- which is what drops the first three samples of
// every test, and the trailing three are dropped by the test simply ending.
static bool ringCentral(double& v_mid, double& a_mid) {
  if (ring_n < RING) return false;
  int oldest = ring_head;                       // ring_head points at the oldest
  int newest = (ring_head + RING - 1) % RING;
  int mid    = (ring_head + RING/2) % RING;
  double dt = t_ring[newest] - t_ring[oldest];
  if (dt < 1e-3) return false;
  v_mid = v_ring[mid];
  a_mid = (v_ring[newest] - v_ring[oldest]) / dt;
  return true;
}

// ============================================================================
// SD sample capture
// ============================================================================
//
// Every sample this test takes, written to the card, so the fit can be redone
// on a laptop. The on-brain Regression above is O(1) memory by design and
// throws each sample away the instant it has been added to the sums; that is
// the right trade for a V5, and it is also why a question that occurs to you
// after the run ("what does kV look like below the knee?") costs another two
// minutes of field time and a different battery.
//
// REJECTED SAMPLES ARE LOGGED TOO, with the gate that rejected them. A fit
// built on a quarter of the data it should have had looks exactly like a good
// fit, and the only way to see that is to see what was thrown away.
//
// WHAT THE FLUSHES COST. Writer batches ~2 KB, which at these row widths is a
// card write every ~35 samples, i.e. roughly three per second, inside a loop
// that waits 10 ms. A flush that takes a few milliseconds costs that iteration
// its slot -- so a captured run takes slightly FEWER samples than an
// uncaptured one. It does not take WRONG ones: ringCentral() differentiates
// against real timestamps rather than an assumed tick, and robot_vel_in_s is
// maintained by the odometry thread, which is not the thread that stalls.
//
// The on-brain fit runs identically whether or not this is on, so if you
// suspect the capture perturbed a run, re-run with sysid_sd_capture false and
// compare the two printed fits directly.

static sd::Writer cap_w;
static bool cap_on = false;
static const char* cap_test = "-";     // which sub-test is running
static const char* cap_kind = "lin";   // "lin" (in/s) or "ang" (rad/s)
static double cap_t0 = 0;

static void captureBegin() {
  cap_on = false;
  if (!sysid_sd_capture) return;
  int idx = sd::runIndex();
  if (idx <= 0) return;   // no card

  char fname[16];
  snprintf(fname, sizeof(fname), "SYSID%03d.CSV", idx % 1000);
  if (!cap_w.open(fname)) return;
  cap_on = true;
  cap_t0 = Brain.timer(msec);

  // Self-describing, same contract as motion/replay.cpp: "#p name value" for
  // anything the offline fit needs to know, then a named column header.
  cap_w.line("#p battery_start %.3f", Brain.Battery.voltage(volt));
  cap_w.line("#p wheel_distance_in %.6g", wheel_distance_in);
  cap_w.line("#p distance_between_wheels %.6g", distance_between_wheels);
  cap_w.line("#p vel_filter_alpha %.6g", vel_filter_alpha);
  cap_w.line("#p sysid_quasi_ramp_v_s %.6g", sysid_quasi_ramp_v_s);
  cap_w.line("#p sysid_quasi_ramp_ang_v_s %.6g", sysid_quasi_ramp_ang_v_s);
  cap_w.line("#p sysid_step_volts %.6g", sysid_step_volts);
  cap_w.line("#p sysid_max_travel_in %.6g", sysid_max_travel_in);
  cap_w.line("#p sysid_band_width_in_s %.6g", sysid_band_width_in_s);
  cap_w.line("#p ring_samples %d", RING);
  cap_w.line("test,kind,t_ms,volts,v_raw,v_mid,a_mid,batt,used,reason");
}

// Name the sub-test the following samples belong to. `kind` decides the units
// of the velocity columns, which are NOT the same for the two halves of the
// sequence -- in/s for the linear tests, rad/s for the angular ones -- and the
// offline fit has to know which it is holding.
static void captureTest(const char* name, const char* kind) {
  cap_test = name;
  cap_kind = kind;
  if (cap_on) cap_w.line("#test %s %s", name, kind);
}

/*
 * captureSample
 * One loop iteration of a test. v_raw is the live filtered velocity; v_mid and
 * a_mid are the ring's central-difference values, which do not exist until the
 * ring has filled (reason "warmup"). `used` says whether the on-brain fit
 * accepted this one, and `reason` says which gate stopped it if not.
 */
static void captureSample(double volts, double v_raw, double v_mid,
                          double a_mid, bool used, const char* reason) {
  if (!cap_on) return;
  cap_w.line("%s,%s,%.0f,%.4f,%.4f,%.4f,%.4f,%.3f,%d,%s", cap_test, cap_kind,
             Brain.timer(msec) - cap_t0, volts, v_raw, v_mid, a_mid,
             Brain.Battery.voltage(volt), used ? 1 : 0, reason);
}

// The brain's own answer, recorded alongside the data it came from -- so the
// offline fit can be checked against it before anything is believed.
static void captureFit(const char* which, const FeedforwardFit& f, bool ok) {
  if (!cap_on) return;
  if (!ok) {
    cap_w.line("#fit %s FAILED n=%d", which, f.samples);
    return;
  }
  // More digits than the console printout, and deliberately so: kA is around
  // 0.005, so the %.5f the results block prints is three significant figures.
  // `fit-sysid.py --verify` re-fits these same samples and checks it lands on
  // the same numbers, and it cannot check past the precision it was given.
  cap_w.line("#fit %s kS %.6f kV %.7f kA %.9f r2 %.6f rms %.6f n %d vmax %.4f",
             which, f.kS, f.kV, f.kA, f.r2, f.rms_resid, f.samples,
             f.v_max_seen);
}

static void captureEnd(const char* abort_reason) {
  if (!cap_on) return;
  cap_w.line("#p battery_end %.3f", Brain.Battery.voltage(volt));
  if (abort_reason) cap_w.line("#abort %s", abort_reason);
  cap_w.close();
  cap_on = false;
  printf("# sysid capture: %s, %ld bytes\n", cap_w.filename(),
         (long)cap_w.written());
}

// ---------------------------------------------------------------------------
// Knee diagnostic
// ---------------------------------------------------------------------------
//
// The single biggest risk in characterizing THIS drivetrain: the *2 motors are
// green cartridges geared up, so they free-run much slower than the blues and
// BACK-DRIVE AS A BRAKE above their own free speed. That is a kink in the
// voltage-speed curve, not a friction term, and no single kV can describe it --
// a straight line fitted through a kinked curve is wrong at both ends.
//
// So rather than only fitting a line, bin the quasistatic samples by speed and
// record the centroid of each bin. The secant slope between consecutive bin
// centroids IS the local kV, and if the drivetrain is linear those slopes are
// all the same number. A slope that jumps in the top bins is the knee, visible
// directly. Three doubles per bin, no samples stored.
//
// Only quasistatic samples go in here: with acceleration near zero the model
// collapses to V = kS + kV*v, so a bin centroid means something. Both signs are
// folded together via fabs, which is legitimate because the model is odd in v.

// NOT in config/tuning.cpp: this dimensions the static arrays below, so it has
// to be a compile-time constant. The bin WIDTH is sysid_band_width_in_s.
static const int NBAND = 7;
static double band_sv[NBAND], band_sV[NBAND];
static int band_n[NBAND];

static void bandReset() {
  for (int i = 0; i < NBAND; i++) { band_sv[i] = 0; band_sV[i] = 0; band_n[i] = 0; }
}

static void bandAdd(double v, double volts) {
  int i = (int)(fabs(v) / sysid_band_width_in_s);
  if (i < 0) i = 0;
  if (i >= NBAND) i = NBAND - 1;
  band_sv[i] += fabs(v);
  band_sV[i] += fabs(volts);
  band_n[i]++;
}

static void bandReport() {
  printf("#   speed-binned quasistatic samples (local kV = secant slope):\n");
  printf("#     v_mid(in/s)   V(volts)   n    local kV\n");
  double prev_v = 0, prev_V = 0;
  bool have_prev = false;
  double first_slope = 0;
  bool have_first = false;
  double worst_ratio = 1.0;
  for (int i = 0; i < NBAND; i++) {
    // Bins with a handful of samples are noise; reporting a secant slope
    // through them invents a knee that is not there.
    if (band_n[i] < 15) continue;
    double v = band_sv[i] / band_n[i];
    double V = band_sV[i] / band_n[i];
    double slope = 0;
    bool has_slope = false;
    if (have_prev && v - prev_v > 1e-3) {
      slope = (V - prev_V) / (v - prev_v);
      has_slope = true;
      if (!have_first) { first_slope = slope; have_first = true; }
      else if (first_slope > 1e-6) {
        double ratio = slope / first_slope;
        if (ratio > worst_ratio) worst_ratio = ratio;
      }
    }
    if (has_slope) printf("#     %8.1f     %6.2f   %4d   %7.4f\n", v, V, band_n[i], slope);
    else           printf("#     %8.1f     %6.2f   %4d       --\n", v, V, band_n[i]);
    prev_v = v; prev_V = V; have_prev = true;
  }
  if (have_first && worst_ratio > 1.35) {
    printf("#   >> KNEE DETECTED: local kV rises to %.2fx its low-speed value.\n", worst_ratio);
    printf("#      The single-line kV above is a compromise between two regimes\n");
    printf("#      and is wrong at both ends. Set path_max_vel BELOW the speed\n");
    printf("#      where the slope starts climbing, and re-run this test.\n");
  } else if (have_first) {
    printf("#   >> no significant knee (local kV within %.0f%% across the range).\n",
           (worst_ratio - 1.0) * 100.0);
  }
}

// One abort check for every test. dir is +1 if the front of the robot leads,
// -1 if the back does, so the right wall sensor is watched.
static const char* abort_why = nullptr;

static bool abortRequested(int dir) {
  if (controller_1.ButtonB.pressing()) { abort_why = "button B"; return true; }
  if (Brain.Battery.voltage(volt) < 10.5) { abort_why = "battery below 10.5 V"; return true; }
  if (dir != 0) {
    // Only the LEADING sensor. Watching both would abort the moment the robot
    // starts from a wall, which is exactly how the linear tests are set up.
    vex::distance& lead = (dir > 0) ? front_sensor : back_sensor;
    if (lead.isObjectDetected() && lead.objectDistance(inches) < sysid_min_wall_in) {
      abort_why = "wall ahead";
      return true;
    }
  }
  return false;
}

static void restBetweenTests(const char* next) {
  stopChassis(vex::brakeType::coast);
  prev_left_output = 0;
  prev_right_output = 0;
  controller_1.rumble(".");
  printf("# --- %s ---\n", next);
  // The robot is stopped and nothing is being measured for the next second and
  // a half, which makes this the one place a card write is free. Flushing here
  // means a brownout or a yanked card costs the test in progress, not the
  // whole two-minute sequence.
  if (cap_on) cap_w.flush();
  wait(1500, msec);
}

// Encoder travel since a reference, on the blue motors only -- see the note in
// ramsete.cpp about why the motor groups cannot be used for a scaled distance.
static double blueTravel(double l0, double r0) {
  double l = (left_chassis1.position(deg)  + left_chassis3.position(deg))  * 0.5;
  double r = (right_chassis1.position(deg) + right_chassis3.position(deg)) * 0.5;
  return fabs(((l - l0) + (r - r0)) * 0.5 / 360.0 * wheel_distance_in);
}

static double blueRef(bool left) {
  return left ? (left_chassis1.position(deg)  + left_chassis3.position(deg))  * 0.5
              : (right_chassis1.position(deg) + right_chassis3.position(deg)) * 0.5;
}

// ---------------------------------------------------------------------------
// Linear tests
// ---------------------------------------------------------------------------

// Quasistatic: ramp the voltage slowly enough that acceleration stays small, so
// the fit sees mostly the kS and kV columns. `sign` is +1 forward, -1 reverse.
static void linearQuasistatic(Regression& all, int sign, double& v_max_seen) {
  double l0 = blueRef(true), r0 = blueRef(false);
  double t0 = Brain.timer(msec);
  ringReset();
  double volts = 0;
  double volts_since = t0;   // when the command last changed materially
  while (Brain.timer(msec) - t0 < 15000) {
    if (abortRequested(sign)) return;
    double el = (Brain.timer(msec) - t0) / 1000.0;
    volts = sign * sysid_quasi_ramp_v_s * el;
    if (fabs(volts) > 12) break;
    if (blueTravel(l0, r0) > sysid_max_travel_in) break;

    driveChassis(volts, volts);
    ringPush(robot_vel_in_s, Brain.timer(msec) / 1000.0);

    double v_mid = 0, a_mid = 0;
    if (ringCentral(v_mid, a_mid)) {
      // The gates, all of which must hold:
      //  - at least 250 ms of settled command, so the velocity filter has
      //    caught up with it. The ramp changes continuously, so this only
      //    excludes the opening transient.
      //  - a velocity big enough for sgn(v) to mean something
      //  - a command the battery can actually deliver. Samples above that are
      //    the ones that lie: the motor is saturated and the voltage axis no
      //    longer describes what it is doing.
      bool settled = (Brain.timer(msec) - volts_since) > 250;
      bool moving = fabs(v_mid) > 2.0;
      bool unsaturated = fabs(volts) < Brain.Battery.voltage(volt) - 0.5;
      bool used = settled && moving && unsaturated;
      if (used) {
        all.add(v_mid, a_mid, volts);
        bandAdd(v_mid, volts);
        if (fabs(v_mid) > v_max_seen) v_max_seen = fabs(v_mid);
      }
      captureSample(volts, robot_vel_in_s, v_mid, a_mid, used,
                    used          ? "ok"
                    : !settled    ? "settle"
                    : !moving     ? "slow"
                                  : "sat");
    } else {
      captureSample(volts, robot_vel_in_s, 0, 0, false, "warmup");
    }
    wait(10, msec);
  }
}

// Dynamic: a voltage step, so the robot spends its first half second
// accelerating hard. This is where kA comes from -- without it the `a` column
// is near zero and the solver reports a singular matrix.
static void linearDynamic(Regression& all, int sign, double step_v,
                          double& v_max_seen) {
  double l0 = blueRef(true), r0 = blueRef(false);
  double t0 = Brain.timer(msec);
  ringReset();
  double volts = sign * step_v;
  double flat_since = -1;
  while (Brain.timer(msec) - t0 < 4000) {
    if (abortRequested(sign)) return;
    if (blueTravel(l0, r0) > 70) break;

    driveChassis(volts, volts);
    ringPush(robot_vel_in_s, Brain.timer(msec) / 1000.0);

    double v_mid = 0, a_mid = 0;
    if (ringCentral(v_mid, a_mid)) {
      // Once acceleration has died away this is just a slower quasistatic test
      // with less data, so stop and give the time back to a test that is
      // actually producing acceleration.
      if (fabs(a_mid) < 3.0) {
        if (flat_since < 0) flat_since = Brain.timer(msec);
        else if (Brain.timer(msec) - flat_since > 200) break;
      } else {
        flat_since = -1;
      }
      bool moving = fabs(v_mid) > 2.0;
      bool unsaturated = fabs(volts) < Brain.Battery.voltage(volt) - 0.5;
      // No settle gate here: the transient IS the measurement. The ring's
      // three-sample warm-up already covers the step edge itself.
      bool used = moving && unsaturated;
      if (used) {
        all.add(v_mid, a_mid, volts);
        if (fabs(v_mid) > v_max_seen) v_max_seen = fabs(v_mid);
      }
      captureSample(volts, robot_vel_in_s, v_mid, a_mid, used,
                    used ? "ok" : !moving ? "slow" : "sat");
    } else {
      captureSample(volts, robot_vel_in_s, 0, 0, false, "warmup");
    }
    wait(10, msec);
  }
}

// ---------------------------------------------------------------------------
// Angular tests
// ---------------------------------------------------------------------------
//
// Same shape, spinning in place: V_left = +V, V_right = -V. The velocity axis
// is omega in RAD/S, converted from the project's clockwise-positive degrees,
// so kV_ang comes out in V/(rad/s) -- the units the follower's V_ang term
// wants. The sign convention does not actually matter to the fit (the model is
// odd in v and both signs are tested), but it matters enormously to the
// follower, so it is converted here rather than left ambiguous.

static void angularTest(Regression& reg, int sign, bool dynamic, double& w_max_seen) {
  double h0 = getInertialHeading();
  double t0 = Brain.timer(msec);
  ringReset();
  double limit_ms = dynamic ? 3000 : 20000;
  double rot_limit = dynamic ? 720.0 : 4 * 360.0;
  double flat_since = -1;

  while (Brain.timer(msec) - t0 < limit_ms) {
    // dir 0: a spin in place never approaches a wall front-on, so no sensor
    // gate -- only the button and the battery.
    if (abortRequested(0)) return;
    if (fabs(getInertialHeading() - h0) > rot_limit) break;
    if (fabs(robot_omega_deg_s) > 400) break;

    double el = (Brain.timer(msec) - t0) / 1000.0;
    double volts = dynamic ? (sign * 5.0) : (sign * sysid_quasi_ramp_ang_v_s * el);
    if (fabs(volts) > 12) break;
    driveChassis(volts, -volts);

    // Project omega is deg/s clockwise-positive; the model wants rad/s in a
    // consistent frame with the voltage sign, so convert here.
    ringPush(-degToRad(robot_omega_deg_s), Brain.timer(msec) / 1000.0);

    double w_mid = 0, alpha_mid = 0;
    if (ringCentral(w_mid, alpha_mid)) {
      if (dynamic) {
        if (fabs(alpha_mid) < 0.5) {
          if (flat_since < 0) flat_since = Brain.timer(msec);
          else if (Brain.timer(msec) - flat_since > 200) break;
        } else {
          flat_since = -1;
        }
      }
      bool moving = fabs(w_mid) > 0.15;
      bool unsaturated = fabs(volts) < Brain.Battery.voltage(volt) - 0.5;
      bool used = moving && unsaturated;
      if (used) {
        // The voltage that drives the rotation is the DIFFERENTIAL half of the
        // command, which is what `volts` is here -- each side gets +/- it.
        reg.add(w_mid, alpha_mid, volts);
        if (fabs(w_mid) > w_max_seen) w_max_seen = fabs(w_mid);
      }
      // The velocity columns are RAD/S for these tests, in the same sign
      // convention the model is fitted in -- see the ringPush above.
      captureSample(volts, -degToRad(robot_omega_deg_s), w_mid, alpha_mid, used,
                    used ? "ok" : !moving ? "slow" : "sat");
    } else {
      captureSample(volts, -degToRad(robot_omega_deg_s), 0, 0, false, "warmup");
    }
    wait(10, msec);
  }
}

// ============================================================================
// characterize
// ============================================================================

void characterize() {
  bool saved_log = motion_log;
  motion_log = false;   // the per-tick CSV would perturb the very loop being measured
  abort_why = nullptr;

  double batt_start = Brain.Battery.voltage(volt);
  printf("\n# ============ DRIVE CHARACTERIZATION ============\n");
  printf("# Clear a straight lane ~110 in long. Human on the disable switch.\n");
  printf("# Press controller B to abort.\n");
  selfTest();
  printf("# starting in 5 s\n");
  controller_1.rumble("---");
  wait(5000, msec);

  Regression lin_all, ang;
  double v_max = 0, w_max = 0;
  bandReset();
  captureBegin();
  if (cap_on) printf("# capturing every sample to %s\n", cap_w.filename());

  restBetweenTests("linear quasistatic forward");
  captureTest("linQF", "lin");
  linearQuasistatic(lin_all, +1, v_max);

  if (!abort_why) {
    restBetweenTests("linear quasistatic reverse");
    captureTest("linQR", "lin");
    linearQuasistatic(lin_all, -1, v_max);
  }
  if (!abort_why) {
    restBetweenTests("linear dynamic step forward");
    captureTest("linDF6", "lin");
    linearDynamic(lin_all, +1, sysid_step_volts, v_max);
  }
  if (!abort_why) {
    restBetweenTests("linear dynamic step reverse");
    captureTest("linDR6", "lin");
    linearDynamic(lin_all, -1, sysid_step_volts, v_max);
  }
  if (!abort_why) {
    restBetweenTests("linear dynamic step forward (9 V)");
    captureTest("linDF9", "lin");
    linearDynamic(lin_all, +1, 9.0, v_max);
  }
  if (!abort_why) {
    restBetweenTests("angular quasistatic CW");
    captureTest("angQCW", "ang");
    angularTest(ang, +1, false, w_max);
  }
  if (!abort_why) {
    restBetweenTests("angular quasistatic CCW");
    captureTest("angQCCW", "ang");
    angularTest(ang, -1, false, w_max);
  }
  if (!abort_why) {
    restBetweenTests("angular dynamic CW");
    captureTest("angDCW", "ang");
    angularTest(ang, +1, true, w_max);
  }
  if (!abort_why) {
    restBetweenTests("angular dynamic CCW");
    captureTest("angDCCW", "ang");
    angularTest(ang, -1, true, w_max);
  }

  stopChassis(vex::hold);
  prev_left_output = 0;
  prev_right_output = 0;

  if (abort_why) {
    // Do NOT continue into the remaining tests: an abort usually means the
    // robot is already at a wall, and the next test would drive it into one.
    printf("# ABORTED: %s -- remaining tests skipped\n", abort_why);
    printf("# Partial fits below; treat them as suspect.\n");
  }

  FeedforwardFit fl, fa;
  bool ok_l = lin_all.solve(fl);
  bool ok_a = ang.solve(fa);
  fl.v_max_seen = v_max;
  fa.v_max_seen = w_max;

  printf("\n# ============ RESULTS ============\n");
  printf("# battery %.2f V start / %.2f V end\n", batt_start, Brain.Battery.voltage(volt));

  if (!ok_l) {
    printf("# linear: FIT FAILED (n=%d). Usually means the dynamic steps never\n",
           lin_all.count());
    printf("#   ran, so the acceleration column is all zeros and kA cannot be found.\n");
  } else {
    printf("# linear:  n=%d  r2=%.3f  rms=%.2f V  v_max=%.1f in/s\n",
           fl.samples, fl.r2, fl.rms_resid, v_max);
    printf("#   kS=%.3f  kV=%.4f  kA=%.5f\n", fl.kS, fl.kV, fl.kA);
    if (fl.r2 < 0.95) {
      printf("#   >> r2 below 0.95 -- the linear model does not describe this\n");
      printf("#      drivetrain well. See the mixed-cartridge note below.\n");
    }
    bandReport();
  }

  if (!ok_a) {
    printf("# angular: FIT FAILED (n=%d).\n", ang.count());
  } else {
    printf("# angular: n=%d  r2=%.3f  rms=%.2f V  w_max=%.2f rad/s\n",
           fa.samples, fa.r2, fa.rms_resid, w_max);
    printf("#   kS_ang=%.3f  kV_ang=%.4f  kA_ang=%.5f\n", fa.kS, fa.kV, fa.kA);
  }

  if (ok_l && ok_a) {
    printf("#\n# PASTE INTO config/tuning.cpp:\n");
    printf("double drive_kS = %.3f, drive_kV = %.4f, drive_kA = %.5f;\n",
           fl.kS, fl.kV, fl.kA);
    printf("double drive_kS_ang = %.3f, drive_kV_ang = %.4f, drive_kA_ang = %.5f;\n",
           fa.kS, fa.kV, fa.kA);
    // 0.85 of what was observed, because the tests ran on one battery state on
    // one floor. A profile built to the absolute maximum has no headroom for
    // the feedback terms to correct with, and a saturated follower cannot steer.
    printf("# SUGGESTED (0.85 of what was actually reached):\n");
    printf("double path_max_vel = %.1f;\n", 0.85 * v_max);
  }
  captureFit("linear", fl, ok_l);
  captureFit("angular", fa, ok_a);
  captureEnd(abort_why);

  printf("# ================================\n\n");

  motion_log = saved_log;
}

}  // namespace tuner
