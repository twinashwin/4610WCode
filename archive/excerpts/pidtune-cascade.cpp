// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: TRIAL_CASCADE mode of the PID autotuner; the lift runs at 12 V with no PID

// ---- from custom/include/tuner/pidtune.h lines 69-69 ----
//   4. tunePidCascade()   independent of the other three, run it whenever

// ---- from custom/include/tuner/pidtune.h lines 96-109 ----
// BLOCKING, about 3-4 minutes. Raises and lowers the lift between
// pidtune_cascade_low_in and pidtune_cascade_high_in, searching cascade_kp /
// kf / ki / kd. KEEP HANDS CLEAR.
//
// Scores the UP move: it fights gravity the whole way and covers the stall zone
// where up-moves are documented to settle short. cascade_kf, the gravity
// feedforward, is searched second for the same reason -- it addresses that
// directly rather than by waiting for error to pile up.
//
// Unlike the three above, this does NOT read the shared MoveStats hook. Cascade
// moves are non-blocking and overlap drive moves in real autons, so a single
// global would have the two corrupting each other; the trial samples
// cascade::height() itself instead.
void tunePidCascade();

// ---- from custom/src/tuner/pidtune.cpp lines 41-41 ----
  TRIAL_CASCADE   // cascade::moveTo, sampled independently -- see runCascadeTrial

// ---- from custom/src/tuner/pidtune.cpp lines 208-283 ----
/*
 * runCascadeTrial
 * One scored UP move of the lift, sampled by this function rather than through
 * the MoveStats hook.
 *
 * WHY NOT THE HOOK. cascade::pidTask() does not call telemetry::motion*, and it
 * must not start: cascade moves are NON-BLOCKING and run concurrently with
 * drive moves in real autons, so a single global MoveStats would have a lift
 * move and a drive move overwriting each other's scores. Sampling here keeps
 * the two independent, and costs nothing but this loop.
 *
 * Sampling for the whole window also means no tail term is needed -- the
 * settling is measured rather than extrapolated.
 *
 * The UP move is the one scored: it fights gravity the whole way and covers the
 * stall zone where up-moves are documented to settle short.
 */
static PidTrial runCascadeTrial() {
  PidTrial t;
  t.score = 1e9; t.settle_msec = -1; t.overshoot = 0; t.final_err = 0;
  t.elapsed_msec = 0; t.reason = "not run"; t.valid = false;

  // Get to the bottom of the cycle first, unscored.
  cascade::moveTo(pidtune_cascade_low_in, pidtune_move_limit_msec);
  double wait_start = Brain.timer(msec);
  while (cascade::isPidActive() &&
         Brain.timer(msec) - wait_start < pidtune_move_limit_msec + cascade_drop_grace_msec) {
    wait(motion_tick_msec, msec);
  }
  wait(pidtune_settle_pause_msec, msec);

  // The scored up-move.
  double target = pidtune_cascade_high_in;
  cascade::moveTo(target, pidtune_move_limit_msec);

  double t0 = Brain.timer(msec);
  double prev_t = t0;
  double itae = 0, peak_over = 0, final_err = 0;
  double settle_since = -1;
  bool in_band = false;
  int ticks = 0;

  while (Brain.timer(msec) - t0 < pidtune_window_msec) {
    double now = Brain.timer(msec);
    double dt = (now - prev_t) / 1000.0;
    prev_t = now;
    double elapsed_s = (now - t0) / 1000.0;

    double err = target - cascade::height();
    if (dt > 0 && dt < 0.5) itae += elapsed_s * fabs(err) * dt;

    // The move starts below the target, so the error starts POSITIVE and
    // overshoot is it going negative.
    if (-err > peak_over) peak_over = -err;

    if (fabs(err) <= pidtune_settle_band_in) {
      if (!in_band) { in_band = true; settle_since = now; }
    } else {
      in_band = false;
      settle_since = -1;
    }
    final_err = fabs(err);
    ticks++;
    wait(motion_tick_msec, msec);
  }

  if (ticks == 0) { t.reason = "no samples"; return t; }
  t.score = itae;  // full window sampled -- no tail term needed
  t.settle_msec = (in_band && settle_since >= 0) ? settle_since - t0 : -1;
  t.overshoot = peak_over;
  t.final_err = final_err;
  t.elapsed_msec = Brain.timer(msec) - t0;
  t.reason = "window";
  t.valid = true;
  return t;
}

// ---- from custom/src/tuner/pidtune.cpp lines 290-290 ----
    default:            return runCascadeTrial();

// ---- from custom/src/tuner/pidtune.cpp lines 380-406 ----
  if (m.kind == TRIAL_CASCADE) {
    // A "low" target on the bottom stop ends on atBottom() rather than on the
    // controller, so the trial would score the floor instead of the gains.
    double floor_in = cascade_bottom_stop_in + cascade_bottom_arrive_in;
    if (pidtune_cascade_low_in <= floor_in) {
      printf("# REFUSING TO RUN: pidtune_cascade_low_in (%.2f) is at or below\n",
             pidtune_cascade_low_in);
      printf("#   the bottom stop (%.2f), so the move would end on the floor\n",
             floor_in);
      printf("#   rather than on the controller. Raise it.\n");
      ok = false;
    }
    if (pidtune_cascade_high_in >= cascade_lidar_max_in) {
      printf("# REFUSING TO RUN: pidtune_cascade_high_in (%.2f) is at or above\n",
             pidtune_cascade_high_in);
      printf("#   cascade_lidar_max_in (%.2f), where readings are thrown out as\n",
             cascade_lidar_max_in);
      printf("#   implausible -- the lift would go blind there. Lower it.\n");
      ok = false;
    }
    if (!cascade_pid_moves) {
      printf("# REFUSING TO RUN: cascade_pid_moves is false, so a cascade move is\n");
      printf("#   bang-bang on the lidar and the gains this tunes are not read.\n");
      printf("#   Set it true in config/tuning.cpp first.\n");
      ok = false;
    }
  }

// ---- from custom/src/tuner/pidtune.cpp lines 455-459 ----
    default:
      printf("# Each trial raises the lift %.1f -> %.1f in. Keep hands clear.\n",
             pidtune_cascade_low_in, pidtune_cascade_high_in);
      break;
  }

// ---- from custom/src/tuner/pidtune.cpp lines 477-477 ----
  if (m.kind == TRIAL_CASCADE) cascade::start();

// ---- from custom/src/tuner/pidtune.cpp lines 724-739 ----
void tunePidCascade() {
  Mode m;
  m.name = "LIFT";
  m.unit = "in";
  m.kind = TRIAL_CASCADE;
  m.knob_n = 4;
  m.knobs[0] = Knob{ "cascade_kp", &cascade_kp, pidtune_kp_lo, pidtune_kp_hi };
  // kf before ki and kd: the lift's standing complaint is up-moves settling
  // short, and a gravity feedforward addresses that directly rather than by
  // waiting for error to accumulate.
  m.knobs[1] = Knob{ "cascade_kf", &cascade_kf, pidtune_kf_lo, pidtune_kf_hi };
  m.knobs[2] = Knob{ "cascade_ki", &cascade_ki, pidtune_ki_lo, pidtune_ki_hi };
  m.knobs[3] = Knob{ "cascade_kd", &cascade_kd, pidtune_kd_lo, pidtune_kd_hi };
  tunePid(m);
}

