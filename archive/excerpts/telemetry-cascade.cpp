// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: lidar cascade CSV log and the PID move watcher; the lift has no lidar or PID now

// ---- from custom/include/telemetry.h lines 29-45 ----
// Watch an active cascade move: streams target / height / error / output to the
// brain screen and the console every 50 ms until the move finishes, then
// settles and logs the final error. Blocking; used by the cascade tuning
// routine. `label` tags the console lines so a sequence of moves can be told
// apart.
void watchCascadeMove(const char* label);

// Start streaming EVERYTHING about the lift to the console as CSV, 20 lines a
// second, as a background thread. For diagnosing THE SENSOR rather than the
// gains: the lidar raw, what the subsystem accepted of it, and the dropout and
// reject counters. The lift has one height source, so a dropout is not a
// degraded reading, it is no reading -- which is what this is for finding.
//
// Only runs when `debug` is true. Drive the lift up and down on L1/L2 and copy
// the whole capture out of the terminal -- one run over the full travel shows
// any dropout pattern there is.
void startCascadeLog();

// ---- from custom/src/telemetry.cpp lines 69-157 ----
// ============================================================================
// Full cascade sensor log
//
// For checking THE BOTTOM DETECTOR. The lift is driven on times, not heights,
// so there is no control loop here to diagnose -- what this capture is for is
// the one thing the sensor still does: notice the floor.
//
// The columns that answer that:
//   det/valid  det is isObjectDetected(); valid is what the subsystem accepted
//              (the ~9999 mm filter, the cascade_lidar_max_in range and the
//              signal-strength gate). BOTH GO 0 A FEW INCHES UP AND THAT IS
//              CORRECT -- the beam only sees the lift near the floor.
//   lift/btm   the in-band reading, and whether it counts as the bottom. btm
//              should go 1 as the lift lands and 0 as it leaves, cleanly, every
//              cycle. A landing that does not set btm=1 is the failure worth
//              finding: a timed descent would then run its whole duration.
//   size       raw signal strength inside the band.
// ============================================================================

static void cascadeLogTask() {
  // Blank line first: the terminal usually has boot chatter in it, and this
  // makes the start of a capture unambiguous when it gets pasted somewhere.
  printf("\n# cascade log -- drive the lift up and down on L1/L2, then copy all of this\n");
  printf("# lidar: range=%.1f min_size=%.0f bottom=%.2f (bottom detector only)\n",
         cascade_lidar_max_in, cascade_lidar_min_size, cascade_bottom_stop_in);
  printf("t,lift,tgt,out,lidar_in,raw_mm,det,valid,size,btm,amps\n");

  double start = Brain.timer(msec);
  while (true) {
    // Read the sensor directly here, deliberately: this is the one place that
    // wants the raw truth rather than what cascade::height() made of it. A
    // difference between raw_in and lift is the subsystem holding its last good
    // reading through a dropout.
    bool det = cascade_height_sensor.isObjectDetected();
    double raw_mm = cascade_height_sensor.objectDistance(mm);
    double raw_in = cascade_height_sensor.objectDistance(distanceUnits::in);

    printf("%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%d,%d,%d,%d,%.2f\n",
           Brain.timer(msec) - start, cascade::height(), cascade::targetHeight(),
           cascade::lastOutput(), raw_in, raw_mm, det ? 1 : 0,
           cascade::sensorValid() ? 1 : 0,
           (int)cascade_height_sensor.objectRawSize(),
           cascade::atBottom() ? 1 : 0, cascade::motorAmps());

    wait(50, msec);
  }
}

void startCascadeLog() {
  if (!debug) return;
  // `static thread` initializes exactly once, so repeat calls are no-ops.
  static thread logger = thread(cascadeLogTask);
}

// ============================================================================
// Cascade move watcher
// ============================================================================

void watchCascadeMove(const char* label) {
  double start = Brain.timer(msec);

  // The 10 s ceiling is a safety net: if a move somehow never clears
  // isPidActive(), this still returns instead of hanging the tuning routine.
  while (cascade::isPidActive() && Brain.timer(msec) - start < 10000) {
    double height = cascade::height();
    double error = cascade::targetHeight() - height;

    Brain.Screen.setCursor(1, 1);
    Brain.Screen.clearLine(1);
    Brain.Screen.print("tgt %.2f  ht %.2f", cascade::targetHeight(), height);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.clearLine(2);
    Brain.Screen.print("err %.2f  out %.1fV", error, cascade::lastOutput());

    // tgt = -1 means a timed move, which has no height target at all. lidar is
    // the sensor read again right here, -1 once the lift leaves its range --
    // which for anything but a move near the floor is most of the trace.
    printf("%s t=%.0f tgt=%.2f ht=%.2f err=%.2f out=%.2f lidar=%.2f\n",
           label, Brain.timer(msec) - start, cascade::targetHeight(), height,
           error, cascade::lastOutput(), cascade::lidarInches());
    wait(50, msec);
  }

  wait(1, sec);  // settle on the brake-hold before reading the final error
  printf("%s FINAL tgt=%.2f ht=%.2f err=%.2f lidar=%.2f btm=%s\n",
         label, cascade::targetHeight(), cascade::height(),
         cascade::targetHeight() - cascade::height(), cascade::lidarInches(),
         cascade::atBottom() ? "yes" : "no");
}
