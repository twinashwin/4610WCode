  #include "vex.h"
  #include "motor-control.h"
  #include "utils.h"
  #include <cmath>
  #include <string>
  #include "../custom/include/autonomous.h"
  #include "../custom/include/robot-config.h"
  #include "../custom/include/user.h"

  // Modify autonomous, driver, or pre-auton code below

  // Launches the odometry thread that integrates x_pos/y_pos. First called from
  // runPreAutonomous so the pose is live for the whole session (pre-auton debug
  // screen, autonomous, and driver). The `static thread` initializes exactly
  // once, so the later calls in runAutonomous/runDriver are no-ops and only a
  // single tracker ever runs.
  static void startTracking() {
    if (using_horizontal_tracker && using_vertical_tracker) {
      static thread odom = thread(trackXYOdomWheel);
    } else if (using_horizontal_tracker) {
      static thread odom = thread(trackXOdomWheel);
    } else if (using_vertical_tracker) {
      static thread odom = thread(trackYOdomWheel);
    } else {
      static thread odom = thread(trackNoOdomWheel);
    }
  }

  void runAutonomous() {
    // PID tuning auton -- runs immediately when autonomous starts.
    //   mode 1: forward/back PID -> drive forward 48"
    //   mode 2: turn PID         -> turn to 90 degrees
    startTracking(); // make sure odometry is running during the test
    int pid_mode = 2;
    //calibratePID(pid_mode);
    qual_right();
  }

  // controller_1 input variables (snake_case)
  int ch1, ch2, ch3, ch4;
  bool l1, l2, r1, r2;
  bool button_a, button_b, button_x, button_y;
  bool button_up_arrow, button_down_arrow, button_left_arrow, button_right_arrow;
  int chassis_flag = 0;

/*
 * controlNormalized
 * Curvature-style drive using controller_1's left stick (Axis3 fwd/back, Axis1 turn),
 * normalized so forward and turn never exceed the larger of the two inputs.
 */
void controlNormalized() {
  while (true) {
    double forward = deadband(controller_1.Axis3.value(), 10);
    double turn = deadband(controller_1.Axis1.value(), 10);
    double normal = fabs(turn) + fabs(forward);
    double fResult = 0, tResult = 0;
    if (normal != 0) {
      fResult = forward / normal, tResult = turn / normal;
      if (fabs(turn) > fabs(forward)) {
        fResult *= fabs(turn);
        tResult *= fabs(turn);
      } else {
        fResult *= fabs(forward);
        tResult *= fabs(forward);
      }
    }
    left_chassis.spin(fwd, (fResult + tResult) * 0.12, volt);
    right_chassis.spin(fwd, (fResult - tResult) * 0.12, volt);
    wait(10, msec);
  }
}
 
// Shared color-sort state. `power` is the forward intake command (pct) that both
// cascadeIntake and colorSort drive, so colorSort can jog the intake mid-flip.
std::string expectedColor = "Blue";
int defaultPower = 100;
int power;
int currentTime = 0;
int timeLimit = 3000;


  bool intaking = false;

  /*
  * cascadeIntake
  * Runs the cascade lift + intake together off controller_1's R1/R2 bumpers.
  * R2 = cascade up (fixed), R1 = intake/down at the shared `power` (so colorSort
  * can modulate it). L1/L2 select the color the sorter should keep.
  */
  void cascadeIntake() {
    while (true) {
      if (controller_1.ButtonR2.pressing()) {
        // cascade up
        intaking = false;
        leftCascade.spin(reverse, 12, volt);
        rightCascade.spin(reverse, 12, volt);
        intake.spin(reverse, 12, volt);
      } else if (controller_1.ButtonR1.pressing()) {
        // intake / cascade down at the shared power (colorSort-modulated)
        intaking = true;
        leftCascade.spin(fwd, power, pct);
        rightCascade.spin(fwd, power, pct);
        intake.spin(fwd, power, pct);
      }
      else {
        intaking = false;
        leftCascade.stop();
        rightCascade.stop();
        intake.stop();
      }

      // Pick the color the sorter keeps (the other colors get flipped out)
      if (controller_1.ButtonL1.pressing()) {
        expectedColor = "Blue";
      } else if (controller_1.ButtonL2.pressing()) {
        expectedColor = "Yellow";
      }
      wait(10, msec);
    }
  }




  void flipCup(){
      while(1){
          if(controller_1.ButtonDown.pressing()){
              while(controller_1.ButtonDown.pressing()){
                  wait(10,msec);
              }
              while(clawHeight.objectDistance(mm) < 15){
                  leftCascade.spin(reverse,12,volt);
                  rightCascade.spin(reverse,12,volt);
                  intake.spin(reverse,12,volt);
              }

              clawFlip.set(!clawFlip.value());

          }
      }
  }

  void changeGrabPoint(){
      while(1){
          if(controller_1.ButtonRight.pressing()){
              while(controller_1.ButtonRight.pressing()){
                  wait(10,msec);
              }

              claw.set(false);
              wait(10,msec);

              while(clawHeight.objectDistance(mm) < 70){
                  leftCascade.spin(reverse,12,volt);
                  rightCascade.spin(reverse,12,volt);
                  intake.spin(reverse,12,volt);
              }

              claw.set(true);



              while(clawHeight.objectDistance(mm) < 15){
                  leftCascade.spin(reverse,12,volt);
                  rightCascade.spin(reverse,12,volt);
                  intake.spin(reverse,12,volt);
              }

          }
      }
  }

  void cupUp(){
      while(1){
          if(!intaking && clawHeight.objectDistance(mm) < 15 && claw.value()==1){
                while(clawHeight.objectDistance(mm) < 15){
                leftCascade.spin(reverse,12,volt);
                rightCascade.spin(reverse,12,volt);
                intake.spin(reverse,12,volt);          
              }
          }
          wait(10,msec) ;     
      }
  }



  bool drive_code = false;
  bool determined = false;

  // Debug toggle: when true, the brain screen shows the live odom pose instead
  // of the pre-match driver/no-driver selector. Flip to false for competition.
  bool debug = true;

  static bool isRed() {
    return Brain.Screen.xPosition() > 0 && Brain.Screen.xPosition() < 240 &&
          Brain.Screen.yPosition() > 0 && Brain.Screen.yPosition() < 240;
  }

  static bool isBlue() {
    return Brain.Screen.xPosition() > 240 && Brain.Screen.xPosition() < 480 &&
          Brain.Screen.yPosition() > 0 && Brain.Screen.yPosition() < 240;
  }

  /*
  * selector
  * Pre-match touchscreen prompt: red half picks "No Driver" (cascade/intake
  * only), blue half picks full driver control. Blocks until the operator taps
  * a side.
  */
  void selector() {
    Brain.Screen.setFillColor(red);
    Brain.Screen.drawRectangle(0, 0, 240, 240);
    Brain.Screen.printAt(80, 120, "No Driver");

    Brain.Screen.setFillColor(blue);
    Brain.Screen.drawRectangle(240, 0, 240, 240);
    Brain.Screen.printAt(320, 120, "Driver");

    while (!determined) {
      if (Brain.Screen.pressing() && isRed()) {
        drive_code = false;
        determined = true;
      } else if (Brain.Screen.pressing() && isBlue()) {
        drive_code = true;
        determined = true;
      }
      wait(10, msec);
    }
  }

  /*
  * debugScreen
  * If `debug` is true, continuously prints the live odom pose (x_pos, y_pos and
  * inertial heading/theta) to the brain screen -- blocks so it stays up while
  * you watch the numbers. If `debug` is false, falls through to the normal
  * pre-match auto selector instead.
  */
  void debugScreen() {
    if (!debug) {
      selector();
      return;
    }

    Brain.Screen.setFont(mono30);
    while (true) {
      Brain.Screen.clearScreen();
      Brain.Screen.setPenColor(white);
      Brain.Screen.printAt(20, 60,  "X:     %.2f", x_pos);
      Brain.Screen.printAt(20, 110, "Y:     %.2f", y_pos);
      Brain.Screen.printAt(20, 160, "Theta: %.2f", getInertialHeading());
      wait(50, msec);
    }
  }

  // ===========================================================================
  // Color sort — flip out any intaked game piece that isn't `expectedColor`
  // ===========================================================================

// Average hue of the two color sensors
double getHue() {
  return (pinColor1.hue() + pinColor2.hue()) / 2;
}

  // True if either color sensor sees a nearby object
  bool isNear() {
    return pinColor1.isNearObject() || pinColor2.isNearObject();
  }

// Hue-band edges (degrees). Pins read ~red 10, yellow 60, blue 220 on the V5
// optical; verify with the raw hue on the controller screen and tune here.
const double RED_MAX_HUE = 40;     // <= this -> Red
const double YELLOW_MAX_HUE = 130; // between RED_MAX and this -> Yellow; above -> Blue

// Classify a raw hue value into a color band
std::string classifyHue(double hue) {
  if (hue <= RED_MAX_HUE) {
    return "Red";
  } else if (hue <= YELLOW_MAX_HUE) {
    return "Yellow";
  } else {
    return "Blue";
  }
}

  // Classify the nearby piece by hue band, or "None Detected" if nothing is near
  std::string trueColor() {
    if (isNear()) {
      return classifyHue(getHue());
    } else {
      return "None Detected";
    }
  }

  // Creep speed (pct) while feeding a wrong-orientation pin up to the swapper
  const int SLOW_POWER = 40;
  const int SLOWER_POWER = 30;
  // postFlip reading (mm) below which the pin has reached the swap mechanism
  const double POSTFLIP_TRIGGER_MM = 150;
  // How long to hold SLOW_POWER after detection before easing to SLOWER_POWER
  const int WAIT_TOFLIP_MS = 200;
  const int SLOW_TO_SLOWER_MS = 125;
  // Brief reverse to seat the pin once it reaches postFlip, before the flip
  const int REVERSE_POWER = -25; // reverse speed (pct)
  const int REVERSE_MS = 170;   // reverse duration
  // Dwell after firing pinSwap before resuming full speed
  const int SWAP_SETTLE_MS = 300;
  // Post-flip jog: nudge forward, then kick reverse, before resuming full speed
  const int POSTFLIP_FWD_POWER = 10;   // forward speed (pct)
  const int POSTFLIP_FWD_MS = 50;     // forward duration
  const int POSTFLIP_REV_POWER = -100; // reverse speed (pct)
  const int POSTFLIP_REV_MS = 250;     // reverse duration

  /*
  * colorSort
  * Watches the intake color sensors for the leading half of an incoming pin.
  * If the leading color matches expectedColor the pin passes through at full
  * speed. Otherwise the intake slows to SLOW_POWER until the pin reaches the
  * postFlip distance sensor, stops, toggles the pinSwap solenoid to flip the
  * pin's orientation, and resumes full speed after a short settle. If the pin
  * never reaches postFlip within timeLimit, full speed resumes anyway. Drives
  * the shared `power` variable, which cascadeIntake applies while R1 is held.
  */
  void colorSort() {
    // After a flip, the pin reverses back past the sensors; suppress that one
    // re-detection so a just-flipped pin passes through instead of re-flipping.
    bool ignoreNext = false;
    while (true) {
      std::string leadingColor = trueColor();
      if (leadingColor != "None Detected" && leadingColor != expectedColor) {
        if (ignoreNext) {
          // Second pass of the just-flipped pin: let it through at full speed
          power = defaultPower;
          while (isNear()) {
            wait(10, msec);
          }
          ignoreNext = false;
          wait(10, msec);
          continue;
        }

        power = SLOW_POWER;
        currentTime = 0;
        bool arrived = false;
        while (currentTime < timeLimit) {
          // Ease from SLOW_POWER down to SLOWER_POWER after the initial window
          if (currentTime >= SLOW_TO_SLOWER_MS) {
            power = SLOWER_POWER;
          }
          if (postFlip.objectDistance(mm) < POSTFLIP_TRIGGER_MM) {
            arrived = true;
            break;
          }
          wait(10, msec);
        }

        if (arrived) {
          // Back the pin off briefly to seat it before the flip
          power = REVERSE_POWER;
          wait(REVERSE_MS, msec);
          power = 0;
          wait(WAIT_TOFLIP_MS, msec);
          // The solenoid has no auto-retract; either stroke performs a swap
          pinSwap.set(false);
          wait(SWAP_SETTLE_MS, msec);

          // Post-flip jog: nudge forward, then kick reverse to settle the pin
          power = POSTFLIP_FWD_POWER;
          wait(POSTFLIP_FWD_MS, msec);
          power = POSTFLIP_REV_POWER;
          wait(POSTFLIP_REV_MS, msec);

          // The reverse jog drags the pin back over the sensors; skip that hit
          ignoreNext = true;
        }
        power = defaultPower;

        // Don't re-arm until this pin has cleared the color sensors
        while (isNear()) {
          wait(10, msec);
        }
      }
      wait(10, msec);
    }
  }

  // Ticks the color-sort timer used to bound each sort attempt
  void colorSort_Timer() {
    while (true) {
      currentTime += 10;
      wait(10, msec);
    }
  }

  /*
  * pinSwapWatchdog
  * Retracts the pinSwap solenoid once postFlip has seen nothing for timeLimit
  * (3 s). Any detection at postFlip restarts the timer, so the solenoid stays
  * extended as long as pins keep passing through.
  */
  void pinSwapWatchdog() {
    int idle = 0;
    while (true) {
      if (postFlip.objectDistance(mm) < POSTFLIP_TRIGGER_MM) {
        idle = 0; // saw a pin -> restart the timer
      } else {
        idle += 10;
        if (idle >= timeLimit) {
          pinSwap.set(true);
        }
      }
      wait(10, msec);
    }
  }

  /*
  * toggleToggle
  * Toggles the pneumatic wing on each press-and-release of ButtonB.
  */
  void toggleToggle() {
    bool winged = false;
    while (true) {
      if (controller_1.ButtonB.pressing()) {
        while (controller_1.ButtonB.pressing()) {
          wait(10, msec);
        }
        winged = !winged;
      }
      wing.set(winged);
      wait(10, msec);
    }
  }

  void clawToggle() {
    bool winged = false;
    while (true) {
      if (controller_1.ButtonA.pressing()) {
        while (controller_1.ButtonA.pressing()) {
          wait(10, msec);
        }
        winged = !winged;
      }
      claw.set(winged);
      wait(10, msec);
    }
  }

  void getPoint(){
    while(1){
      if(controller_1.ButtonX.pressing()){
          while(controller_1.ButtonX.pressing()){
              wait(10,msec);
          }
          std::cout << "(" << x_pos << ", " << y_pos << ", " << getInertialHeading() << ")\n";
      }
    }
  }

  void runDriver() {
    claw.set(false);
    stopChassis(coast);
    heading_correction = false;
    leftCascade.resetPosition();

    startTracking(); // no-op if pre-auton already started it; safety net otherwise

    // Seed the driver-start pose atomically through the odom loop (setPos) so it
    // can't race the already-running tracker. Uses setRotation internally, which
    // is what getInertialHeading()/odom read -- setHeading() would not reset it.
    setPos(0, -48, 0);

    thread cascade = thread(cascadeIntake);
    thread claw_raise = thread(cupUp);
    thread sort = thread(colorSort);
    thread sort_timer = thread(colorSort_Timer);
    thread pin_swap_watchdog = thread(pinSwapWatchdog);
    thread wing_toggle = thread(toggleToggle);
    thread switch_grab_point = thread(changeGrabPoint);
    thread flip_cup = thread(flipCup);
    thread claw = thread(clawToggle);
    thread get_point = thread(getPoint);
    thread drive;
    //if (drive_code) {
    //  drive = thread(controlNormalized);
    //}

    while (true) {
      // [-100, 100] for controller stick axis values
      ch1 = controller_1.Axis1.value();
      ch2 = controller_1.Axis2.value();
      ch3 = controller_1.Axis3.value();
      ch4 = controller_1.Axis4.value();

      // true/false for controller button presses
      l1 = controller_1.ButtonL1.pressing();
      l2 = controller_1.ButtonL2.pressing();
      r1 = controller_1.ButtonR1.pressing();
      r2 = controller_1.ButtonR2.pressing();
      button_a = controller_1.ButtonA.pressing();
      button_b = controller_1.ButtonB.pressing();
      button_x = controller_1.ButtonX.pressing();
      button_y = controller_1.ButtonY.pressing();
      button_up_arrow = controller_1.ButtonUp.pressing();
      button_down_arrow = controller_1.ButtonDown.pressing();
      button_left_arrow = controller_1.ButtonLeft.pressing();
      button_right_arrow = controller_1.ButtonRight.pressing();

      // default split arcade drive while not running the full controlNormalized thread
  //    if (!drive_code) {
        // split arcade drive (Axis3 fwd/back, Axis1 turn)
      //controlNormalized();
      double forwardSpeed = ch3 * 0.12;
      double turn = ch1 * 0.12;
      driveChassis(forwardSpeed + turn, forwardSpeed - turn);
      //}

      wait(10, msec);
    }
  }

  void runPreAutonomous() {
      // Initializing Robot Configuration. DO NOT REMOVE!
    vexcodeInit();

    // Color-sort sensor setup
    power = defaultPower;
    pinColor1.setLight(ledState::on);
    pinColor1.setLightPower(100, pct);
    pinColor1.integrationTime(25);
    pinColor2.setLight(ledState::on);
    pinColor2.setLightPower(100, pct);
    pinColor2.integrationTime(25);
    pinSwap.set(true); // retract the solenoid at start
    inertial_sensor.calibrate();
    while (inertial_sensor.isCalibrating()) {
      wait(10, msec);
    }
    controller_1.Screen.clearScreen();
    controller_1.rumble("."); // short rumble to indicate calibration complete

    // Start odometry here so the pose is live for the whole session -- pre-auton
    // (debug screen), autonomous, and driver. startTracking() spawns a single
    // static thread, so the later calls in runAutonomous/runDriver are no-ops
    // and this one thread keeps integrating across every period.
    startTracking();

    // Debug: show live odom pose; otherwise let the operator pick driver mode
    // on the brain touchscreen. (In debug mode this blocks, holding the pose
    // readout on screen until the match starts.)
    debugScreen();
    // Note: the drive encoders were already zeroed by startTracking() (each
    // tracker calls resetChassis() at startup), so we deliberately do NOT reset
    // them again here -- doing so mid-flight would jolt the live odom pose.
  }