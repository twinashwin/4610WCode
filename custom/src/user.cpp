#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include <cmath>
#include "../custom/include/autonomous.h"
#include "../custom/include/robot-config.h"
#include "../custom/include/user.h"

// Modify autonomous, driver, or pre-auton code below

void runAutonomous() {
  int auton_selected = 3;
  switch(auton_selected) {
    case 1:
      break; 
    case 5:
      break;
    case 6:
      break;
    case 7:
      break;
    case 8:
      break;
    case 9:
      break;
  }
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
 
/*
 * cascadeIntake
 * Runs the cascade lift + intake together off controller_1's R1/R2 bumpers.
 */
void cascadeIntake() {
  while (true) {
    if (controller_1.ButtonR2.pressing()) {
      // cascade up
      leftCascade.spin(reverse, 12, volt);
      rightCascade.spin(reverse, 12, volt);
      intake.spin(reverse, 12, volt);
    } else if (controller_1.ButtonR1.pressing()) {
      // cascade down
      leftCascade.spin(fwd, 12, volt);
      rightCascade.spin(fwd, 12, volt);
      intake.spin(fwd, 12, volt);

    }
    else {
      leftCascade.stop();
      rightCascade.stop();
      intake.stop();
    }
    wait(10, msec);
  }
}

// Degrees of cascade motor rotation to raise ~1 inch. Tune to your sprocket geometry.
const double CLAW_RAISE_DEGREES = 200;

void clawAutoRaise() {
  bool prev_claw_closed = false;
  while (true) {
    bool claw_closed = !claw.value(); // false = closed
    bool at_bottom = leftCascade.position(degrees) < 50;
    bool just_closed = claw_closed && !prev_claw_closed;

      /**
        if (just_closed && at_bottom) {
          leftCascade.spinFor(reverse, CLAW_RAISE_DEGREES, degrees, 8, volt, false);
          rightCascade.spinFor(reverse, CLAW_RAISE_DEGREES, degrees, 8, volt, false);
        }
      */
      prev_claw_closed = claw_closed;
    wait(10, msec);
  }
}

bool drive_code = false;
bool determined = false;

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

static int page = 1;

static float telemetryX() {
  return drive_code ? 30 : 15;
}

/*
 * updatePage
 * Cycles the brain screen telemetry page (1-4) each time the screen is
 * tapped and released.
 */
void updatePage() {
  while (true) {
    if (Brain.Screen.pressing()) {
      while (Brain.Screen.pressing()) {
        wait(10, msec);
      }
      page++;
    }
    if (page >= 5) {
      page = 1;
    }
    wait(10, msec);
  }
}

/*
 * brainDisplay
 * Continuously redraws motor diagnostics (power/temperature/torque/velocity)
 * on the brain screen, switching layout based on drive_code.
 */
void brainDisplay() {
  while (true) {
    Brain.Screen.setFillColor(white);
    Brain.Screen.drawRectangle(0, 50, 480, 190);
    Brain.Screen.setPenColor(black);
    if (!drive_code) {
      Brain.Screen.setFont(mono15);
      if (page == 1) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Friction: %f", intake.power());
        Brain.Screen.printAt(telemetryX(), 100, "Left Cascade --> Friction: %f", leftCascade.power());
        Brain.Screen.printAt(telemetryX(), 130, "Right Cascade --> Friction: %f", rightCascade.power());
      } else if (page == 2) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Temperature: %f", intake.temperature());
        Brain.Screen.printAt(telemetryX(), 100, "Left Cascade --> Temperature: %f", leftCascade.temperature());
        Brain.Screen.printAt(telemetryX(), 130, "Right Cascade --> Temperature: %f", rightCascade.temperature());
      } else if (page == 3) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Torque: %f", intake.torque());
        Brain.Screen.printAt(telemetryX(), 100, "Left Cascade --> Torque: %f", leftCascade.torque());
        Brain.Screen.printAt(telemetryX(), 130, "Right Cascade --> Torque: %f", rightCascade.torque());
      } else if (page == 4) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Velocity: %f", intake.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 100, "Left Cascade --> Velocity: %f", leftCascade.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 130, "Right Cascade --> Velocity: %f", rightCascade.velocity(pct));
      }
    } else {
      Brain.Screen.setFont(mono12);
      if (page == 1) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Friction: %f", intake.power());
        Brain.Screen.printAt(telemetryX(), 80, "Left Cascade --> Friction: %f", leftCascade.power());
        Brain.Screen.printAt(telemetryX(), 90, "Right Cascade --> Friction: %f", rightCascade.power());

        Brain.Screen.printAt(telemetryX(), 110, "L1 --> Friction: %f", left_chassis1.power());
        Brain.Screen.printAt(telemetryX(), 120, "L2 --> Friction: %f", left_chassis2.power());
        Brain.Screen.printAt(telemetryX(), 130, "L3 --> Friction: %f", left_chassis3.power());

        Brain.Screen.printAt(telemetryX(), 150, "R1 --> Friction: %f", right_chassis1.power());
        Brain.Screen.printAt(telemetryX(), 160, "R2 --> Friction: %f", right_chassis2.power());
        Brain.Screen.printAt(telemetryX(), 170, "R3 --> Friction: %f", right_chassis3.power());
      } else if (page == 2) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Temperature: %f", intake.temperature());
        Brain.Screen.printAt(telemetryX(), 80, "Left Cascade --> Temperature: %f", leftCascade.temperature());
        Brain.Screen.printAt(telemetryX(), 90, "Right Cascade --> Temperature: %f", rightCascade.temperature());

        Brain.Screen.printAt(telemetryX(), 110, "L1 --> Temperature: %f", left_chassis1.temperature());
        Brain.Screen.printAt(telemetryX(), 120, "L2 --> Temperature: %f", left_chassis2.temperature());
        Brain.Screen.printAt(telemetryX(), 130, "L3 --> Temperature: %f", left_chassis3.temperature());

        Brain.Screen.printAt(telemetryX(), 150, "R1 --> Temperature: %f", right_chassis1.temperature());
        Brain.Screen.printAt(telemetryX(), 160, "R2 --> Temperature: %f", right_chassis2.temperature());
        Brain.Screen.printAt(telemetryX(), 170, "R3 --> Temperature: %f", right_chassis3.temperature());
      } else if (page == 3) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Torque: %f", intake.torque());
        Brain.Screen.printAt(telemetryX(), 80, "Left Cascade --> Torque: %f", leftCascade.torque());
        Brain.Screen.printAt(telemetryX(), 90, "Right Cascade --> Torque: %f", rightCascade.torque());

        Brain.Screen.printAt(telemetryX(), 110, "L1 --> Torque: %f", left_chassis1.torque());
        Brain.Screen.printAt(telemetryX(), 120, "L2 --> Torque: %f", left_chassis2.torque());
        Brain.Screen.printAt(telemetryX(), 130, "L3 --> Torque: %f", left_chassis3.torque());

        Brain.Screen.printAt(telemetryX(), 150, "R1 --> Torque: %f", right_chassis1.torque());
        Brain.Screen.printAt(telemetryX(), 160, "R2 --> Torque: %f", right_chassis2.torque());
        Brain.Screen.printAt(telemetryX(), 170, "R3 --> Torque: %f", right_chassis3.torque());
      } else if (page == 4) {
        Brain.Screen.printAt(telemetryX(), 70, "Intake --> Velocity: %f", intake.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 80, "Left Cascade --> Velocity: %f", leftCascade.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 90, "Right Cascade --> Velocity: %f", rightCascade.velocity(pct));

        Brain.Screen.printAt(telemetryX(), 110, "L1 --> Velocity: %f", left_chassis1.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 120, "L2 --> Velocity: %f", left_chassis2.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 130, "L3 --> Velocity: %f", left_chassis3.velocity(pct));

        Brain.Screen.printAt(telemetryX(), 150, "R1 --> Velocity: %f", right_chassis1.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 160, "R2 --> Velocity: %f", right_chassis2.velocity(pct));
        Brain.Screen.printAt(telemetryX(), 170, "R3 --> Velocity: %f", right_chassis3.velocity(pct));
      }
    }
    wait(10, msec);
  }
}

void runDriver() {
  stopChassis(coast);
  heading_correction = false;
  leftCascade.resetPosition();

  thread cascade = thread(cascadeIntake);
  thread claw_raise = thread(clawAutoRaise);
  thread display = thread(brainDisplay);
  thread page_update = thread(updatePage);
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

  // Let the operator pick driver mode on the brain touchscreen
  selector();

  // Calibrate inertial sensor
  inertial_sensor.calibrate();

  // Wait for the Inertial Sensor to calibrate
  while (inertial_sensor.isCalibrating()) {
    wait(10, msec);
  }

  double current_heading = inertial_sensor.heading();
  Brain.Screen.print(current_heading);
  
  // odom tracking
  resetChassis();
  if(using_horizontal_tracker && using_vertical_tracker) {
    thread odom = thread(trackXYOdomWheel);
  } else if (using_horizontal_tracker) {
    thread odom = thread(trackXOdomWheel);
  } else if (using_vertical_tracker) {
    thread odom = thread(trackYOdomWheel);
  } else {
    thread odom = thread(trackNoOdomWheel);
  }
}