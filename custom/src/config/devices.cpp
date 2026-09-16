/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/devices.cpp                                                        */
/*                                                                            */
/*  Constructs every device on the robot. This file is the port map: if you    */
/*  unplug something and move it, this is the only file that has to change.    */
/*                                                                            */
/*  Declarations and per-device documentation are in config/devices.h.         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"

using namespace vex;

brain Brain;

// ============================================================================
// Controller
// ============================================================================

controller controller_1 = controller();

// ============================================================================
// Drivetrain
// ============================================================================

// Left side is reversed (third argument true) so that positive voltage drives
// the robot forward on both sides.
motor left_chassis1 = motor(PORT13, ratio6_1, true);
motor left_chassis2 = motor(PORT4, ratio18_1, true);
motor left_chassis3 = motor(PORT8, ratio6_1, true);

motor right_chassis1 = motor(PORT18, ratio6_1, false);
motor right_chassis2 = motor(PORT6, ratio18_1, false);
motor right_chassis3 = motor(PORT7, ratio6_1, false);

motor_group left_chassis = motor_group(left_chassis1, left_chassis2, left_chassis3);
motor_group right_chassis = motor_group(right_chassis1, right_chassis2, right_chassis3);

// ============================================================================
// Cascade lift
// ============================================================================

// right_cascade is reversed so both lift motors raise the cascade on the same
// command.
motor left_cascade = motor(PORT9, ratio6_1, false);
motor right_cascade = motor(PORT10, ratio6_1, true);

// ============================================================================
// Intake
// ============================================================================

// Runs independently of the lift. Reversed so positive voltage intakes.
motor intake_motor = motor(PORT1, ratio6_1, true);


// ============================================================================
// Odometry sensors
// ============================================================================

inertial inertial_sensor = inertial(PORT12);

rotation horizontal_tracker = rotation(PORT17, false);
rotation vertical_tracker = rotation(PORT19, false);

distance front_sensor = distance(PORT16);
distance left_sensor = distance(PORT21);
distance right_sensor = distance(PORT14);
distance back_sensor = distance(PORT5);

// ============================================================================
// Cascade height sensor
// ============================================================================

// Read this through cascade::height() rather than directly -- see the warning
// in config/devices.h about its two blind zones and the trusted band.
distance cascade_height_sensor = distance(PORT11);

// ============================================================================
// Color sort
// ============================================================================

optical pin_color = optical(PORT2);

distance post_flip_sensor = distance(PORT20);

// ============================================================================
// Pneumatics (3-wire ports)
// ============================================================================

// Bottom-of-travel limit switch. Closes when the cascade lands on it, and that
// is the definition of the bottom -- see subsystems/cascade.h.
//
// PLACEHOLDER until the switch is actually on the robot. Confirm the port
// matches how it gets wired, then set cascade_limit_installed = true in
// config/tuning.cpp -- until that flag is set nothing reads this, and the lift
// keeps its old sensor-based bottom.
limit cascade_bottom = limit(Brain.ThreeWirePort.E);

digital_out claw_piston = digital_out(Brain.ThreeWirePort.F);
digital_out claw_position = digital_out(Brain.ThreeWirePort.G);
digital_out pin_swap = digital_out(Brain.ThreeWirePort.D);
digital_out wing = digital_out(Brain.ThreeWirePort.A);

// ============================================================================
// VEXcode boilerplate
// ============================================================================

bool RemoteControlCodeEnabled = true;

void vexcodeInit(void) {
  // nothing to initialize -- real startup work happens in runPreAutonomous()
  // in pre-auton.cpp
}
