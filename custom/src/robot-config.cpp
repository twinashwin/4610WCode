#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;
vex::brain       Brain;

/*================MOTORS==================*/
// Main Controller to control the robot
controller controller_1 = controller();

// Left side drive motors (reversed)
motor left_chassis1 = motor(PORT13, ratio6_1, true);
motor left_chassis2 = motor(PORT4, ratio18_1, true);
motor left_chassis3 = motor(PORT8, ratio6_1, true);

// Right side drive motors (not reversed)
motor right_chassis1 = motor(PORT18, ratio6_1, false);
motor right_chassis2 = motor(PORT6, ratio18_1, false);
motor right_chassis3 = motor(PORT7, ratio6_1, false);

// Cascade/intake motors
motor leftCascade = motor(PORT9,ratio6_1,true);
motor rightCascade = motor(PORT10, ratio6_1,false);
motor intake = motor(PORT1, ratio6_1, false);

// Motor groups for cascade/intake and chassis
motor_group ratchetSystem = (leftCascade, rightCascade, intake);
motor_group left_chassis = motor_group(left_chassis1,left_chassis2,left_chassis3);
motor_group right_chassis = motor_group(right_chassis1,right_chassis2,right_chassis3);

/*================SENSORS==================*/
// Inertial sensor for heading and orientation
inertial inertial_sensor = inertial(PORT12);

// Tracking wheels for odometry / cascade lift tracking
rotation horizontal_tracker = rotation(PORT17, false);
rotation vertical_tracker = rotation(PORT19, false);
// Distance reset sensors
distance front_sensor = distance(PORT16);
// left is actually 21 not a placeholder
distance left_sensor = distance(PORT21);
distance right_sensor = distance(PORT14);
distance back_sensor = distance(PORT5);


distance clawHeight = distance(PORT11);
// Color-sort optical sensors (game-piece color detection)
optical pinColor1 = optical(PORT3);
optical pinColor2 = optical(PORT2);

// Post-flip distance sensor: gates the intake during a color flip
distance postFlip = distance(PORT20);


/*================THREE WIRE DEVICES==================*/
digital_out claw = digital_out(Brain.ThreeWirePort.G);
digital_out clawFlip = digital_out(Brain.ThreeWirePort.H);
digital_out pinSwap = digital_out(Brain.ThreeWirePort.D);
digital_out hood = digital_out(Brain.ThreeWirePort.B);


// Pneumatic toggle (toggled by the driver)
digital_out toggle = digital_out(Brain.ThreeWirePort.A);

// ============================================================================
// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
// ============================================================================

// Distance between the middles of the left and right wheels of the drive (in inches)
double distance_between_wheels = 11.25;

// motor to wheel gear ratio * wheel diameter (in inches) * pi
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;

// PID Constants for movement
// distance_* : Linear PID for straight driving
// turn_*     : PID for turning in place
// heading_correction_* : PID for heading correction during linear movement
double distance_kp = 1.1, distance_ki = 0, distance_kd = 8;
double turn_kp = 0.4, turn_ki = 0.02, turn_kd = 2.13;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;

// cascade_* : Lift height PID (inches from the clawHeight sensor -> volts).
// Tune with calibratePID(3) (set pid_mode = 3 in runAutonomous):
//   1. kd = 0, ki = 0. If the lift crawls or stops short, raise cascade_kp
//      ~50% per run; if it overshoots/oscillates, back off ~25%. Goal: fast
//      approach with at most one small overshoot.
//   2. Add cascade_kd (start at 5x kp, step +5) until the overshoot damps.
//      Jitter means the derivative is amplifying distance-sensor noise ->
//      lower kd (or loosen the tolerances in cascadePIDTask).
//   3. Only if up-moves settle consistently short: try cascade_kf = 1.0 volt
//      first; otherwise ki = 0.02-0.05. stop(hold) holds height after arrival.
double cascade_kp = 3.0, cascade_ki = 0.05, cascade_kd = 18;
double cascade_kf = 1.0; // constant gravity feedforward (volts, + pushes up)

// Enable or disable the use of tracking wheels
bool using_horizontal_tracker = true;  // Set to true if a horizontal tracking wheel is installed and used for odometry
bool using_vertical_tracker = true;   // Set to true if a vertical tracking wheel is installed and used for odometry

// IGNORE THESE IF YOU ARE NOT USING TRACKING WHEELS
// These comments are in the perspective of a top down view of the robot when the robot is facing vertical
// Vertical distance from the center of the bot to the horizontal tracking wheel (in inches, positive is when the wheel is behind the center)
double horizontal_tracker_dist_from_center = 3;
// Horizontal distance from the center of the bot to the vertical tracking wheel (in inches, positive is when the wheel is to the right of the center)
double vertical_tracker_dist_from_center = 0;
double horizontal_tracker_diameter = 2.059; // Diameter of the horizontal tracker wheel (in inches)
double vertical_tracker_diameter = 2.059; // Diameter of the vertical tracker wheel (in inches)

// Distance Reset setup
// If you are not using all four distance sensors, just set the unused ones to 0
// If you are not using distance resets these values will be ignored
// Add your sensor offsets here
// If a sensor is dead-center but 6.5" forward relative to the robot's center:
// double front_sensor_offsetX = 0.0; 
// double front_sensor_offsetY = 6.5;
// For the X offset, a negative value indicates that the sensor is located on the left side of the robot, while a positive value indicates that it is on the right side. 

double front_sensor_offsetX = 6.5; 
double front_sensor_offsetY = 3.6;

double left_sensor_offsetX = -6.5; 
double left_sensor_offsetY = -3.75;

double right_sensor_offsetX = 6.5;
double right_sensor_offsetY = -3.75;

double back_sensor_offsetX = 5.25;
double back_sensor_offsetY = -4.75;

// ============================================================================
// ADVANCED TUNING (OPTIONAL)
// ============================================================================

bool heading_correction = true; // Use heading correction when the bot is stationary

// Set to true for more accuracy and smoothness, false for more speed
bool dir_change_start = true;   // Less accel/decel due to expecting direction change at start of movement
bool dir_change_end = true;     // Less accel/decel due to expecting direction change at end of movement

double min_output = 10; // Minimum output voltage to motors while chaining movements

// Maximum allowed change in voltage output per 10 msec during movement
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;

// Prevents too much slipping during boomerang movements
// Decrease if there is too much drifting and inconsistency during boomerang
// Increase for more speed during boomerang
double chase_power = 2;

// ============================================================================
// DO NOT CHANGE ANYTHING BELOW
// ============================================================================

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void) {
  // nothing to initialize
}
