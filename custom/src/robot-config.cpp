#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;
vex::brain       Brain;

controller controller_1 = controller();

motor left_chassis1 = motor(PORT13, ratio6_1, true);
motor left_chassis2 = motor(PORT2, ratio18_1, true);
motor left_chassis3 = motor(PORT8, ratio6_1, true);

motor right_chassis1 = motor(PORT18, ratio6_1, false);
motor right_chassis2 = motor(PORT6, ratio18_1, false);
motor right_chassis3 = motor(PORT7, ratio6_1, false);

motor leftCascade = motor(PORT9,ratio6_1,false);
motor rightCascade = motor(PORT10, ratio6_1,true);
motor intake = motor(PORT1, ratio6_1, true);

motor_group ratchetSystem = (leftCascade, rightCascade, intake);

motor_group left_chassis = motor_group(left_chassis1,left_chassis2,left_chassis3);
motor_group right_chassis = motor_group(right_chassis1,right_chassis2,right_chassis3);

inertial inertial_sensor = inertial(PORT21);

// Format is rotation(port, reversed)
// just set these to random ports if you don't use tracking wheels
rotation horizontal_tracker = rotation(PORT21, true);
rotation vertical_tracker = rotation(PORT21, true);
rotation cascade_tracker = rotation(PORT21, true);
// Distance reset sensors
// Set these to random ports if you are not using distance resets
distance front_sensor = distance(PORT21);
distance left_sensor = distance(PORT21);
distance right_sensor = distance(PORT21);
distance back_sensor = distance(PORT21);

digital_out claw = digital_out(Brain.ThreeWirePort.A);
digital_out clawFlip = digital_out(Brain.ThreeWirePort.B);
digital_out pinSwap = digital_out(Brain.ThreeWirePort.C);

// game specific devices for high stakes

// ============================================================================
// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
// ============================================================================

// Distance between the middles of the left and right wheels of the drive (in inches)
double distance_between_wheels = 11.5;

// motor to wheel gear ratio * wheel diameter (in inches) * pi
double wheel_distance_in = (36.0 / 48.0) * 2.75 * M_PI;

// PID Constants for movement
// distance_* : Linear PID for straight driving
// turn_*     : PID for turning in place
// heading_correction_* : PID for heading correction during linear movement
double distance_kp = 1.1, distance_ki = 0.1, distance_kd = 7;
double turn_kp = 0.3, turn_ki = 0, turn_kd = 2.5;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;

// Enable or disable the use of tracking wheels
bool using_horizontal_tracker = true;  // Set to true if a horizontal tracking wheel is installed and used for odometry
bool using_vertical_tracker = true;   // Set to true if a vertical tracking wheel is installed and used for odometry

// IGNORE THESE IF YOU ARE NOT USING TRACKING WHEELS
// These comments are in the perspective of a top down view of the robot when the robot is facing vertical
// Vertical distance from the center of the bot to the horizontal tracking wheel (in inches, positive is when the wheel is behind the center)
double horizontal_tracker_dist_from_center = 2.71875;
// Horizontal distance from the center of the bot to the vertical tracking wheel (in inches, positive is when the wheel is to the right of the center)
double vertical_tracker_dist_from_center = 0;
double horizontal_tracker_diameter = 2.125; // Diameter of the horizontal tracker wheel (in inches)
double vertical_tracker_diameter = 2.125; // Diameter of the vertical tracker wheel (in inches)

// Distance Reset setup
// If you are not using all four distance sensors, just set the unused ones to 0
// If you are not using distance resets these values will be ignored
// Add your sensor offsets here
// If a sensor is dead-center but 6.5" forward relative to the robot's center:
// double front_sensor_offsetX = 0.0; 
// double front_sensor_offsetY = 6.5;
// For the X offset, a negative value indicates that the sensor is located on the left side of the robot, while a positive value indicates that it is on the right side. 

double front_sensor_offsetX = 0.0; 
double front_sensor_offsetY = 0.0;

double left_sensor_offsetX = 0.0; 
double left_sensor_offsetY = 0.0;

double right_sensor_offsetX = 0.0;
double right_sensor_offsetY = 0.0;

double back_sensor_offsetX = 0.0;
double back_sensor_offsetY = 0.0;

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
