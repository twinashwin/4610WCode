/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  config/devices.h                                                          */
/*                                                                            */
/*  Every physical device on the robot, declared once here and defined in     */
/*  config/devices.cpp. This is the single place to look up "what is plugged  */
/*  into which port".                                                         */
/*                                                                            */
/*  This header is pulled in by include/vex.h, so every file in the project   */
/*  can see these devices without including anything itself. It also pulls in */
/*  config/tuning.h, which means the tuning constants are globally visible    */
/*  the same way.                                                             */
/*                                                                            */
/*  `using namespace vex;` lives here on purpose. It is what lets the rest of */
/*  the code write `motor`, `thread`, `msec`, `fwd` etc. unqualified. Do not  */
/*  remove it without being ready to qualify several hundred call sites.      */
/*                                                                            */
/*  NAMING WARNING: the names in the "drivetrain / odometry" section below    */
/*  are referenced by the template library in src/motor-control.cpp. Renaming */
/*  any of them breaks the library. Everything else in this file is ours      */
/*  alone and safe to rename.                                                 */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __DEVICES_H__
#define __DEVICES_H__

using namespace vex;

#include "config/tuning.h"

// The brain itself. Also the owner of the 3-wire port used by the pistons
// below, and of Brain.timer(msec), which the whole codebase uses for timing.
extern brain Brain;

// ============================================================================
// Controller
// ============================================================================

extern controller controller_1;

// ============================================================================
// Drivetrain  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

// Six-motor drive. The *1 and *3 motors are blue (ratio6_1) cartridges; the
// *2 motors are green (ratio18_1) and geared up, so their encoders read a
// different number of degrees per inch than the others. Anything that reads
// drive encoders for distance should go through the library's
// getLeftRotationDegree()/getRightRotationDegree(), which average the group.
extern motor left_chassis1;
extern motor left_chassis2;
extern motor left_chassis3;
extern motor right_chassis1;
extern motor right_chassis2;
extern motor right_chassis3;

// The groups the library actually drives. driveChassis()/stopChassis() and
// every motion function in src/motor-control.cpp command these two.
extern motor_group left_chassis;
extern motor_group right_chassis;

// ============================================================================
// Cascade lift + intake
// ============================================================================

// The two lift motors. Direction convention: spin(reverse, ...) raises the
// cascade. Owned by subsystems/cascade.h.
extern motor left_cascade;
extern motor right_cascade;

// The intake roller. Independent of the lift -- these used to be ratcheted
// together and always commanded as one, which is why older code drove all
// three motors from a single function. Owned by subsystems/intake.h.
extern motor intake_motor;


// ============================================================================
// Odometry sensors  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

// Heading source for everything: odometry, turns, and heading correction.
// Note the library reads inertial_sensor.rotation(), a free-running
// accumulator, NOT .heading(). setHeading() will not reset it; use
// setRotation() (or the library's setPos()).
extern inertial inertial_sensor;

// Unpowered tracking wheels. Whether each one is actually used is controlled
// by using_horizontal_tracker / using_vertical_tracker in config/tuning.h.
extern rotation horizontal_tracker;
extern rotation vertical_tracker;

// Field-wall distance sensors, used by the library's resetPositionFront() /
// resetPositionBack() / resetPositionLeft() / resetPositionRight() to snap the
// odometry pose back to a known coordinate off a wall. Their mounting offsets
// are in config/tuning.h.
extern distance front_sensor;
extern distance left_sensor;
extern distance right_sensor;
extern distance back_sensor;

// ============================================================================
// Cascade height sensor
// ============================================================================

// Upward-facing lidar that measures how high the cascade is.
//
// Reads ~0 in at the bottom and grows to ~40.7 in at the top hard stop, so the
// raw reading IS the height -- no inversion needed.
//
// Two failure modes to know about, both handled by cascade::height():
//   1. At the very bottom the claw sits closer than the sensor's minimum
//      range, so the raw reading jumps to ~9999 mm. That looks like "very
//      high", not "very low".
//   2. Up high the sensor can briefly lose its target and report the same
//      ~9999 mm.
// Never read this sensor directly for control decisions -- call
// cascade::height(), which returns inches and handles both cases.
extern distance cascade_height_sensor;

// ============================================================================
// Color sort
// ============================================================================

// The two optical sensors that read the color of an incoming game piece. They
// are averaged (see colorsort::hue()) so a piece off-center on one sensor
// still classifies correctly. Their LEDs are switched on in pre-auton.
extern optical pin_color1;
extern optical pin_color2;

// Sits past the color sensors. When it sees an object, a piece being sorted
// has travelled far enough into the intake to be flipped.
extern distance post_flip_sensor;

// ============================================================================
// Pneumatics (3-wire ports)
// ============================================================================

extern digital_out claw;         // G -- grabs a goal
extern digital_out pin_swap;     // D -- flips a wrong-color pin around
extern digital_out hood_piston;  // H -- true = hood down, false = hood up
extern digital_out wing;         // A -- driver-toggled wing

// hood_piston keeps its suffix on purpose: the bare name `hood` is already the
// subsystem namespace in subsystems/hood.h, and a global of the same name at
// the same scope will not compile.

// NOTE: port F is free. It held claw_flip_piston, which rotated the claw to
// flip a cup; the mechanism and both macros that drove it were removed.

// ============================================================================
// VEXcode boilerplate
// ============================================================================

// Enable/disable remote control. Generated by VEXcode; nothing reads it.
extern bool RemoteControlCodeEnabled;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 *
 * This should be called at the start of your int main function.
 */
void vexcodeInit(void);

#endif // __DEVICES_H__
