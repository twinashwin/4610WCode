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
/*  are referenced by the motion library in custom/src/motion/. Renaming      */
/*  any of them breaks the library. Everything else in this file is ours      */
/*  alone and safe to rename.                                                 */
/*                                                                            */
/*  There are no 3-wire devices since the 2026-09-22 rebuild: no pneumatics.  */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __DEVICES_H__
#define __DEVICES_H__

using namespace vex;

#include "config/tuning.h"

// The brain itself, and the owner of Brain.timer(msec), which the whole
// codebase uses for timing.
extern brain Brain;

// ============================================================================
// Controller
// ============================================================================

extern controller controller_1;

// ============================================================================
// Drivetrain  -- LIBRARY-REFERENCED NAMES, DO NOT RENAME
// ============================================================================

// Four-motor drive, two blue (ratio6_1) cartridges per side on the same
// 36:48 gearing, 450 rpm at the wheel. Anything that reads drive encoders for
// distance should go through the library's getLeftRotationDegree() /
// getRightRotationDegree(), which average each group; with every motor on one
// gearing that average is on a true inches scale through wheel_distance_in.
extern motor left_chassis1;
extern motor left_chassis2;
extern motor right_chassis1;
extern motor right_chassis2;

// The groups the library actually drives. driveChassis()/stopChassis() and
// every motion function in custom/src/motion/ command these two.
extern motor_group left_chassis;
extern motor_group right_chassis;

// ============================================================================
// Cascade lift
// ============================================================================

// The four lift motors (half_cascade is a 5.5 W). Direction convention:
// spin(reverse, ...) raises the cascade. Owned by subsystems/cascade.h, which
// only ever drives them as one. Their encoders are THE lift height -- there is
// no winch sensor, lidar or limit switch -- zeroed once in pre-auton with the
// lift down. Read it through cascade::height() / cascade::heightDeg().
extern motor left_cascade;
extern motor mid_cascade;
extern motor right_cascade;
extern motor half_cascade;

// ============================================================================
// Claw
// ============================================================================

// The ratchet claw's one 5.5 W motor: fwd opens; reverse closes, then runs the
// rollers once shut. Polarity is the reversed flag in devices.cpp. Owned by
// subsystems/claw.h.
extern motor claw_motor;

// The claw lidar, looking into the claw's mouth: a piece inside claw_piece_in
// stops the rollers, and ends a move claw::grabOnSight() armed. Mount it so
// that only a piece in the mouth is in the beam, not the claw itself or the
// floor. Not a wall sensor: MCL and the wall resets never read it.
extern distance claw_sensor;

// ============================================================================
// Toggle sensors
// ============================================================================

// Two optical sensors looking at the field's toggle mech, reading which color
// it shows. Only the toggle macro (macros.h, B) acts on them; either one seeing
// our alliance color counts. Their LEDs go on at full power in pre-auton and
// stay on, so every hue -- on the DEBUG tab or in the macro -- is read under
// the same light. The hues they are classified against are the toggle_*_hue
// values in config/tuning.cpp.
extern optical toggle_sensor1;
extern optical toggle_sensor2;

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
// are in config/tuning.cpp -- left and right measured, front and back not yet.
extern distance front_sensor;
extern distance left_sensor;
extern distance right_sensor;
extern distance back_sensor;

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
