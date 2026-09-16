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
// every motion function in custom/src/motion/ command these two.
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

// Upward-facing lidar, aimed at the SECOND moving stage of the telescoping
// cascade (the mechanism is a stationary section plus three moving stages). THE
// height on this robot: there is no encoder reference and no bottom limit switch
// behind it, so every lift height, and the bottom itself, is this reading.
//
// WHAT IT ACTUALLY MEASURES is that one stage's travel, not the claw's height.
// The two are proportional -- each stage of a continuously-rigged cascade moves
// a fixed multiple of the one below -- and everything in the code is written in
// the sensor's units, so nothing converts. That is also why "lidar inches" do
// not agree with a tape held against the claw, and why they are their own scale.
//
// Reads ~0 in at the bottom and grows as the lift rises, so the raw reading IS
// the height -- no inversion needed.
//
// RANGE: it loses the lift after about three inches of travel, because of where
// it ended up mounted. That is why it is a BOTTOM DETECTOR and not a height
// signal -- above cascade_lidar_max_in it reports nothing, cascade::sensorValid()
// goes false, and the lift is driven on times instead (cascade::moveFor). The
// one question it answers, "is the lift on the floor", is the one worth
// answering, and it is answered where the sensor is at its best.
//
// If the mount improves, raise cascade_lidar_max_in and more of the travel comes
// back under measurement -- nothing else has to change.
//
// Above that range it simply reports nothing, cascade::sensorValid() goes false,
// and the lift is driven on times instead. Nothing treats that silence as a
// fault, because it is not one.
//
// Never read this sensor directly for control decisions -- call
// cascade::height().
extern distance cascade_height_sensor;

// ============================================================================
// Color sort
// ============================================================================

// The optical sensor that reads the color of an incoming game piece. Its LED
// is switched on in pre-auton.
//
// There used to be two of these, mounted either side of the intake and hue-
// averaged so a piece sitting off-center on one of them still classified. The
// second sensor was removed in hardware, so this reads alone now.
extern optical pin_color;

// Sits past the color sensors. When it sees an object, a piece being sorted
// has travelled far enough into the intake to be flipped.
extern distance post_flip_sensor;

// ============================================================================
// Bottom limit switch (removed)
// ============================================================================
//
// cascade_bottom used to live here, on 3-wire port E: a switch the lift landed
// on, which WAS the bottom -- every down command refused the moment it read
// pressed. It was there because the string on the winch could pay out its slack
// at the floor and re-wrap the other way around the spool, hauling the lift
// back up, and that is not a failure worth trusting a reading to catch.
//
// The anti-backdrive string prevents the re-spooling, so the bottom is a height
// again and the lidar reads it (cascade_bottom_stop_in). Port E is free.

// ============================================================================
// Pneumatics (3-wire ports)
// ============================================================================

extern digital_out claw_piston;    // F -- true = claw open, false = closed
extern digital_out claw_position;  // G -- true = claw up, false = claw down
extern digital_out pin_swap;       // D -- flips a wrong-color pin around
extern digital_out wing;           // A -- driver-toggled wing

// Both claw pistons carry a suffix on purpose: the bare name `claw` is the
// subsystem namespace in subsystems/claw.h, and a global of the same name at
// the same scope will not compile.
//
// claw_position was called hood_piston until the mechanism it drives became
// part of the claw rather than a separate intake hood.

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
