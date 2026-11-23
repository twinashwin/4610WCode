// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: no intake, no color sorter, no wing, no claw pistons, no lift lidar.

// ---- from custom/src/driver.cpp lines 28-33 (includes + the pneumatic close) ----
#include "subsystems/claw.h"
#include "subsystems/colorsort.h"
#include "subsystems/intake.h"

void runDriver() {
  claw::close();

// ---- from custom/src/driver.cpp lines 57-59 (lidar log) ----
  // Stream the lift's sensors to the console while debugging. No-op when
  // `debug` is false, so this is safe to leave in for a competition.
 // telemetry::startCascadeLog();

// ---- from custom/src/driver.cpp lines 61-77 (threads + color sort start) ----
  // ===== One thread per behavior =====
  thread cascade_control = thread(cascade::manualControl);  // L1 / L2
  thread intake_control = thread(intake::manualControl);    // R1 / Y / Down
  thread claw_grab = thread(claw::grabControl);             // R2
  thread claw_move = thread(claw::positionControl);         // B

  thread wing_toggle = thread(macros::wingToggle);  // Left
  thread print_point = thread(macros::printPoint);  // X

  // Color sorting. Not a button behavior of its own -- it watches the optical
  // sensor and drives the intake power that intake::manualControl() applies
  // while an intake button is held, so it has to be running for R1 and Y to do
  // anything more than spin the roller.
  //
  // Turn colorsort_log off in config/tuning.cpp before a competition; it is on
  // by default while the sorter is being tuned.
  colorsort::start();

// ---- from custom/src/pre-auton.cpp lines 21-24 (includes) ----
#include "subsystems/colorsort.h"
#include "subsystems/chassis.h"
#include "subsystems/cascade.h"
#include "subsystems/claw.h"

// ---- from custom/src/pre-auton.cpp lines 47-60 (color sort init, claw down, lidar note) ----
  // Optical LEDs on, pin-swap piston retracted, intake power reset.
  colorsort::init();
  claw::down();

  // (cascade::zeroHeight() was called here, and the lift HAD to be resting on
  // the floor at power-on for it to mean anything: the height came from the
  // motor encoders, which are relative, and nothing re-zeroed them afterwards.
  // The lidar is absolute, so there is no zero to establish and no wrong way to
  // power the robot on.)
  //
  // The worker is started instead, so the lift's height is sampled and live on
  // the debug screen while the selector is up. It commands nothing until a move
  // is, and calling it again from autonomous or driver control is a no-op.
  cascade::start();

// ---- from custom/src/pre-auton.cpp lines 98-104 (alliance, intake, stopping modes) ----
  // Seed the color sorter. Returns the configured default until somebody taps
  // an alliance on the selector, which calls this again with their choice.
  colorsort::setAlliance(selector::alliance());
  intake_motor.setStopping(hold);
  left_cascade.setStopping(hold);
  mid_cascade.setStopping(hold);
  right_cascade.setStopping(hold);
