// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: no intake motor, no lift lidar, no color sorter, no pneumatics on the rebuilt robot.

// ---- from custom/include/config/devices.h ----
// The intake roller. Independent of the lift -- these used to be ratcheted
// together and always commanded as one, which is why older code drove all
// three motors from a single function. Owned by subsystems/intake.h.
extern motor intake_motor;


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