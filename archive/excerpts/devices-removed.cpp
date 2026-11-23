// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: no intake motor, no lift lidar, no color sorter, no pneumatics on the rebuilt robot.

// ---- from custom/src/config/devices.cpp ----
// Intake
// ============================================================================

// Runs independently of the lift. Reversed so positive voltage intakes.
motor intake_motor = motor(PORT1, ratio6_1, true);


// ============================================================================
// Cascade height sensor
// ============================================================================

// Read this through cascade::height() rather than directly -- see the warning
// in config/devices.h about its two blind zones and the trusted band.
distance cascade_height_sensor = distance(PORT21);

// ============================================================================
// Color sort
// ============================================================================

optical pin_color = optical(PORT3);

distance post_flip_sensor = distance(PORT21);

// ============================================================================
// Pneumatics (3-wire ports)
// ============================================================================

// (cascade_bottom, the lift's bottom-of-travel limit switch, was on port E. It
// came off with the anti-backdrive string that made it unnecessary -- see the
// note in config/devices.h. E is free.)

digital_out claw_piston = digital_out(Brain.ThreeWirePort.H);
digital_out claw_position = digital_out(Brain.ThreeWirePort.G);
digital_out pin_swap = digital_out(Brain.ThreeWirePort.D);
digital_out wing = digital_out(Brain.ThreeWirePort.A);

// ============================================================================