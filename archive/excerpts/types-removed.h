// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: Alliance (fed only the color sorter), the two cascade tuner routines, and the color-sort types

// ---- from custom/include/config/types.h lines 18-23 ----
// Which alliance we are playing on this match. Picked on the first selector
// screen; seeds which game-piece color the color sorter keeps.
enum class Alliance {
  Red,
  Blue
};

// ---- from custom/include/config/types.h lines 60-60 ----
  TuneCascade,    // PID tuning: cascade lift up/down/relative sequence

// ---- from custom/include/config/types.h lines 79-79 ----
  TunePidCascade, // automated cascade_kp/kf/ki/kd search -- ~4 min, lift moves

// ---- from custom/include/config/types.h lines 83-117 ----
// Color of a game piece as read by the intake optical sensors.
// `None` means nothing is close enough to the sensors to classify.
enum class PieceColor {
  None,
  Red,
  Yellow,
  Blue
};

// The four two-tone pins in play. Derived from the SET of color bands the
// optical sensor confirms during one crossing, so it does not depend on which
// end arrived first. `Unknown` means the crossing did not produce a readable
// pair -- the sorter passes those through untouched rather than guessing.
enum class PinType {
  Unknown,
  RedBlue,
  YellowBlue,
  YellowRed,
  YellowYellow
};

// One row of the flip policy: for this pin type, which end do we want to be
// LEADING once the pin is through the intake.
//
// PieceColor::None means "leave this pin type alone, never flip it".
// A color that is not one of this pin's two ends is a misconfiguration; the
// sorter logs it and passes the pin through rather than flipping pointlessly.
//
// The table itself is colorsort_policy[] in config/tuning.cpp.
struct PinPolicy {
  PinType type;
  PieceColor red_alliance;   // used when the sorter is keeping Red
  PieceColor blue_alliance;  // ...Blue
  PieceColor neutral;        // ...Yellow (the driver's Y-button mode)
};
