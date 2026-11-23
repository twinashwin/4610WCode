// NON-COMPILING EXCERPT -- not built (the makefile globs only src/ and custom/src/).
// Cut out on 2026-09-22 during the robot rebuild. See archive/README.md.
// Removed because: lidar/PID cascade tunables, color-sort tunables and policy table, intake tunables, cascade autotune bounds, default alliance, duplicate routine-table comment

// ---- from custom/src/config/tuning.cpp lines 890-1212 ----
// ============================================================================
// Cascade height moves
// ============================================================================

// How a moveTo gets to its height: bang-bang on the lidar, or the PID below.
//
// FALSE, the default, means a height move is as simple as it can be -- full
// cascade_move_volts toward the target until the height lands inside
// cascade_move_tolerance_in, then stop(hold). No gains, no integral, no
// derivative, nothing to tune but the two numbers under this one. It is worth
// having because the lidar reads the height directly: with an absolute
// measurement the only question a move has to answer is "am I there yet", and
// that does not need a controller.
//
// What it costs: the lift arrives at whatever speed it was asked for and stops
// dead, so it overshoots by however far the momentum carries it -- roughly one
// tick of travel, about 0.16" at 12 V. Pass a lower speed to a height that has
// to be precise rather than slowing every move down.
//
// TRUE restores the closed-loop move: cascade_kp/ki/kd, the integral and
// tolerance envelope below, and the cascade_kf feedforward. That code is all
// still here and still compiled -- this flag only picks which loop
// cascade.cpp's worker runs. Targets, units and the non-blocking protocol are
// identical either way. TuneCascade only measures anything with it set.
bool cascade_pid_moves = false;

// Default speed of a lift move, in volts: what a move runs at when its call
// does not say. Any call can override it -- cascade::moveFor(ms, volts),
// cascade::moveTo(h, ms, volts) -- and the subsystem clamps to 12.
//
// Full speed, because the lift spends most of an auton in a hurry. To make ONE
// move gentler, pass volts to that call; lowering this slows every move that
// does not name a speed.
double cascade_move_volts = 12;

// Arrival band of a bang-bang move, in inches. Inside it the move is done.
//
// Deliberately wider than the PID's cascade_tolerance_in: this band gets
// CROSSED, not settled into. At 12 V the lift covers roughly 0.16" per 10 ms
// tick, so a much tighter band can be stepped straight over between two
// samples. The move still ends when that happens -- the worker also stops the
// moment the error changes sign -- but it ends further past the target than the
// band alone suggests.
double cascade_move_tolerance_in = 0.5;

// ============================================================================
// Cascade lift PID gains
// ============================================================================
//
// Read only while cascade_pid_moves is set. See it above.

// Height PID for the cascade: error in inches (the lidar's, see below), output
// in volts.
//
// Tune with the TuneCascade routine on the selector:
//   1. Start with kd = 0, ki = 0. If the lift crawls or stops short, raise
//      cascade_kp ~50% per run; if it overshoots or oscillates, back off ~25%.
//      Goal: a fast approach with at most one small overshoot.
//   2. Add cascade_kd (start around 5x kp, step +5) until the overshoot damps
//      out. Jitter means the derivative is amplifying sensor noise -- lower kd,
//      or loosen the tolerances further down.
//   3. Only if up-moves consistently settle short: try cascade_kf = 1.0 V
//      first, otherwise ki = 0.02-0.05. The lift holds its height with
//      stop(hold) after arrival, so a small steady-state error is not fatal.
double cascade_kp = 3.0, cascade_ki = 0.05, cascade_kd = 18;

// Constant gravity feedforward in volts, added to every PID output. Positive
// pushes the lift up. Compensates for the lift's weight so the PID does not
// have to build the whole holding voltage out of error.
double cascade_kf = 1.0;

// ============================================================================
// The lidar
// ============================================================================
//
// ONE SENSOR, READ STRAIGHT. cascade_height_sensor is the height and the
// bottom, and nothing dead-reckons behind it.
//
// WHAT IT MEASURES: the SECOND moving stage of the telescoping cascade, which
// is what the beam is aimed at. That stage's travel is proportional to the
// claw's height, not equal to it, and every number in this section is in the
// sensor's units -- so is every auton target. Nothing converts, and nothing
// should start to.
//
// ----- The conversion, for reading numbers off the robot -----
//
//     claw height (real inches) ~= 1.5 * lidar + 1.3
//     lidar reading             ~= (claw height - 1.3) / 1.5
//
// MEASURED: the claw at 38" reads 24.5 on the sensor. The 1.5 is the stage
// ratio -- the third stage moves three units for every two of the second, which
// is what a continuously-rigged cascade does -- and the 1.3 is the sensor
// offset already documented below (it shows 0 with the lift about 1.3" up). One
// measurement, but it lands exactly on the number the mechanism's geometry
// predicts (1.5 * 24.5 + 1.3 = 38.05), which is what makes one enough.
//
// THIS IS FOR HUMANS, not for the code. It exists so a height measured with a
// tape can be turned into a target and vice versa. Do not add a converter: the
// whole point of writing everything in the sensor's units is that there is one
// scale in the system.
//
// (The encoder fusion that used to live here is gone: cascade_in_per_rev, the
// trust band's floor cascade_lidar_min_in, the jump gate cascade_lidar_jump_in
// with its re-sync timer and stability window, the cascade_sync_* rate limits,
// the cascade_scale_* live in/rev estimator, and cascade_encoder_only. All of
// them existed because the beam had no one stage it could hold onto: above ~13"
// a DIFFERENT stage crossed it and got ranged instead, at half the right speed.
// The mount was rebuilt to track the second stage through the whole travel. See
// the block at the top of subsystems/cascade.cpp.)
//
// (So are the limit switch's numbers: cascade_limit_installed,
// cascade_limit_release_msec, cascade_bottom_backstop_rev, the
// cascade_reseat_* creep and cascade_land_settle_msec. The switch was there
// because the string could pay out its slack at the floor and re-wrap the other
// way around the spool; the anti-backdrive string prevents that, so the bottom
// is a height again -- cascade_bottom_stop_in below.)

// The V5 distance sensor reports ~9999 mm when it sees no object, which would
// look like a 390" height. At or above this, the reading is treated as "nothing
// there" rather than as a measurement.
double cascade_lidar_invalid_mm = 9000;

// THE SENSOR'S RANGE, in inches: how far up the lift the beam can still see it.
//
// Where the lidar ended up mounted it loses the lift after about three inches of
// travel, and that is the whole reason the lift is driven on TIMES rather than
// heights (cascade::moveFor). Inside this band the reading is good and it
// answers the one question worth asking -- is the lift on the floor. Outside it
// there is no reading, cascade::sensorValid() goes false, and nothing pretends
// otherwise.
//
// This is not a gate protecting a height signal any more; it is a statement
// about the hardware. Set it a little BELOW where the reading actually stops
// being trustworthy, so a marginal reading at the edge of the beam's reach
// cannot be mistaken for the floor. Raise it if the mount improves.
double cascade_lidar_max_in = 3.0;

// Minimum objectRawSize() a reading must have to be believed, or 0 to disable.
//
// The sensor's own signal strength separates the lift from anything else the
// beam might catch: across a full capture the lift returned 47-62 and every
// false reading returned 3-23, with nothing in between. It keys on the
// reflection itself rather than on where the lift is supposed to be, which is
// what makes it worth keeping now that nothing else can second-guess a reading.
//
// Readings that report size -1 (unknown, seen only within a couple of inches of
// the sensor) are NOT rejected: no false target has ever reported one.
double cascade_lidar_min_size = 35;

// (cascade_sensor_lost_msec lived here: how long the sensor could stay blind
// before the height stopped being believed, after which a move gave up and down
// commands were refused. Removed, because being blind is now the NORMAL state --
// the lift spends all but the bottom three inches of its travel out of the
// sensor's range. A timer measuring that would fire on every single cycle, and
// refusing down commands on it would mean the lift could never be lowered.)

// ----- Travel limits -----

// Ceiling on a moveTo() target, in lidar inches. Vestigial: the sensor cannot
// see past cascade_lidar_max_in, so any target above that is already a timed
// move in disguise and this clamp changes nothing about what the lift does. It
// is left in so a wild number cannot be handed to the height loop.
//
// The real ceiling is the hard stop, and the thing that respects it is the
// DURATION in a moveFor() call. See the note on moveFor in subsystems/cascade.h.
double cascade_max_height_in = 50;

// Height the claw is lowered to by cascade::dropToPin(). Measure it once: raise
// the lift until the claw sits on the pin and read "Lift" off the debug screen.
// Pass an argument to dropToPin() to override it for one call.
double cascade_pin_height_in = 3.0;

// ----- The bottom -----
//
// THE BOTTOM IS A HEIGHT AGAIN, and the lidar is at its best reading it: with
// the lift on the ground the sensor reads 0.04" and tracks smoothly up from
// there, so this is very nearly a plain height above the floor.
//
// It used to be a limit switch, because the string on the winch could pay out
// its slack at the floor and re-wrap the other way around the spool, hauling
// the lift back up and taking the height reference with it -- a failure worth
// answering with a physical contact rather than a reading. The anti-backdrive
// string prevents the re-spooling, so what is left for this to do is stop the
// lift when it has arrived instead of grinding it into the floor.
//
// Every down command is refused at or below this: a move, dropToPin, and the
// driver's L1 alike. Raise it if the lift lands hard; lower it if a descent
// stops visibly short of the ground.
double cascade_bottom_stop_in = 0.75;

// How much slack to allow when deciding a move has bottomed out with nowhere
// lower to go, in inches. This is what ends a moveTo(0): the down command is
// already refused, and without this the move would sit at the stop until its
// timeout.
double cascade_bottom_arrive_in = 0.5;

// ----- The height PID's envelope -----
//
// Read only while cascade_pid_moves is set. The gains are cascade_kp/ki/kd
// above; these are what "arrived" means and how much authority the integral
// gets.
//
// The voltage needed to hold the lift grows with extension (~2.7 V low, ~6+ V
// near the top), so the integral must be allowed to wind up to ~8 V and to
// accumulate from ~5" out, which is the up-move stall zone.
double cascade_integral_max_volts = 8;
double cascade_integral_range_in = 5;

// Arrival tolerances in inches, and how long the height has to hold inside each
// one, in ms.
double cascade_tolerance_in = 0.25;
double cascade_big_tolerance_in = 0.75;
double cascade_small_settle_msec = 50;
double cascade_big_settle_msec = 250;

// How slowly the lift must be moving to count as arrived, in INCHES PER SECOND.
//
// Replaced cascade_derivative_tolerance, which compared the gain-scaled
// derivative: at 0.5 against cascade_kd = 18 it implied 2.8 in/s, which on a
// lift that free-falls at ~16 in/s was a real and fairly tight gate. This is
// that same 2.8, said in units that do not move when cascade_kd does.
double cascade_settle_rate_in_s = 2.8;

// ----- Driver control -----

// (cascade_manual_volts lived here: what the L1/L2 bumpers commanded, in volts.
// Removed rather than left at 12. THE DRIVER'S LIFT IS FULL POWER, ALWAYS --
// going up the motors fight gravity the whole way, and going down they are
// chasing the floor, so there is nothing to ramp toward and nothing a smaller
// number buys. Leaving it as a knob meant a value that should never be anything
// but 12 could be dialed down and quietly slow the driver's lift for a match.
// The 12 is in manualControl() now, where the reason for it is. The per-move
// speed added alongside it is for AUTON moves -- cascade::moveFor(ms, volts)
// -- and never touches the bumpers.)

// ----- The Y macro: park the lift at a height -----
//
// Y is the one driver control that is CLOSED LOOP ON THE LIDAR. PRESS it -- not
// hold -- and the lift drives to cascade_seek_height_in and stops there, done.
// It does not correct afterwards; the bumpers move the lift from then on. They
// stay what they have always been, open loop in whichever direction.
//
// This only works because the target sits inside the band the sensor can see
// (cascade_lidar_max_in, 3.0"). Raise the target past that and the macro has
// nothing to close a loop around and will never arrive -- if the height you
// want is up there, it is a cascade::moveFor() on a time, like every other
// height above the band.
double cascade_seek_height_in = 0.5;

// Arrival band, in inches. Inside this the macro stops and holds.
//
// Tight on purpose: the point of the macro is a repeatable height, and the
// bang-bang band a moveTo() uses (cascade_move_tolerance_in, 0.5") would accept
// anywhere from 2.0" to 3.0".
//
// IT IS NOT WHAT ENDS THE MOVE, so tightening it does not cause hunting the way
// it would on a plain bang-bang loop. A tick of travel can be wider than this
// whole band, so the macro also ends on stepping PAST the target and usually
// finishes that way. This only decides how close counts as close enough when
// the lift does happen to land inside it. What governs where it actually parks
// is cascade_seek_slow_volts.
double cascade_seek_band_in = 0.1;

// How close to the target the macro slows down, in inches. Inside this it
// drives at cascade_seek_slow_volts rather than the full 12 V.
double cascade_seek_slow_in = 0.0;

// The crawl, in volts: what the macro drives at inside cascade_seek_slow_in,
// and what it lets the lift down at while it is feeling for the band from
// above.
//
// THIS IS THE KNOB THAT DECIDES WHERE THE LIFT ACTUALLY PARKS. The macro stops
// on the tick it reaches or crosses 2.5", so however far the lift travels in
// that one tick is how far past the target it ends up: 0.16" at 12 V, a
// fraction of that here. Lower it if the lift parks consistently past the
// target; raise it if the last stretch drags, or if friction stalls the lift
// short of arriving.
double cascade_seek_slow_volts = 12;

// How long the macro will drive DOWN blind before giving up, in ms.
//
// Above cascade_lidar_max_in the sensor reports nothing, so a macro started
// with the lift up high has to come down to find a reading at all. That descent
// is safe while the sensor works -- the bottom stop in driveLift() catches it,
// and the bottom is exactly where the lidar is at its best -- but if the sensor
// is dead rather than merely out of range, nothing ends it. This does: the
// macro quits and hands the lift back.
//
// THIS IS THE ONLY THING THAT ENDS A BLIND DESCENT. Y is a press, so the driver
// letting go of the button is not a second line of defence the way it was when
// Y was a hold. Do not raise it past the time a full-travel descent takes.
//
// Long enough to fall the full travel, and no longer.
double cascade_seek_blind_msec = 2000;

// ----- Raw mode -----
//
// When true, the driver's L1/L2 bypass EVERY check the lift has: no controller,
// no bottom stop, no sensor-lost refusal -- just full volts straight to the
// motors for as long as the bumper is held, in whichever direction. Nothing
// else changes; autons still run their moves normally, and this only governs
// the driver's two bumpers.
//
// It is set here rather than bound to a button on purpose. A lift with no
// bottom stop should not be one fat-fingered press away during a match, and the
// case this exists for is known before the match starts, not discovered mid-run.
//
// WHAT IT IS FOR: a match day where the checks themselves are what is stopping
// the lift from working. An unplugged lidar, a sensor that reads a nonsense
// height, a beam that has drifted off its target -- each of those ends with a
// lift that refuses to go down, and none can be fixed between two matches. This
// gets the robot through the day.
//
// WHAT IT COSTS: the lift will happily drive into the floor and keep pulling.
// The anti-backdrive string means that no longer re-wraps the spool, but the
// motors are still stalling against the ground. In raw mode the driver is the
// bottom stop.
bool cascade_raw_mode = true;

// Extra wall-clock margin dropToPin() allows on top of the move's own time
// limit before it stops waiting, in ms. A safety net so a stuck move cannot
// hang an auton; the worker enforces the real limit itself.
double cascade_drop_grace_msec = 500;

// ---- from custom/src/config/tuning.cpp lines 1214-1377 ----
// ============================================================================
// Color sort
// ============================================================================

// Hue-band edges in degrees. Pins read roughly red 10, yellow 60, blue 220 on
// the V5 optical. Verify with the live hue on the debug screen and tune here.
// Worth re-checking now that a single sensor reads the piece rather than two
// averaged ones -- an off-center piece no longer has a second reading pulling
// it back toward the middle of its band.
//
// RED WRAPS THROUGH ZERO. Hue is an angle, so a red end reads either side of
// 0 -- logged at 8 one crossing and 353 the next -- and a band expressed only as
// "<= colorsort_red_max_hue" throws the high half into the Blue branch. That is
// not a cosmetic misread: a Yellow-Red pin whose red end reads 353 identifies as
// Yellow-Blue and gets flipped by the wrong row of the policy table, and a
// Red-Blue pin confirms {B} alone, which pinTypeFor() correctly refuses as
// impossible and passes through unsorted.
//
// So red is TWO ranges, and classifyHue() checks both: at or below
// colorsort_red_max_hue, or at or above colorsort_red_min_hue. Everything
// between colorsort_red_max_hue and colorsort_yellow_max_hue is yellow and the
// rest is blue, unchanged.
//
// Widen the wrap edge (LOWER colorsort_red_min_hue) if reds still come back as
// blue; it only has to stay clear of where blue actually reads, ~200-240, so
// there is a lot of room. Verify with the hue span on the monitor trace's
// `hue lo..hi` field -- a red end straddling the wrap shows up there as a span
// like 3..357.
double colorsort_red_max_hue = 40;
double colorsort_red_min_hue = 330;
double colorsort_yellow_max_hue = 130;

// Optical sensor integration window, in ms. This is the floor on how briefly a
// piece can cross the sensor and still give a hue worth classifying on: a piece
// in view for less than this returns a reading smeared with whatever else was
// in the window. Compare it against the dur= field in the console trace.
double colorsort_integration_msec = 25;

// ----- Reading the pin -----
//
// A pin is two-tone and arrives either end first, so BOTH ends have to be read
// before anything can be decided: the pair of colors identifies which of the
// four pin types this is, and which one arrived first says whether it needs
// turning around. readPin() samples for the whole crossing to get both.
//
// Each band has to be confirmed rather than believed on one sample. The first
// reading of a crossing is still averaging in the empty intake behind the pin,
// and a single sample taken at the join between the two ends lands close to a
// coin flip.

// How long to let the sensor fill with the pin before believing it. Must be
// at least colorsort_integration_msec or the read counts smeared entry samples.
double colorsort_lead_settle_msec = 30;

// Consecutive agreeing samples before a band counts as confirmed. 2 is the old
// leadingColor() rule. Raise it if the join between the two ends is registering
// as a phantom third band (the trace shows those as bands=RYB -> Unknown).
int colorsort_confirm_ticks = 2;

// Ceiling on one crossing read, in ms. The read normally ends on its own when
// the pin clears the sensor or reaches the flip point; this only bounds a pin
// that stalls in front of the lens.
double colorsort_read_max_msec = 400;

// Intake power (pct) while reading a crossing.
//
// Lower than colorsort_slow_power_pct because the read now stays on the pin for
// BOTH ends instead of exiting as soon as the leading end is confirmed. The pin
// covers more ground during the read, and it has to still have runway left to
// reach post_flip_sensor afterwards. If the trace shows pins arriving at the
// flip point before the read finishes (cut=1), lower this.
double colorsort_read_power_pct = 50;

// ----- Flip policy: which end we want leading -----
//
// Which END of each pin type we want LEADING once it is through the intake,
// per sort mode. PieceColor::None = never flip this pin type.
//
// The default keeps our alliance color forward when the pin has an end in that
// color, and otherwise puts the yellow (neutral, scoreable) end forward.
// Yellow-Yellow is symmetric, so it is None everywhere -- there is nothing a
// flip could change about it.
//
// A cell naming a color that is not one of that pin's two ends is a
// misconfiguration: the sorter logs POLICY IMPOSSIBLE and passes the pin
// through, since no flip could produce that end.
//
// Editable live from the brain: routine screen -> SORT chip. Brain edits are
// RAM only and are lost on reboot -- copy anything worth keeping back here.
//
// The row count is COLORSORT_PIN_TYPES in tuning.h. Keep the two in step: the
// rows are one per PinType and there are only ever four real pins.
//
//                          Red ally             Blue ally            Yellow mode
PinPolicy colorsort_policy[COLORSORT_PIN_TYPES] = {
  {PinType::RedBlue,      PieceColor::Red,     PieceColor::Blue,    PieceColor::None  },
  {PinType::YellowBlue,   PieceColor::Yellow,  PieceColor::Blue,    PieceColor::Yellow},
  {PinType::YellowRed,    PieceColor::Red,     PieceColor::Yellow,  PieceColor::Yellow},
  {PinType::YellowYellow, PieceColor::None,    PieceColor::None,    PieceColor::None  },
};

// ----- Flip sequence timing -----

// Creep speeds (pct) while feeding a wrong-color piece up to the swapper.
double colorsort_slow_power_pct = 70;
double colorsort_slower_power_pct = 50;

// post_flip_sensor reading (mm) below which the piece has reached the swapper.
double colorsort_flip_trigger_mm = 150;

// How long to hold the slow speed after detection before easing to the slower one.
double colorsort_wait_to_flip_msec = 300;
double colorsort_slow_to_slower_msec = 100;

// Brief reverse to seat the piece once it reaches the swapper, before the flip.
double colorsort_reverse_power_pct = -75;
double colorsort_reverse_msec = 125;

// Dwell after firing the pin-swap piston, before resuming full speed.
double colorsort_swap_settle_msec = 300;

// Post-flip jog: nudge forward, then kick reverse, before resuming full speed.
double colorsort_postflip_fwd_power_pct = 10;
double colorsort_postflip_fwd_msec = 50;
double colorsort_postflip_rev_power_pct = -100;
double colorsort_postflip_rev_msec = 250;

// How long a single sort attempt may take before we give up and resume full
// speed. Also how long post_flip_sensor must see nothing before the watchdog
// retracts the swap piston.
double colorsort_time_limit_msec = 2000;

// After a flip, how long a fresh detection is assumed to be the piece that was
// just flipped coming back over the sensor rather than a new piece.
//
// This is a deadline and not a flag on purpose. It used to be a bare bool set
// after every flip and cleared only by the next detection -- but a flipped
// piece does not reliably come back past the sensor at all, so the flag would
// sit armed indefinitely and wave through whatever arrived next, seconds later
// and completely unrelated. A deadline expires on its own.
double colorsort_ignore_window_msec = 600;

// Normal intake power (pct) when the sorter is not intervening.
double colorsort_default_power_pct = 100;

// Console trace. Left on by default while the sorter is being debugged: it
// costs one printf per piece plus a few per flip, which is nothing next to a
// 10 ms loop. TURN IT OFF FOR COMPETITION -- there is no reason to spend serial
// bandwidth in a match.
bool colorsort_log = true;

// Loop period for sortTask, timerTask and watchdogTask, in ms.
//
// ONE constant for all three deliberately. timerTask advances the sort clock by
// this much per tick and watchdogTask advances its idle counter the same way,
// so a loop that waited a different amount than it counted would make
// colorsort_time_limit_msec silently mean something other than milliseconds.
// They were three separate literals that all happened to be 10.
double colorsort_tick_msec = 10;

// monitorTask samples faster than the sensor integrates on purpose: its sample
// count is a measure of how long the piece was in view, not of how many
// independent readings were taken. Read-only, so it costs nothing but CPU.
double colorsort_monitor_tick_msec = 5;

// ---- from custom/src/config/tuning.cpp lines 1379-1394 ----
// ============================================================================
// Intake
// ============================================================================

// How hard Down runs the roller backwards. Full power on purpose -- this is the
// unjam/eject button, and a crawl does not clear a stuck pin.
double intake_reverse_power_pct = 100;

// Poll interval for the auto-load loop, in ms. At full power the piece moves far
// enough in 10 ms that a faster poll would only cost CPU.
double intake_load_tick_msec = 10;

// Consecutive ticks post_flip_sensor must see the piece before we believe it.
// One reading is enough to stop the roller early on a glitch, and stopping
// early leaves the piece short of where the next piece needs it to be.
int intake_load_confirm_ticks = 2;

// ---- from custom/src/config/tuning.cpp lines 1530-1542 ----
// The two heights the cascade trial cycles between, in lidar inches.
//
// The low one is deliberately WELL ABOVE cascade_bottom_stop_in: a move that
// reaches the bottom stop ends on atBottom() rather than on the controller, so
// it would score the floor instead of the gains and drive the lift into the
// ground once per trial.
//
// Both also have to sit under cascade_lidar_max_in, where readings are thrown
// out as implausible. pidtune refuses to run if either is wrong -- and refuses
// outright while cascade_pid_moves is false, since a bang-bang move does not
// read the gains this tunes.
double pidtune_cascade_low_in = 3.0;
double pidtune_cascade_high_in = 10.0;

// ---- from custom/src/config/tuning.cpp lines 1550-1552 ----
// Cascade gravity feedforward, in volts. Holding the lift takes ~2.7 V low and
// 6+ V near the top, so the useful range sits inside this.
double pidtune_kf_lo = 0.0,  pidtune_kf_hi = 8.0;

// ---- from custom/src/config/tuning.cpp lines 1562-1577 ----
//Options:
/*
const Entry table[] = {
    {Routine::Skills,       "Skills",       skills},
    {Routine::AWP,          "AWP",          awpAuto},
    {Routine::TwoWallCups,  "Two Wall Cups", twoWallCups},
    {Routine::OtherQuadrant, "Other Quadrant", otherQuadrant},
    {Routine::OneEach,      "One Each",     oneEach},
    {Routine::DoubleWall,   "Double Wall",  doubleWall},
    {Routine::TrackingTest, "Tracking",     trackingTest},
    {Routine::TuneDrive,    "Tune: Drive",  tuneDrive},
    {Routine::TuneTurn,     "Tune: Turn",   tuneTurn},
    {Routine::TuneCascade,  "Tune: Lift",   tuneCascade},
};
*/
//Routine default_routine = Routine::TuneCascade;

// ---- from custom/src/config/tuning.cpp lines 1579-1581 ----
// Which alliance the color sorter assumes if nobody taps a side. Blue alliance
// keeps blue pieces; see colorsort::setAlliance().
Alliance default_alliance = Alliance::Blue;
