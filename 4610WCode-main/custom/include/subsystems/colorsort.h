/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/colorsort.h                                                    */
/*                                                                            */
/*  Turns around game pieces that arrive the wrong way round. Owns the intake  */
/*  optical sensor, the post_flip_sensor, and the pin_swap piston.            */
/*                                                                            */
/*  Pieces are two-tone and arrive in either orientation. Only the end that    */
/*  reaches the sensor first is read: if it is not the color we are keeping,   */
/*  the piece is flipped. The far end is never consulted.                      */
/*                                                                            */
/*  It does NOT own the intake motors. Instead it publishes an intake power    */
/*  through intakePower(), which cascade::manualControl() applies while the    */
/*  driver holds R1 -- that is how the sorter slows, stops, and reverses the   */
/*  intake mid-flip without fighting the driver for the motors.                */
/*                                                                            */
/*  Sequence for a wrong-facing piece: slow the intake to a crawl, wait for the*/
/*  piece to reach post_flip_sensor, back it off briefly to seat it, fire      */
/*  pin_swap to flip it around, jog forward then hard reverse to clear it,     */
/*  and resume full speed.                                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __COLORSORT_H__
#define __COLORSORT_H__

#include "config/types.h"

namespace colorsort {

// ===== Which color to keep =====

// Set the color to keep from the alliance picked on the selector. Blue
// alliance keeps blue pieces, red alliance keeps red ones.
void setAlliance(Alliance alliance);

// Set the color to keep directly. Called by the driver's L1 override.
void setExpected(PieceColor color);

// Go back to keeping our alliance's color. This is what the driver's R1
// override does -- it used to assert a hardcoded blue, which would have
// silently undone a red-alliance selection.
void useAllianceColor();

// The color currently being kept. A piece whose LEADING end is this color
// passes through; any other leading end gets flipped.
PieceColor expected();

// ===== Reading the sensors =====

// Hue at the optical sensor, in degrees.
double hue();

// True if the optical sensor sees a nearby object.
bool isNear();

// Classify a raw hue reading into a color band.
PieceColor classifyHue(double hueDeg);

// The color of the piece at the sensor, or PieceColor::None if nothing is
// close enough to classify.
PieceColor detectedColor();

// True when post_flip_sensor sees a piece, i.e. one has travelled far enough
// into the intake to be flipped. This is the one place the trigger distance is
// defined -- the sorter and intake::loadUntilPiece() both read it through here
// so they cannot disagree about where "in the intake" is.
bool pieceAtFlip();

// Human-readable name for a color, for screens and logging.
const char* name(PieceColor color);

// ===== Running the sorter =====

// One-time hardware setup: switch the optical LED on, set its integration
// time, retract the pin-swap piston, and reset the intake power. Called from
// runPreAutonomous() before the sorter runs.
void init();

// Spawn the sorter's threads (the sort loop, its timer, and the pin-swap
// watchdog). Safe to call more than once.
void start();

// Intake power in percent that cascade::manualControl() should apply while R1
// is held. Normally 100; the sorter drives it down, to zero, or negative while
// working a wrong-color piece through the flip.
double intakePower();

}  // namespace colorsort

#endif // __COLORSORT_H__
