/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/colorsort.h                                                    */
/*                                                                            */
/*  Turns around game pieces that arrive the wrong way round. Owns the intake  */
/*  optical sensor, the post_flip_sensor, and the pin_swap piston.            */
/*                                                                            */
/*  Pins are two-tone and come in four types -- red/blue, yellow/blue,         */
/*  yellow/red, yellow/yellow -- and each arrives either end first. BOTH ends  */
/*  are read as the pin crosses the sensor: the pair of colors says which type */
/*  of pin it is, and which one arrived first says how it is oriented.         */
/*                                                                            */
/*  What to do about it is a lookup, not a rule. colorsort_policy[] in         */
/*  config/tuning.cpp is a grid of pin type x sort mode holding the end we     */
/*  want LEADING, with PieceColor::None meaning "leave this pin type alone".   */
/*  The pin is flipped only when the end we want is the one at the back. That  */
/*  is what stops the sorter burning a full flip sequence on a pin that has no */
/*  end of the color we are keeping -- a yellow/red pin on blue alliance comes */
/*  out non-blue whichever way round it goes.                                  */
/*                                                                            */
/*  It does NOT own the intake motors. Instead it publishes an intake power    */
/*  through intakePower(), which intake::manualControl() applies while the     */
/*  driver holds R1 -- that is how the sorter slows, stops, and reverses the   */
/*  intake mid-flip without fighting the driver for the motors.                */
/*                                                                            */
/*  Sequence for a wrong-facing pin: slow the intake to a crawl, wait for the  */
/*  pin to reach post_flip_sensor, back it off briefly to seat it, fire        */
/*  pin_swap to flip it around, jog forward then hard reverse to clear it,     */
/*  and resume full speed.                                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __COLORSORT_H__
#define __COLORSORT_H__

#include "config/types.h"

namespace colorsort {

// ===== Which color to keep =====
//
// The "kept" color is not compared against the pin directly any more -- it
// selects which COLUMN of colorsort_policy[] the sorter reads. Red picks the
// red-alliance column, Blue the blue-alliance one, anything else the neutral
// one. The setters below are unchanged from when it was a direct comparison.

// Set the color to keep from the alliance picked on the selector. Blue
// alliance keeps blue pieces, red alliance keeps red ones.
void setAlliance(Alliance alliance);

// Set the color to keep directly. Called by the driver's Y override.
void setExpected(PieceColor color);

// Go back to keeping our alliance's color. This is what the driver's R1
// override does -- it used to assert a hardcoded blue, which would have
// silently undone a red-alliance selection.
void useAllianceColor();

// The color currently being kept, i.e. which column of colorsort_policy[] the
// sorter is reading.
PieceColor expected();

// ===== The flip policy =====

// The end we want LEADING for this pin type under this sort mode, read live
// from colorsort_policy[] in config/tuning.cpp. PieceColor::None means leave
// pins of this type alone.
//
// Read on every pin rather than cached, so edits from the brain's sort-policy
// screen (and from tuning.cpp) take effect on the very next pin.
PieceColor desiredLead(PieceColor mode, PinType type);

// True if `color` is one of the two ends a pin of this type actually has.
// A policy cell naming a color that is not an end of its own pin type cannot
// be satisfied by any flip; the sorter passes those pins through and says so.
bool pinHasEnd(PinType type, PieceColor color);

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

// Human-readable names, for screens and logging.
const char* name(PieceColor color);
const char* name(PinType type);

// ===== What the sorter last saw =====
//
// For the debug screen. Both hold their value until the next readable pin, so
// they show the last pin that crossed rather than blanking between pins.

// Type of the last pin the sorter identified.
PinType lastPin();

// Which end of that pin arrived first.
PieceColor lastLead();

// ===== Running the sorter =====

// One-time hardware setup: switch the optical LED on, set its integration
// time, retract the pin-swap piston, and reset the intake power. Called from
// runPreAutonomous() before the sorter runs.
void init();

// Spawn the sorter's threads (the sort loop, its timer, and the pin-swap
// watchdog). Safe to call more than once.
void start();

// Intake power in percent that intake::manualControl() should apply while R1
// is held. Normally 100; the sorter drives it down, to zero, or negative while
// working a wrong-facing pin through the flip.
double intakePower();

}  // namespace colorsort

#endif // __COLORSORT_H__
