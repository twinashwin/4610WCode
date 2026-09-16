/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  selector.h                                                                */
/*                                                                            */
/*  The pre-match brain touchscreen: pick the alliance, then pick the auton.   */
/*                                                                            */
/*  SCREEN 1  red fills the left half, blue the right. Tap a side.            */
/*  SCREEN 2  one row per routine. Tap one; the selected row highlights. Tap   */
/*            a different row to change your mind. Stays up until the match    */
/*            starts.                                                         */
/*                                                                            */
/*  NOTHING HERE BLOCKS. start() spawns a thread and returns, so pre-auton     */
/*  finishes and autonomous is never left waiting on a tap that may not come.  */
/*  Until somebody taps, routine() and alliance() return default_routine and   */
/*  default_alliance from config/tuning.cpp -- so forgetting to select runs a  */
/*  real auton instead of nothing at all.                                      */
/*                                                                            */
/*  When `debug` is true in config/tuning.cpp the selector is skipped and the  */
/*  brain shows telemetry instead; the defaults stand.                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __SELECTOR_H__
#define __SELECTOR_H__

#include "config/types.h"

namespace selector {

// Spawn the selector screen thread. Returns immediately. No-op if `debug` is
// true.
void start();

// The routine to run. Falls back to default_routine until a routine is tapped.
Routine routine();

// The alliance we are playing. Falls back to default_alliance until a side is
// tapped.
Alliance alliance();

// True once the operator has actually tapped a routine. Shown on the screen so
// it is obvious at a glance whether a selection was made, and logged when the
// auton starts.
bool wasSelected();

}  // namespace selector

#endif // __SELECTOR_H__
