/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  selector.h                                                                */
/*                                                                            */
/*  The brain touchscreen UI: a tab bar with four pages.                       */
/*                                                                            */
/*  AUTON    pick the alliance (big RED/BLUE chooser on first boot, the pill   */
/*           in the tab bar after that), pick the routine from the grid, and   */
/*           see its path drawn on a field minimap.                            */
/*  DEVICES  every motor and sensor with its port, live temperature/reading,   */
/*           and whether it is actually plugged in.                           */
/*  SYSTEM   brain + controller battery, link, uptime, VEXos, SD card, and     */
/*           field-control state. The SD line reports whether a capture is    */
/*           being written and why any brain-screen artwork failed to load.   */
/*  DEBUG    the live telemetry screen (pose + MCL, the cascade, the claw and */
/*           the toggle macro). This used to require debug = true and a       */
/*           re-download; now it is a tab, available any time, mid-match too. */
/*                                                                            */
/*  NOTHING HERE BLOCKS. start() spawns a thread and returns, so pre-auton     */
/*  finishes and autonomous is never left waiting on a tap that may not come.  */
/*  Until somebody taps, routine() and alliance() return default_routine and   */
/*  default_alliance from config/tuning.cpp -- so forgetting to select runs a  */
/*  real auton instead of nothing at all.                                     */
/*                                                                            */
/*  The `debug` flag in config/tuning.cpp no longer decides what the screen    */
/*  shows -- it still gates the console logs and the debug-only routines.      */
/*                                                                            */
/*  ARTWORK. With `sd_images` on and a card in, FIELD.BMP replaces the drawn   */
/*  minimap grid and LOGO24.BMP sits in the tab bar. Both are optional and    */
/*  both are size-checked; anything missing or wrong falls back to what this  */
/*  drew before there was a card. See docs/sd-card.md.                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __SELECTOR_H__
#define __SELECTOR_H__

#include "config/types.h"

namespace selector {

// Spawn the UI thread. Returns immediately.
void start();

// The routine to run. Falls back to default_routine until a routine is tapped.
Routine routine();

// The alliance we are playing. Falls back to default_alliance until a side is
// tapped. The toggle macro (macros.h, B) turns the toggle mech to this color.
Alliance alliance();

// True once the operator has actually tapped a routine. Shown on the screen so
// it is obvious at a glance whether a selection was made, and logged when the
// auton starts.
bool wasSelected();

}  // namespace selector

#endif // __SELECTOR_H__
