/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/hood.h                                                         */
/*                                                                            */
/*  The intake hood piston. Owns hood_piston and nothing else.                */
/*                                                                            */
/*  Driver-controlled: B toggles it up/down, and it stays where it was last    */
/*  put.                                                                      */
/*                                                                            */
/*  This used to latch itself down automatically whenever the driver intaked   */
/*  with the lift low, releasing only when the lift rose past a threshold.     */
/*  That was replaced with explicit buttons -- a hood that moves on its own    */
/*  mid-match is hard to reason about from the driver's seat, and the latch    */
/*  depended on cascade::isIntaking(), which no longer exists now that the     */
/*  intake is its own subsystem.                                              */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __HOOD_H__
#define __HOOD_H__

namespace hood {

// THREAD. B toggles the hood up/down on each press-and-release.
void manualControl();

// True when the hood is currently down.
bool isDown();

}  // namespace hood

#endif // __HOOD_H__
