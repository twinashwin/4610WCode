/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  subsystems/claw.h                                                         */
/*                                                                            */
/*  The claw. Owns both of its pistons and nothing else:                      */
/*    claw_piston    opens and closes the claw        (R2)                    */
/*    claw_position  moves the claw down and up       (B)                     */
/*                                                                            */
/*  Two ways in. The driver gets a toggle per piston -- each button flips its  */
/*  piston and it stays where it was last put. Autons get open()/close() and   */
/*  up()/down(), which say where the claw should end up rather than which way  */
/*  to flip it. Both share the same state, so they cannot disagree.            */
/*                                                                            */
/*  claw_position used to be the intake hood, and it used to latch itself down */
/*  automatically whenever the driver intaked with the lift low, releasing     */
/*  only when the lift rose past a threshold. That was replaced with an        */
/*  explicit button -- a mechanism that moves on its own mid-match is hard to  */
/*  reason about from the driver's seat, and the latch depended on             */
/*  cascade::isIntaking(), which no longer exists now that the intake is its   */
/*  own subsystem.                                                            */
/*                                                                            */
/*  The two watch loops are separate threads on purpose. Each one blocks while */
/*  its button is held (they fire on release, so a held button cannot          */
/*  retrigger), and one loop would mean holding R2 froze B.                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __CLAW_H__
#define __CLAW_H__

namespace claw {

// ===== Driver threads =====

// THREAD. R2 toggles the claw open/closed on each press-and-release.
void grabControl();

// THREAD. B toggles the claw up/down on each press-and-release. Starts down.
void positionControl();

// ===== Direct control =====

// Open the claw (claw_piston true) / close it (claw_piston false). For autons,
// which want to say what the claw should do rather than track a toggle.
//
// These also update the state grabControl() toggles from, so calling one
// mid-match leaves the next R2 press moving the claw the way the driver
// expects instead of repeating the position it is already in.
void open();
void close();

// Raise the claw (claw_position true) / lower it (claw_position false). Same
// note about positionControl() as above.
void up();
void down();

// ===== State =====

// True when the claw is currently open.
bool isOpen();

// Where the claw is sitting. Exactly one of these is true.
bool isUp();
bool isDown();

}  // namespace claw

#endif // __CLAW_H__
