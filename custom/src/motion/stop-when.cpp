/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/stop-when.cpp                                                      */
/*                                                                            */
/*  stopNextMoveWhen(): a one-shot early exit for the next driving move, for   */
/*  anything that knows better than odometry when that move should end.        */
/*  claw::grabOnSight() is the one that exists -- a piece in the claw ends the */
/*  move wherever the robot is.                                                */
/*                                                                            */
/*  The condition waits in `pending` until a driving move starts and takes it  */
/*  with stopWhenBegin(); from then on only that move calls it. The next       */
/*  driving move's stopWhenBegin() replaces it, so it can never reach past the */
/*  move it was meant for.                                                     */
/*                                                                            */
/*  afterNextMove() is its twin for the END of that move: a one-shot callback  */
/*  the same move takes at stopWhenBegin() and runs at stopWhenEnd(), however  */
/*  the move ended. claw::score() is built on it -- the claw closes when the   */
/*  move off the goal is done.                                                 */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "motion/internal.h"

// volatile: nothing stops a caller on another thread from setting this.
static bool (*volatile pending)() = nullptr;
static bool (*active)() = nullptr;

static void (*volatile after_pending)() = nullptr;
static void (*after_active)() = nullptr;

void stopNextMoveWhen(bool (*cond)()) { pending = cond; }
void afterNextMove(void (*fn)()) { after_pending = fn; }

namespace motion {

void stopWhenBegin() {
  active = pending;
  pending = nullptr;
  after_active = after_pending;
  after_pending = nullptr;
}

void stopWhenEnd() {
  void (*fn)() = after_active;
  after_active = nullptr;  // runs once
  if (fn) fn();
}

bool stopWhenCheck() {
  if (!active || !active()) return false;
  active = nullptr;  // fires once
  return true;
}

}  // namespace motion
