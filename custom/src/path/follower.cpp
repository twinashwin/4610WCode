/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/follower.cpp                                                         */
/*                                                                            */
/*  The three-level follower selection described in path/follower.h. The whole */
/*  thing is one variable and one if-chain -- the value is in WHERE the answer */
/*  is read from, not in what it computes.                                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "path/follower.h"
#include <cstdio>

namespace path {

// Level 2. Follower::Default -- "this routine has no opinion" -- is the state
// everything is in unless autons::run() or a FollowerScope says otherwise, so
// a project that never touches the routine table behaves exactly as it did
// before this file existed.
static Follower routine_follower = Follower::Default;

void setRoutineFollower(Follower f) { routine_follower = f; }
Follower routineFollower() { return routine_follower; }

const char* followerName(Follower f) {
  switch (f) {
    case Follower::Ramsete: return "Ramsete";
    case Follower::LTV:     return "LTV";
    default:                return "default";
  }
}

Follower resolveFollower(Follower call_override) {
  if (call_override != Follower::Default) return call_override;
  if (routine_follower != Follower::Default) return routine_follower;

  // Level 3 is the bottom of the chain, so Default is meaningless here -- there
  // is nothing left to defer to. Fall back to the project's documented default
  // rather than inventing a fourth behaviour, and complain ONCE: it is a config
  // mistake worth seeing, and not one worth a line per path for a whole match.
  if (path_follower == Follower::Default) {
    static bool warned = false;
    if (!warned) {
      warned = true;
      printf("# path_follower is Follower::Default, which is not a controller.\n");
      printf("# Driving with LTV. Set it to Follower::LTV or Follower::Ramsete\n");
      printf("# in config/tuning.cpp -- Default belongs in the routine table.\n");
    }
    return Follower::LTV;
  }

  return path_follower;
}

}  // namespace path
