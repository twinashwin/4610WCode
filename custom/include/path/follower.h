/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/follower.h                                                           */
/*                                                                            */
/*  WHICH pose controller path::follow() tracks with -- as opposed to what     */
/*  either of them does, which is path/ramsete.cpp and path/ltv.cpp.          */
/*                                                                            */
/*  The choice can be made in three places, and the most specific one that     */
/*  names a controller wins:                                                  */
/*                                                                            */
/*    1. THE PATH     path::follow(tr, ms, exit, volts, radius, F::Ramsete)   */
/*                    -- this one trajectory and nothing else.                */
/*    2. THE ROUTINE  the follower column of the table in autons.cpp          */
/*                    -- every path this routine drives.                      */
/*    3. THE PROJECT  `path_follower` in config/tuning.cpp                    */
/*                    -- everything that did not ask for something else.      */
/*                                                                            */
/*  Levels 1 and 2 say Follower::Default when they have no opinion, which is   */
/*  what makes "most specific wins" work -- see the note on that value in      */
/*  config/types.h. Level 3 must name a real controller.                      */
/*                                                                            */
/*  WHY THIS EXISTS. The two controllers are not ranked. They fail in          */
/*  different places -- LTV steers on a linearization and pushes hard when the */
/*  robot is a long way off its path, Ramsete backs off in exactly that case   */
/*  -- so a routine whose paths start from a contested or uncertain pose can   */
/*  reasonably want the opposite controller from the one the rest of the       */
/*  project uses. Before this, saying so meant editing a global every routine  */
/*  shares, which is not a per-routine choice and not one that survives being  */
/*  forgotten about between competitions. See docs/path-followers.md.         */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __PATH_FOLLOWER_H__
#define __PATH_FOLLOWER_H__

#include "config/types.h"

namespace path {

// The chain above, collapsed to one answer. `call_override` is what the
// follow() caller asked for, Follower::Default meaning it did not ask.
//
// NEVER returns Follower::Default: this is the value follow() switches on, so
// it always names a controller that exists.
Follower resolveFollower(Follower call_override);

// Level 2. autons::run() installs this from the routine table before a routine
// runs and takes it back out afterwards, so a routine never has to remember to
// clean up -- and one that ends early cannot leave its choice sitting there for
// whatever runs next.
//
// Follower::Default clears it.
void setRoutineFollower(Follower f);
Follower routineFollower();

// Scoped version, for anything that has to force a controller for a stretch of
// code and must not leak that past its own return. That is every tuner in
// custom/src/tuner/ -- each has several exit paths, including an abort button,
// and a sweep that scored Ramsete while a stale routine override quietly ran
// LTV would produce a table of identical numbers and no hint as to why.
struct FollowerScope {
  explicit FollowerScope(Follower f) : prev_(routineFollower()) {
    setRoutineFollower(f);
  }
  ~FollowerScope() { setRoutineFollower(prev_); }

  FollowerScope(const FollowerScope&) = delete;
  FollowerScope& operator=(const FollowerScope&) = delete;

 private:
  Follower prev_;
};

// "Ramsete", "LTV" or "default", for logs and the console.
const char* followerName(Follower f);

}  // namespace path

#endif  // __PATH_FOLLOWER_H__
