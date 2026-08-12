/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/ltv.h                                                                */
/*                                                                            */
/*  The LTV (Linear Time-Varying) unicycle controller -- the other trajectory  */
/*  follower, interchangeable with Ramsete at the one call site in            */
/*  path::follow(). Same job: given where the robot IS and where the           */
/*  trajectory says it SHOULD be, produce a chassis (v, w) that converges on   */
/*  the reference.                                                            */
/*                                                                            */
/*  The difference is where the gains come from. Ramsete's b and zeta are      */
/*  hand-picked and mean nothing physical. LTV linearizes the same error       */
/*  dynamics about the reference speed and solves an LQR at each speed, so     */
/*  what you tune are TOLERANCES in real units -- "I care about 5 inches of    */
/*  cross-track error and I'll spend 2 rad/s correcting it" -- and the gains   */
/*  fall out of that. See docs/ltv-tuning.md.                                 */
/*                                                                            */
/*  All angles here are MATH frame -- see the conventions block in             */
/*  path/trajectory.h.                                                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __PATH_LTV_H__
#define __PATH_LTV_H__

#include "path/trajectory.h"

namespace path {

// The three gains in effect at one speed.
//
// The full LQR gain matrix is 2x3, but it comes out block-diagonal:
//
//     K = [ k1   0    0  ]
//         [ 0    k2   k3 ]
//
// because along-track error is only correctable with linear velocity and
// lateral/heading error is only correctable with angular velocity. There are no
// cross terms to store. See the derivation at the top of ltv.cpp.
struct LtvGains {
  double k1;  // (in/s) per in of along-track error
  double k2;  // (rad/s) per in of cross-track error -- SIGNED with travel
  double k3;  // (rad/s) per rad of heading error
};

// Solves the gain table. Idempotent: returns immediately if the tolerances and
// dt have not changed since the last build, which is what lets the auto-tuner
// install a candidate and just call this again.
//
// Call it once from runPreAutonomous() so the cost never lands inside a match.
// follow() also calls it lazily, so nothing breaks if you forget.
//
// Returns ltvReady().
bool ltvBuildTable();

// False means DO NOT FOLLOW WITH THIS -- same contract as Trajectory::ok. A
// table can fail to build from a nonsensical tolerance (zero or negative) or
// from a Riccati iteration that did not converge. ltvError() says which.
bool ltvReady();
const char* ltvError();

// Milliseconds the last real (non-cached) build took. Printed by the tuners so
// a table that has quietly become expensive to solve is visible.
double ltvBuildMsec();

// Gains at a signed reference speed, in/s. Interpolated between table rows;
// handles reverse and the near-zero degeneracy (see ltv.cpp).
LtvGains ltvGainsAt(double v);

// The control law. Unlike ramsete(), the gains are not parameters -- they come
// from the table, because what the operator tunes is the tolerances that built
// it, not the gains themselves.
Command ltv(double px, double py, double ptheta,   // measured pose, math frame
            double rx, double ry, double rtheta,   // reference pose, math frame
            double rv, double rw);                 // reference velocities

// Dumps the table to the console as CSV. Paste it into a spreadsheet next to
// the reference solver's output to check the solve, exactly as path::print()
// exists to check trajectory generation.
void ltvPrintTable();

}  // namespace path

#endif  // __PATH_LTV_H__
