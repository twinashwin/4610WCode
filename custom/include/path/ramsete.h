/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/ramsete.h                                                            */
/*                                                                            */
/*  The trajectory follower. Ramsete is a nonlinear tracking controller: given */
/*  where the robot IS and where the trajectory says it SHOULD be right now,   */
/*  it produces a chassis (v, w) that converges on the reference. Underneath   */
/*  it, a characterized feedforward turns that (v, w) into volts.              */
/*                                                                            */
/*  All angles here are MATH frame -- see the conventions block in             */
/*  path/trajectory.h.                                                        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __PATH_RAMSETE_H__
#define __PATH_RAMSETE_H__

#include "config/types.h"
#include "path/trajectory.h"

namespace path {

// `Command`, the (v, w) both followers return, lives in path/trajectory.h --
// it is shared with path/ltv.h rather than owned by either controller.

// The control law on its own, with the gains passed in rather than read from
// the globals, so tuner::sweepRamsete() can score candidate gains without
// writing them anywhere.
//
//   b    is 1/LENGTH^2 and this project is in INCHES -- see the warning by
//        ramsete_b in config/tuning.cpp before touching it.
//   zeta is dimensionless, 0 < zeta < 1, canonical 0.7.
Command ramsete(double px, double py, double ptheta,   // measured pose, math frame
                double rx, double ry, double rtheta,   // reference pose, math frame
                double rv, double rw,                  // reference velocities
                double b, double zeta);

// Follows an already-built trajectory. BLOCKING, ~100 Hz.
//
// `use` names the pose controller for THIS path only. The default is to name
// nothing: Follower::Default means "whatever this routine asked for, and
// failing that whatever `path_follower` in config/tuning.cpp says". Pass a real
// controller when one path in a routine wants the other one -- path/follower.h
// has the full rule, docs/path-followers.md has the reasons to.
//
// Everything else about the loop is shared between the two, which is what makes
// A/B-ing them a fair comparison rather than a vibe.
//
// exit_radius is strongly recommended here rather than optional: a trajectory
// necessarily ends at low speed, and BOTH controllers lose their authority as
// the reference speed goes to zero, so the last few inches are the part they
// track worst. Pair follow(tr, ..., 3) with a short moveToPoint()/boomerang()
// for the final settle.
void follow(const Trajectory& tr, double time_limit_msec, bool exit = true,
            double max_output = 12, double exit_radius = 0,
            Follower use = Follower::Default);

// How the last follow() went. Filled in on every call, including aborted ones.
// The cross-track figures are GEOMETRIC distance from the path, not error
// against the time-indexed reference: a robot exactly on the line but a third
// of a second behind schedule has huge reference error and zero path error, and
// the fix for being late is kV/kA, not b/zeta.
struct FollowStats {
  double rms_cross;      // in
  double max_cross;      // in
  double final_pos_err;  // in, from the last sample of the trajectory
  double elapsed_s;
  int ticks;
  const char* reason;    // which exit fired
  Follower follower;     // which controller ACTUALLY drove it -- resolved from
                         // the three levels, and already accounting for the
                         // fallback to Ramsete when the LTV table will not build
};
const FollowStats& lastFollow();

// Convenience: build from waypoints with defaultLimits() and follow the result.
void followWaypoints(const Waypoint* wp, int count, int dir, double time_limit_msec,
                     bool exit = true, double max_output = 12, double exit_radius = 0,
                     Follower use = Follower::Default);

}  // namespace path

#endif  // __PATH_RAMSETE_H__
