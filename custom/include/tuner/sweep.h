/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/sweep.h                                                             */
/*                                                                            */
/*  The quick, manual follower sweeps: a coarse two-stage grid over Ramsete's  */
/*  b and zeta, or over the two LTV tolerances that matter most, scored by RMS */
/*  cross-track error on a fixed S-curve.                                     */
/*                                                                            */
/*  THESE ARE THE NINETY-SECOND OPTION. tuner::autotune() in tuner/autotune.h  */
/*  searches more of the space, runs unattended, and -- the part that actually */
/*  matters -- measures the robot's own run-to-run spread first and refuses to */
/*  report an improvement smaller than it. Prefer it when there is time.      */
/*                                                                            */
/*  MANAGE YOUR EXPECTATIONS EITHER WAY. Both controllers are far less         */
/*  sensitive to their gains than to the quality of the feedforward            */
/*  underneath. On a robot with a good kS/kV/kA the difference across a whole  */
/*  sweep is often smaller than run-to-run odometry variation. If every trial  */
/*  here scores within about ten percent of the others, this is measuring      */
/*  noise, not gains -- keep the defaults and spend the time on               */
/*  characterization instead. Run tuner::characterize() FIRST.                */
/*                                                                            */
/*  Each needs a full field, a human to re-place the robot once mid-run, and   */
/*  about ninety seconds.                                                     */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_SWEEP_H__
#define __TUNER_SWEEP_H__

namespace tuner {

// One trial's score. p1/p2 are whichever pair the sweep is searching --
// b/zeta for sweepRamsete(), q_y/q_theta for sweepLTV().
struct SweepResult {
  double p1, p2;
  double rms_cross_track;   // in -- the score
  double max_cross_track;   // in
  double final_pos_err;     // in, from the end of the path
  double elapsed_s;
  bool valid;
};

// BLOCKING. Each runs its sweep and prints a table plus a paste-ready line.
// Both force their own controller for the duration and restore path_follower,
// the gains, and motion_log on the way out.
void sweepRamsete();
void sweepLTV();

}  // namespace tuner

#endif  // __TUNER_SWEEP_H__
