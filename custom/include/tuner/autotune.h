/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/autotune.h                                                          */
/*                                                                            */
/*  The fully automated LTV follower tune. Put the robot on the start line,    */
/*  start it, and walk away for four minutes -- it drives the scoring path,    */
/*  drives itself back, re-anchors its own pose off the walls, and repeats,    */
/*  searching the tolerances in config/tuning.cpp by coordinate descent.       */
/*                                                                            */
/*  READ docs/ltv-tuning.md BEFORE RUNNING THIS. It needs a clear field and    */
/*  it drives at full speed unattended.                                       */
/*                                                                            */
/*  WHAT MAKES IT TRUSTWORTHY, and the reason it is worth more than a bigger   */
/*  grid search: before searching anything it runs the SAME configuration      */
/*  three times and measures how much the score moves on its own. That spread  */
/*  is the noise floor, and no candidate is ever accepted unless it beats the  */
/*  incumbent by more than it. tuner/sweep.h warns a human to eyeball this;    */
/*  here the machine measures it and refuses to bank anything smaller.         */
/*                                                                            */
/*  It also never leaves the robot reconfigured. Every tolerance is saved on   */
/*  entry and restored on exit, on abort, and on the Button B interrupt -- the */
/*  result comes out as a paste-ready block on the console, and pasting it is  */
/*  a decision a human makes.                                                 */
/*                                                                            */
/*  Run tuner::characterize() FIRST. This cannot fix a bad feedforward, and it */
/*  refuses to start if it can see that one has never been run.               */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_AUTOTUNE_H__
#define __TUNER_AUTOTUNE_H__

namespace tuner {

// ============================================================================
// The shared field protocol
//
// One scoring path, one way of driving it, one way of getting the robot back
// to the start line. sweepRamsete(), sweepLTV() and autotune() all go through
// these so that their scores are comparable to each other -- three different
// copies of "drive an S-curve and measure it" would not be.
// ============================================================================

// Where the scoring path starts. Field inches, project compass heading.
extern const double trial_start_x, trial_start_y, trial_start_h;

// One run of the scoring path with whatever gains are currently installed.
struct TrialResult {
  double rms_cross;      // in -- THE score
  double max_cross;      // in
  double final_pos_err;  // in
  double elapsed_s;
  double profiled_s;     // what the profile said it should take
  const char* reason;    // follow()'s exit reason, or why the trial was rejected
  bool valid;            // false = do not compare this against anything
};

// Builds the path, follows it, and applies the validity rules: a run that
// stalled, timed out, or took more than 1.4x its profiled time did not track
// the path and its flatteringly low cross-track error is an artifact.
TrialResult runFollowTrial();

// Drives back to the start line and re-anchors the pose off the field walls,
// so that drift does not carry from one trial into the next. BLOCKING, ~4 s.
void returnToStart();

// Prompts (rumble + console), counts down, and seeds the pose at the start.
void placeRobot(double seconds);

// ============================================================================

// BLOCKING, about four minutes. Prints a per-trial table, the measured noise
// floor, and a paste-ready block. Button B aborts at any trial boundary.
void autotune();

}  // namespace tuner

#endif  // __TUNER_AUTOTUNE_H__
