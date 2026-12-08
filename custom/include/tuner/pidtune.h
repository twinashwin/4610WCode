/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/pidtune.h                                                           */
/*                                                                            */
/*  Automated tuning for the two drive PIDs: turn_kp/ki/kd and                 */
/*  distance_kp/ki/kd. Put the robot down, start it, walk away.                */
/*                                                                            */
/*  It runs the same movement over and over, scores each run, and searches the */
/*  three gains by coordinate descent -- the same method tuner::autotune()     */
/*  uses on the LTV tolerances, against the same discipline about noise. When  */
/*  it finishes it prints a paste-ready block AND puts the result on the brain */
/*  screen, so a tune can be read off the robot without a laptop.              */
/*                                                                            */
/*  WHAT IT SCORES: ITAE, the integral of time * |error| over a fixed window.  */
/*  One number. Error in the first instants is nearly free -- the robot cannot */
/*  teleport -- while error that lingers costs more the longer it lasts, so    */
/*  the score prefers a response that arrives quickly AND stays put, and it    */
/*  penalises oscillation without a separate overshoot term or any weighting   */
/*  to argue about. Settle time and peak overshoot are measured and reported   */
/*  next to it, so a losing configuration tells you WHY it lost, but they do   */
/*  not enter the score.                                                       */
/*                                                                            */
/*  SECOND TERM, turn and drive modes (2026-12-07): the time until the move's  */
/*  own "arrived" exit fired, a move that never arrives charged the whole      */
/*  pidtune_move_limit_msec. Each half is a percentage of the run's first      */
/*  trial and pidtune_arrival_weight blends them (0 = ITAE only). Added        */
/*  because ITAE alone found gains that got close fast but crept inside the     */
/*  arrival test, so autons sat out their time limits. Every trial prints how  */
/*  many of its moves arrived, and how many only via the big tolerance.        */
/*                                                                            */
/*  THE WINDOW IS FIXED, and that is the important part. Scoring "until the    */
/*  PID declares arrival" would fold the arrival criteria into the measurement */
/*  -- a configuration that quits early through the big-tolerance path would   */
/*  score well for exactly the wrong reason. Instead every trial is charged    */
/*  for the full window, and a move that stopped short pays for the error it   */
/*  left on the table right up to the end of it.                               */
/*                                                                            */
/*  WHAT MAKES IT TRUSTWORTHY, and why it is worth more than a bigger grid:    */
/*  before searching anything it runs the SAME gains three times and measures  */
/*  how far apart the scores land. That spread is the noise floor, and no      */
/*  candidate is ever accepted unless it beats the incumbent by more than it.  */
/*  If the noise floor comes back large next to the score itself, the tuner    */
/*  says so and expects to find nothing -- which is a real answer about the    */
/*  robot, not a failure of the search.                                        */
/*                                                                            */
/*  IT NEVER RECONFIGURES THE ROBOT. Every gain is saved on entry and restored */
/*  on every exit path -- normal finish, preflight refusal, drift stop, or the */
/*  Button B abort. What comes out is a recommendation; pasting it into        */
/*  config/tuning.cpp is a decision a human makes.                             */
/*                                                                            */
/*  ORDER MATTERS. Tune the TURN first. turnToAngle() runs one PID and nothing */
/*  else, so its score is clean. driveTo() runs the distance PID and the       */
/*  heading PID together, so tuning distance gains while the heading gains are */
/*  bad means partly scoring the heading loop.                                 */
/*                                                                            */
/*  SPACE: the turn tune needs only room to rotate in place. The drive tune    */
/*  needs a clear lane of pidtune_drive_in plus a couple of feet -- about 6 ft */
/*  at the default 48 inches -- and drives back down it between trials.        */
/*                                                                            */
/*  Both are reached only through config/tuning.cpp (debug = true plus         */
/*  default_routine), like the other tuner routines, because both drive the    */
/*  robot unattended and neither belongs one mis-tap away on a match screen.   */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_PIDTUNE_H__
#define __TUNER_PIDTUNE_H__

namespace tuner {

// RUN THESE IN ORDER. Each is measured through the loops above it, so tuning
// one against a bad upstream loop fits it to that loop's mistakes:
//
//   1. tunePidTurn()      turnToAngle runs ONE PID -- nothing upstream
//   2. tunePidHeading()   needs good turn gains (it turns between trials)
//   3. tunePidDrive()     steered by the heading loop the whole way
//
// Paste each result in and rebuild before running the next.

// BLOCKING, about 3 minutes. Turns in place repeatedly, searching turn_kp /
// turn_ki / turn_kd. Each trial turns every angle in pidtune_turn_angles_deg
// (20 / 45 / 90 / 180 by default) right and back left, scoring both legs, so
// the gains are judged on small and big turns in both directions rather than
// fitted to one. Needs no space beyond the robot's own footprint.
// Button B aborts at any trial boundary.
void tunePidTurn();

// BLOCKING, about 3-4 minutes. Searches heading_correction_kp / ki / kd -- the
// loop that keeps a drive straight.
//
// Each trial deliberately starts the robot pidtune_heading_offset_deg OFF its
// heading and then drives, scoring how well the loop pulls it back. That offset
// is not incidental: a drive that starts square gives the heading PID nothing
// to reject, every candidate scores near zero, and the search cannot tell them
// apart. NEEDS A CLEAR LANE.
void tunePidHeading();

// BLOCKING, about 3-4 minutes. Drives pidtune_drive_in forward and back
// repeatedly, searching distance_kp / distance_ki / distance_kd.
//
// Run the turn and heading tunes FIRST and paste their results in: this move is
// steered by the heading PID the whole way, and a heading loop that is fighting
// the drive shows up in this score as though the distance gains caused it.
void tunePidDrive();

}  // namespace tuner

#endif  // __TUNER_PIDTUNE_H__
