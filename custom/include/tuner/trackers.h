/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/trackers.h                                                          */
/*                                                                            */
/*  Tracking-wheel offset calibration. Spins the robot in place, once each     */
/*  way, and works out how far each tracking wheel sits from the center of     */
/*  rotation from how far it rolled -- the numbers a tape measure cannot get   */
/*  right, because a tape measure cannot see where the center of rotation is.  */
/*                                                                            */
/*  THE MATH. A wheel a distance d from the center of rotation rolls an arc of */
/*  d * theta when the robot turns through theta radians. The inertial gives   */
/*  theta, the encoder gives the arc, and d is the quotient. Ten turns make    */
/*  theta big, so the encoder's resolution and any wobble at the start and     */
/*  end wash out. Nothing depends on hitting the target angle exactly: the      */
/*  measured rotation is what the arc is divided by.                           */
/*                                                                            */
/*  THE SIGN comes out the way config/tuning.cpp's "Tracking wheels" section   */
/*  wants it: odometry integrates travel / dtheta + offset, so the offset that */
/*  zeros a pure spin is minus travel over theta. Paste the printed numbers    */
/*  straight in. The routine never changes the tunables itself.                */
/*                                                                            */
/*  WHAT SCALES THE RESULT. The inertial's rotation scale and the tracking     */
/*  wheel's diameter both multiply straight into the answer. A 1% error in     */
/*  either is a 1% error in the offset -- 0.03 in on a 3 in offset. Calibrate  */
/*  the diameters first (drive a measured straight line); check the inertial   */
/*  by noting where the robot points before the run and after it: the two       */
/*  passes cancel, so it should point exactly the same way.                    */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_TRACKERS_H__
#define __TUNER_TRACKERS_H__

namespace tuner {

// BLOCKING, about a minute. Spins tracker_cal_turn_deg clockwise, settles,
// reads both trackers, spins the same amount back, reads again, and prints
// the offsets from each pass, their average, and the spread between them, to
// the console and the controller. Needs one robot-length of clear floor all
// round. Controller B aborts; A dismisses the result.
void calibrateTrackerOffsets();

}  // namespace tuner

#endif // __TUNER_TRACKERS_H__
