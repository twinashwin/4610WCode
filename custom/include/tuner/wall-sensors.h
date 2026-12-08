/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/wall-sensors.h                                                      */
/*                                                                            */
/*  Wall distance sensor offset calibration: where each of the four sensors'   */
/*  faces sits from the robot's center, along its own beam. Those are the      */
/*  numbers every resetPosition*() adds to a reading (front/back offsetY,      */
/*  left/right offsetX in config/tuning.cpp).                                  */
/*                                                                            */
/*  HOW. The robot starts with its back flat on a wall, so it is square to     */
/*  it. It drives a few inches off the wall and turns to face each sensor at   */
/*  the same wall in turn: back, right, front, left. Odometry says how far     */
/*  the center has moved from the start, so every reading is taken from a      */
/*  known distance, up to one unknown: how far the center was from the wall    */
/*  at the start.                                                              */
/*                                                                            */
/*  THE TAPE NUMBERS REMOVE THAT UNKNOWN. A sensor pair that faces opposite    */
/*  ways reads the same wall from the same center, half a turn apart, so the   */
/*  two offsets must add up to the distance between the two sensor faces.      */
/*  Measure that with a tape (front face to back face along the robot, left    */
/*  face to right face across it) and the start distance drops out. Without    */
/*  a tape number the routine uses sensor_cal_back_to_center_in instead.       */
/*                                                                            */
/*  It prints the lines to paste and never changes the tunables itself.        */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_WALL_SENSORS_H__
#define __TUNER_WALL_SENSORS_H__

namespace tuner {

// BLOCKING, about 20 s. Start with the robot's back pressed flat on a field
// wall, lift down, claw closed, 3 ft of clear wall and floor. Controller B
// aborts; A dismisses the result.
void calibrateWallSensors();

}  // namespace tuner

#endif // __TUNER_WALL_SENSORS_H__
