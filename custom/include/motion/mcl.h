/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  motion/mcl.h                                                              */
/*                                                                            */
/*  Monte Carlo Localization: a particle filter over (x, y) that fuses the    */
/*  four wall distance sensors into the odometry pose, continuously, while    */
/*  enabled. Heading is NOT estimated -- the IMU owns it, and every particle  */
/*  shares getInertialHeading().                                              */
/*                                                                            */
/*  Used from skills runs only:                                               */
/*                                                                            */
/*      setPos(...); resetPositionFront();      // seed the pose first        */
/*      mcl::initialize(x_pos, y_pos, mcl_seed_spread_in);                    */
/*      mcl::setEnabled(true);                                                */
/*      ... the routine, unchanged ...                                        */
/*      mcl::setEnabled(false);                                               */
/*                                                                            */
/*  Every knob is in the "Monte Carlo Localization" section of                */
/*  config/tuning.cpp. mcl_gain = 0 is SHADOW MODE: the filter runs and       */
/*  reports but never touches the pose -- validate there first.               */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __MCL_H__
#define __MCL_H__

namespace mcl {

// Launch the background task. First call starts it; later calls are no-ops
// (the function-local static thread idiom, like chassis::startTracking()).
// setEnabled(true) calls this itself, so routines never need to.
void start();

// Turn the filter on or off. While off the task idles and touches nothing.
// Enabling starts the task and, if the cloud has never been seeded, seeds it
// around the current pose.
void setEnabled(bool on);
bool isEnabled();

// Scatter the whole cloud around (x, y) with the given stddev in inches --
// call with mcl_seed_spread_in right after the pose is seeded. Also called
// internally when a setPos()-sized pose jump is detected.
void initialize(double x, double y, double spread_in);

// Read-only telemetry. estX/estY are the cloud's weighted mean, neff the
// effective sample size (near mcl_particles = healthy, near 1 = collapsed),
// beamsUsed how many of the 4 sensors survived the gates last update.
double estX();
double estY();
double neff();
int beamsUsed();

}  // namespace mcl

#endif  // __MCL_H__
