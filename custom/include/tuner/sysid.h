/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  tuner/sysid.h                                                             */
/*                                                                            */
/*  Drivetrain characterization. Drives a fixed sequence of ramps and steps,   */
/*  fits V = kS*sgn(v) + kV*v + kA*a by least squares, and prints the result   */
/*  as lines you can paste straight into config/tuning.cpp.                    */
/*                                                                            */
/*  READ THE SPACE REQUIREMENTS at the top of tuner/sysid.cpp before running   */
/*  this. It drives the length of the field at increasing speed.               */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#ifndef __TUNER_SYSID_H__
#define __TUNER_SYSID_H__

namespace tuner {

struct FeedforwardFit {
  double kS, kV, kA;
  double r2;          // 1.0 = the model explains the data perfectly
  double rms_resid;   // V, typical distance between model and measurement
  int samples;
  double v_max_seen;  // in/s or rad/s, the fastest the test actually went
  bool ok;
};

// Online least-squares for V = kS*sgn(v) + kV*v + kA*a.
//
// Nothing is stored per sample -- six normal-equation sums, three right-hand
// sides, and two more for r-squared. That O(1) memory is the whole reason this
// fits on a V5 alongside a 16 KB trajectory buffer.
//
// DOUBLE, NOT FLOAT, and this is not the same call as Sample's floats. With `a`
// in in/s^2 the s33 contributions are around 10^4 per sample while s11 is just
// the count; over a couple of thousand samples the normal matrix spans about
// seven orders of magnitude, and the determinant is a difference of large
// products. That is comfortable in double and destroys the fit in float.
class Regression {
 public:
  Regression() { reset(); }
  void reset();
  void add(double v, double a, double volts);
  bool solve(FeedforwardFit& out) const;
  int count() const { return n; }

 private:
  double s11, s12, s13, s22, s23, s33;
  double b1, b2, b3;
  double syy, sy;
  int n;
};

// BLOCKING. Runs the full test sequence -- linear and angular, quasistatic and
// dynamic, both directions -- and prints the fits. Roughly two minutes.
void characterize();

// Feeds the Regression synthetic data with known coefficients and prints
// whether it recovers them. Costs nothing, moves nothing, and is the right way
// to prove the solver before trusting it with a robot.
void selfTest();

}  // namespace tuner

#endif  // __TUNER_SYSID_H__
