/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/ltv.cpp                                                              */
/*                                                                            */
/*  The LTV unicycle controller and the little Riccati solver that produces    */
/*  its gains. No Eigen, no heap, no matrix bigger than 2x2 -- the whole thing */
/*  is a few hundred microseconds of arithmetic, solved once at startup.       */
/*                                                                            */
/*  ------------------------------------------------------------------------  */
/*  THE DERIVATION -- read this before changing any of the arithmetic.        */
/*  ------------------------------------------------------------------------  */
/*                                                                            */
/*  The error state is the reference pose expressed in the ROBOT's frame:     */
/*                                                                            */
/*      e = [ e_x  e_y  e_th ]'                                               */
/*                                                                            */
/*  which is the same three numbers ramsete() computes. Linearizing the        */
/*  unicycle error dynamics about a reference travelling at speed v with zero  */
/*  turn rate, and taking the corrections (dv, dw) as the inputs:              */
/*                                                                            */
/*      A = [ 0 0 0 ]        B = [ 1 0 ]                                       */
/*          [ 0 0 v ]            [ 0 0 ]                                       */
/*          [ 0 0 0 ]            [ 0 1 ]                                       */
/*                                                                            */
/*  A is NILPOTENT -- A*A is exactly zero -- so the zero-order-hold            */
/*  discretization needs no matrix exponential and no series truncation. The   */
/*  two-term expansion IS the exact answer:                                    */
/*                                                                            */
/*      Ad = I + A*dt                Bd = (I*dt + A*dt^2/2) * B                */
/*                                                                            */
/*         = [ 1 0 0    ]               = [ dt  0        ]                     */
/*           [ 0 1 v*dt ]                 [ 0   v*dt^2/2 ]                     */
/*           [ 0 0 1    ]                 [ 0   dt       ]                     */
/*                                                                            */
/*  Look at the sparsity: e_x is driven only by the first input and touches    */
/*  nothing else, while e_y and e_th are driven only by the second. With a     */
/*  diagonal Q and R the problem SPLITS into two independent LQRs, and the     */
/*  gain matrix is block diagonal:                                            */
/*                                                                            */
/*      K = [ k1  0   0  ]                                                     */
/*          [ 0   k2  k3 ]                                                     */
/*                                                                            */
/*  That split is why there is no 3x3 anything in this file.                   */
/*                                                                            */
/*    BLOCK 1 (along-track) is scalar, and v does not appear in it at all --   */
/*    hence k1 is a single number rather than a table column, and the "time    */
/*    varying" in the controller's name is entirely about k2 and k3. Its DARE  */
/*    reduces to a quadratic with a closed-form root, so it is not iterated.   */
/*                                                                            */
/*    BLOCK 2 (lateral + heading) is 2x2 with ONE input, so the (R + B'PB)     */
/*    term is a scalar and even this block needs no matrix inverse. It is      */
/*    solved by Riccati value iteration, warm-started from the previous row.   */
/*                                                                            */
/*  Cost: Q = diag(1/qx^2, 1/qy^2, 1/qth^2), R = diag(1/rv^2, 1/rw^2) --       */
/*  Bryson's rule, so every knob is a tolerance in its own unit. INCHES AND    */
/*  RADIANS, see the warning by ltv_q_x in config/tuning.cpp.                  */
/*                                                                            */
/*  VERIFIED OFF-ROBOT, and re-verifiable in one command:                     */
/*                                                                            */
/*      python docs/ltv-reference.py                                          */
/*                                                                            */
/*  That script solves the same problem in honest matrix form, diffs it        */
/*  against the hand-expanded arithmetic below, and checks the Riccati         */
/*  residual (~1e-11) and the closed-loop eigenvalues (all inside the unit     */
/*  circle, interpolated points included). RUN IT AFTER CHANGING ANYTHING      */
/*  HERE -- a wrong gain is invisible on the field until it is expensive.      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "path/trajectory.h"
#include "path/ltv.h"
#include <cmath>
#include <cstdio>

namespace path {

// ============================================================================
// The table
// ============================================================================
//
// Rows are evenly spaced in |v| from ltv_table_v_min to the top speed the profile can
// ask for -- at the current path_max_vel that is about an inch per second
// apart. k2 and k3 are smooth and nearly flat in v over that spacing, so
// linear interpolation between rows is well below anything the robot can feel.

// NOT in config/tuning.cpp, unlike every other number here: this dimensions a
// static array, so it has to be a compile-time constant. The tunable that goes
// with it -- the speed the table starts at -- is ltv_table_v_min.
static const int ROWS = 41;

// The floor of the table is ltv_table_v_min (config/tuning.cpp). It cannot be
// zero -- see the degeneracy note by gainsAt() below.

struct Row {
  double v, k2, k3;
};

static Row table_rows[ROWS];
static double table_k1 = 0;      // speed-independent, see the derivation above
static bool table_ok = false;
static const char* table_err = "not built";
static double build_msec = 0;

// What the cached table was built from. A build is skipped only if every one of
// these still matches, which is what makes ltvBuildTable() safe to call in the
// auto-tuner's inner loop.
static double built_qx = -1, built_qy = -1, built_qth = -1;
static double built_rv = -1, built_rw = -1, built_dt = -1, built_vmax = -1;

// Top of the table. Above path_max_vel by a margin, because v_start can carry a
// chained path in faster than its own profile ever plans for, and clamping to
// the last row is a worse answer than having a row there.
static double tableVMax() {
  double top = path_max_vel * 1.15;
  if (top < ltv_table_v_min + 10.0) top = ltv_table_v_min + 10.0;
  return top;
}

// ============================================================================
// Block 1 -- along-track, scalar, closed form
// ============================================================================
//
// With a = 1 and b = dt the scalar DARE
//
//     p = p - p^2 b^2/(r + p b^2) + q
//
// rearranges to  b^2 p^2 - q b^2 p - q r = 0,  whose positive root is
//
//     p = q/2 + sqrt(q^2/4 + q r / b^2)
//
// and then k = b p / (r + p b^2). No iteration, and no way for it to fail to
// converge -- which is worth having on the axis that sets driving speed.

static double solveBlock1(double q, double r, double dt) {
  double p = q * 0.5 + sqrt(q * q * 0.25 + q * r / (dt * dt));
  return dt * p / (r + p * dt * dt);
}

// ============================================================================
// Block 2 -- lateral + heading, 2x2, one input
// ============================================================================
//
//     A = [ 1  v*dt ]     B = [ v*dt^2/2 ]     Q = diag(1/qy^2, 1/qth^2)
//         [ 0  1    ]         [ dt       ]     R = 1/rw^2
//
// Value iteration on P, symmetrized each step so rounding cannot walk P away
// from the symmetric solution it is supposed to converge to. p_io is in/out:
// pass the previous row's P to warm-start, which drops a cold ~1700 iterations
// to a few hundred.
//
// Returns false if it did not converge or went non-finite -- and the caller
// MUST honour that, because the alternative is steering on a NaN.


static bool solveBlock2(double v, double qy, double qth, double rw, double dt,
                        double p_io[3], double* k2, double* k3) {
  double a12 = v * dt;
  double b0 = v * dt * dt * 0.5;
  double b1 = dt;
  double q0 = 1.0 / (qy * qy);
  double q1 = 1.0 / (qth * qth);
  double r = 1.0 / (rw * rw);

  // P is symmetric: [p0 p1; p1 p2].
  double p0 = p_io[0], p1 = p_io[1], p2 = p_io[2];

  bool converged = false;
  for (int i = 0; i < ltv_solve_max_iter && !converged; i++) {
    // P*B (2x1), then the scalar B'PB and the row vector B'PA.
    double pb0 = p0 * b0 + p1 * b1;
    double pb1 = p1 * b0 + p2 * b1;
    double s = r + b0 * pb0 + b1 * pb1;
    if (!(s > 0)) { table_err = "block 2: R + B'PB went non-positive"; return false; }

    // B'PA = [ pb0, pb0*a12 + pb1 ]
    double g0 = pb0;
    double g1 = pb0 * a12 + pb1;

    // A'PA for A = [1 a12; 0 1]
    double apa0 = p0;
    double apa1 = p0 * a12 + p1;
    double apa2 = a12 * (p0 * a12 + p1) + (p1 * a12 + p2);

    double n0 = q0 + apa0 - g0 * g0 / s;
    double n1 =      apa1 - g0 * g1 / s;
    double n2 = q1 + apa2 - g1 * g1 / s;

    double d = fabs(n0 - p0);
    if (fabs(n1 - p1) > d) d = fabs(n1 - p1);
    if (fabs(n2 - p2) > d) d = fabs(n2 - p2);
    double scale = 1.0 + fabs(p0) + fabs(p1) + fabs(p2);

    p0 = n0; p1 = n1; p2 = n2;
    if (!(p0 == p0) || !(p1 == p1) || !(p2 == p2)) {
      table_err = "block 2: P went non-finite";
      return false;
    }
    if (d <= 1e-13 * scale) converged = true;
  }
  if (!converged) { table_err = "block 2: Riccati iteration hit ltv_solve_max_iter"; return false; }

  double pb0 = p0 * b0 + p1 * b1;
  double pb1 = p1 * b0 + p2 * b1;
  double s = r + b0 * pb0 + b1 * pb1;
  *k2 = pb0 / s;
  *k3 = (pb0 * a12 + pb1) / s;

  p_io[0] = p0; p_io[1] = p1; p_io[2] = p2;
  return true;
}

// ============================================================================
// ltvBuildTable
// ============================================================================

bool ltvBuildTable() {
  double vmax = tableVMax();

  // Cache hit. Every field, because the auto-tuner changes exactly one of them
  // per trial and a stale table would score the wrong gains.
  if (table_ok &&
      built_qx == ltv_q_x && built_qy == ltv_q_y && built_qth == ltv_q_theta &&
      built_rv == ltv_r_v && built_rw == ltv_r_w && built_dt == ltv_dt &&
      built_vmax == vmax) {
    return true;
  }

  table_ok = false;
  double t0 = Brain.timer(msec);

  // Fail closed on a nonsensical cost. Bryson's rule divides by each of these,
  // so a zero here is an infinite gain, and a negative one is an LQR problem
  // with no solution at all.
  if (!(ltv_q_x > 0) || !(ltv_q_y > 0) || !(ltv_q_theta > 0) ||
      !(ltv_r_v > 0) || !(ltv_r_w > 0) || !(ltv_dt > 0)) {
    table_err = "a tolerance in config/tuning.cpp is zero, negative or NaN";
    return false;
  }

  table_k1 = solveBlock1(1.0 / (ltv_q_x * ltv_q_x), 1.0 / (ltv_r_v * ltv_r_v), ltv_dt);
  if (!(table_k1 == table_k1) || table_k1 <= 0) {
    table_err = "block 1: k1 solved non-finite";
    return false;
  }

  // Sweep upward so each row warm-starts from the one below it.
  double p[3] = { 1.0 / (ltv_q_y * ltv_q_y), 0.0, 1.0 / (ltv_q_theta * ltv_q_theta) };
  for (int i = 0; i < ROWS; i++) {
    double v = ltv_table_v_min + (vmax - ltv_table_v_min) * ((double)i / (double)(ROWS - 1));
    double k2, k3;
    if (!solveBlock2(v, ltv_q_y, ltv_q_theta, ltv_r_w, ltv_dt, p, &k2, &k3)) {
      printf("# ltvBuildTable(): FAILED at v = %.2f in/s -- %s\n", v, table_err);
      return false;
    }
    table_rows[i].v = v;
    table_rows[i].k2 = k2;
    table_rows[i].k3 = k3;
  }

  built_qx = ltv_q_x;   built_qy = ltv_q_y;  built_qth = ltv_q_theta;
  built_rv = ltv_r_v;   built_rw = ltv_r_w;  built_dt = ltv_dt;
  built_vmax = vmax;

  build_msec = Brain.timer(msec) - t0;
  table_err = "ok";
  table_ok = true;
  return true;
}

bool ltvReady() { return table_ok; }
const char* ltvError() { return table_err; }
double ltvBuildMsec() { return build_msec; }

// ============================================================================
// gainsAt
// ============================================================================
//
// Two things happen here that the table itself does not encode.
//
// REVERSE is a sign flip on k2 and nothing else. Only |v| is tabulated because
// K(-v) = [k1, -k2, k3]: a robot backing up has to steer the OPPOSITE way to
// correct the same lateral error. Ramsete gets this for free from the sign of
// rv inside its b*rv*sinc*e_y term; here it is explicit.
//
// NEAR ZERO SPEED the controller degrades, and it has to. Look at the A matrix
// at the top of this file with v = 0: the e_y row is entirely zero and no input
// reaches it. Lateral error is UNCONTROLLABLE at a standstill -- a robot that
// is not moving cannot drive sideways, which is a fact about differential
// drives and not a shortcoming of the solver. Formally the DARE stops having a
// stabilizing solution there, and value iteration diverges rather than
// returning something wrong, which is why the table starts at ltv_table_v_min.
//
// Below ltv_table_v_min we hold the first row's k1/k3 and fade k2 out linearly with |v|.
// The fade is the honest extrapolation -- the true k2 does go to zero with v --
// and it also stops a stale lateral gain from sitting there commanding a turn
// while the robot is stopped.
//
// The practical consequence is the one path_v_end already exists for: end paths
// with a little speed left and hand the last inch to a settling move. Same
// advice as Ramsete, same reason.

LtvGains ltvGainsAt(double v) {
  LtvGains g = { 0, 0, 0 };
  if (!table_ok) return g;

  double av = fabs(v);
  double sign = (v < 0) ? -1.0 : 1.0;

  if (av <= ltv_table_v_min) {
    g.k1 = table_k1;
    g.k2 = table_rows[0].k2 * (av / ltv_table_v_min) * sign;
    g.k3 = table_rows[0].k3;
    return g;
  }

  double vmax = table_rows[ROWS - 1].v;
  if (av >= vmax) {
    g.k1 = table_k1;
    g.k2 = table_rows[ROWS - 1].k2 * sign;
    g.k3 = table_rows[ROWS - 1].k3;
    return g;
  }

  double step = (vmax - ltv_table_v_min) / (double)(ROWS - 1);
  int i = (int)((av - ltv_table_v_min) / step);
  if (i < 0) i = 0;
  if (i > ROWS - 2) i = ROWS - 2;
  double f = (av - table_rows[i].v) / step;

  g.k1 = table_k1;
  g.k2 = (table_rows[i].k2 + f * (table_rows[i + 1].k2 - table_rows[i].k2)) * sign;
  g.k3 = table_rows[i].k3 + f * (table_rows[i + 1].k3 - table_rows[i].k3);
  return g;
}

// ============================================================================
// The control law
// ============================================================================
//
//   e_x   =  cos(ptheta)*dx + sin(ptheta)*dy      forward error, in
//   e_y   = -sin(ptheta)*dx + cos(ptheta)*dy      left error, in
//   e_th  =  wrapPi(rtheta - ptheta)              rad
//
//   v = rv + k1*e_x
//   w = rw + k2*e_y + k3*e_th
//
// Feedforward plus a linear correction, and that is the whole thing -- there is
// no cos(e_th) factor as in Ramsete, because the linearization already accounts
// for the heading error being small. It stops being true at very large heading
// error, where LTV pushes harder than Ramsete would; a follower that far off
// its path has already lost, and the stall watchdog in follow() is the backstop.
//
// A table that failed to build returns the pure feedforward rather than zero.
// Zero would stop the robot dead mid-path; the feedforward at least completes
// the motion open-loop, and follow() has already printed the failure loudly.

Command ltv(double px, double py, double ptheta,
            double rx, double ry, double rtheta,
            double rv, double rw) {
  Command cmd;
  cmd.v = rv;
  cmd.w = rw;
  if (!table_ok) return cmd;

  double dx = rx - px;
  double dy = ry - py;
  double c = cos(ptheta), s = sin(ptheta);

  double e_x  =  c * dx + s * dy;
  double e_y  = -s * dx + c * dy;
  double e_th = wrapPi(rtheta - ptheta);

  LtvGains g = ltvGainsAt(rv);

  cmd.v = rv + g.k1 * e_x;
  cmd.w = rw + g.k2 * e_y + g.k3 * e_th;
  return cmd;
}

// ============================================================================
// ltvPrintTable
// ============================================================================

void ltvPrintTable() {
  printf("# ---- LTV gain table ----\n");
  printf("# tolerances: q_x=%.3f in  q_y=%.3f in  q_theta=%.3f rad  "
         "r_v=%.3f in/s  r_w=%.3f rad/s  dt=%.4f s\n",
         ltv_q_x, ltv_q_y, ltv_q_theta, ltv_r_v, ltv_r_w, ltv_dt);
  if (!table_ok) {
    printf("# TABLE NOT READY: %s\n", table_err);
    return;
  }
  printf("# built in %.1f ms.  k1 = %.6f (in/s per in, speed-independent)\n",
         build_msec, table_k1);
  printf("v,k2,k3\n");
  for (int i = 0; i < ROWS; i++) {
    printf("%.3f,%.6f,%.6f\n", table_rows[i].v, table_rows[i].k2, table_rows[i].k3);
  }
  printf("# ------------------------\n");
}

}  // namespace path
