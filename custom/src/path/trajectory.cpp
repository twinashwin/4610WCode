/*----------------------------------------------------------------------------*/
/*                                                                            */
/*  path/trajectory.cpp                                                       */
/*                                                                            */
/*  Waypoints -> cubic Hermite spline -> even arc-length resampling ->         */
/*  curvature speed cap -> forward/backward acceleration passes -> time.       */
/*                                                                            */
/*  Read the ANGLE CONVENTIONS block at the top of path/trajectory.h first.    */
/*  Everything below the waypoint conversion runs in the MATH frame.           */
/*                                                                            */
/*----------------------------------------------------------------------------*/

#include "vex.h"
#include "motor-control.h"
#include "utils.h"
#include "path/trajectory.h"
#include <cmath>
#include <cstdio>

namespace path {

// ============================================================================
// The one buffer
// ============================================================================

// 512 * 32 bytes = 16 KB, in .bss, allocated once for the life of the program.
// The project allocates nothing dynamically anywhere and this keeps it that way.
// It is file-static rather than a local because a VEX thread stack is nowhere
// near 16 KB -- a Trajectory on the stack silently corrupts whatever is below it.
static Trajectory the_buffer;

Trajectory& buffer() { return the_buffer; }

// Catches an accidental double creeping into Sample, which would double the
// footprint and is the single easiest way to break this file.
static_assert(sizeof(Trajectory) < 20000, "Trajectory too large for .bss budget");

Limits defaultLimits() {
  Limits lim;
  lim.max_vel       = path_max_vel;
  lim.max_accel     = path_max_accel;
  lim.max_decel     = path_max_decel;
  lim.max_lat_accel = path_max_lat_accel;
  lim.resolution    = path_resolution_in;
  // Seed the opening speed from what the robot is actually doing, so a path
  // entered straight out of an exit = false move does not profile itself from a
  // standstill it is not at and immediately ask for a deceleration.
  // fabs() because the profile works in unsigned speed; `dir` carries the sign.
  lim.v_start       = fabs(robot_vel_in_s);
  lim.v_end         = path_v_end;
  return lim;
}

// ============================================================================
// Cubic Hermite basis
// ============================================================================
//
//   h00 = 2u^3 - 3u^2 + 1     h10 = u^3 - 2u^2 + u
//   h01 = -2u^3 + 3u^2        h11 = u^3 - u^2
//
// p(u) = h00*p_i + h10*m_i + h01*p_i+1 + h11*m_i+1, with the tangents m scaled
// by a length so the curve leaves each waypoint on its specified heading.

struct Vec2 { double x, y; };

static Vec2 hermitePos(const Vec2& p0, const Vec2& m0, const Vec2& p1, const Vec2& m1, double u) {
  double u2 = u * u, u3 = u2 * u;
  double h00 =  2*u3 - 3*u2 + 1;
  double h10 =      u3 - 2*u2 + u;
  double h01 = -2*u3 + 3*u2;
  double h11 =      u3 -   u2;
  Vec2 r;
  r.x = h00*p0.x + h10*m0.x + h01*p1.x + h11*m1.x;
  r.y = h00*p0.y + h10*m0.y + h01*p1.y + h11*m1.y;
  return r;
}

static Vec2 hermiteD1(const Vec2& p0, const Vec2& m0, const Vec2& p1, const Vec2& m1, double u) {
  double u2 = u * u;
  double h00 =  6*u2 - 6*u;
  double h10 =  3*u2 - 4*u + 1;
  double h01 = -6*u2 + 6*u;
  double h11 =  3*u2 - 2*u;
  Vec2 r;
  r.x = h00*p0.x + h10*m0.x + h01*p1.x + h11*m1.x;
  r.y = h00*p0.y + h10*m0.y + h01*p1.y + h11*m1.y;
  return r;
}

static Vec2 hermiteD2(const Vec2& p0, const Vec2& m0, const Vec2& p1, const Vec2& m1, double u) {
  Vec2 r;
  r.x = (12*u - 6)*p0.x + (6*u - 4)*m0.x + (-12*u + 6)*p1.x + (6*u - 2)*m1.x;
  r.y = (12*u - 6)*p0.y + (6*u - 4)*m0.y + (-12*u + 6)*p1.y + (6*u - 2)*m1.y;
  return r;
}

// How hard to pull the spline along each waypoint's heading. 1.2x the distance
// to the NEARER neighbour, clamped: too short and the curve overshoots to the
// outside of the corner swinging round to meet the specified heading, too long
// and it bulges past the waypoint entirely.
static double chooseTangentLength(const Waypoint* wp, int count, int i) {
  double best = 1e9;
  if (i > 0)         best = fmin(best, hypot(wp[i].x - wp[i-1].x, wp[i].y - wp[i-1].y));
  if (i < count - 1) best = fmin(best, hypot(wp[i+1].x - wp[i].x, wp[i+1].y - wp[i].y));
  if (best > 1e8) best = 24;  // single-segment degenerate case
  double L = 1.2 * best;
  if (L < 6)  L = 6;
  if (L > 60) L = 60;
  return L;
}

// ============================================================================
// build
// ============================================================================

Trajectory& build(const Waypoint* wp, int count, const Limits& lim, int dir) {
  Trajectory& tr = the_buffer;
  tr.n = 0;
  tr.total_t = 0;
  tr.total_s = 0;
  tr.dir = (dir >= 0) ? 1 : -1;
  tr.ok = false;
  tr.err = nullptr;

  double t_build_start = Brain.timer(msec);

  if (count < 2) { tr.err = "need >= 2 waypoints"; return tr; }
  if (lim.resolution <= 0.01) { tr.err = "resolution too small"; return tr; }

  // ---- Waypoint headings into the math frame, and the cusp check ----------
  //
  // A cusp -- the robot arriving at a waypoint and leaving it facing more or
  // less backwards -- cannot be represented by one trajectory: v would have to
  // pass through zero and change sign, and the whole profile below assumes a
  // single signed direction. Author two trajectories and chain them with
  // exit = false; that is exactly what dir_change_start / dir_change_end are for.
  for (int i = 0; i + 1 < count; i++) {
    double d = fabs(radToDeg(wrapPi(compassToMath(wp[i+1].heading_deg) -
                                    compassToMath(wp[i].heading_deg))));
    if (d > 150.0) { tr.err = "cusp -- split into two trajectories"; return tr; }
  }

  // ---- Streaming resample -------------------------------------------------
  //
  // Walk u finely across every segment accumulating chord length, and emit a
  // sample each time the accumulator crosses the next multiple of resolution,
  // interpolating between the two bracketing fine points. This deliberately
  // does NOT build an array of fine samples first: that second buffer would be
  // several times the size of the trajectory itself. Peak extra RAM here is
  // about a hundred bytes.

  double s_accum = 0;      // arc length walked so far
  double s_next  = 0;      // arc length at which the next sample is emitted
  bool   have_prev = false;
  Vec2   prev_p = {0, 0};
  double prev_phi = 0, prev_k = 0;

  for (int seg = 0; seg + 1 < count; seg++) {
    Vec2 p0 = { wp[seg].x,   wp[seg].y   };
    Vec2 p1 = { wp[seg+1].x, wp[seg+1].y };
    double L0 = wp[seg].tangent_len   > 0 ? wp[seg].tangent_len   : chooseTangentLength(wp, count, seg);
    double L1 = wp[seg+1].tangent_len > 0 ? wp[seg+1].tangent_len : chooseTangentLength(wp, count, seg+1);
    double th0 = compassToMath(wp[seg].heading_deg);
    double th1 = compassToMath(wp[seg+1].heading_deg);
    Vec2 m0 = { L0 * cos(th0), L0 * sin(th0) };
    Vec2 m1 = { L1 * cos(th1), L1 * sin(th1) };

    // Denser sub-sampling on long chords, so the chord-length accumulation
    // stays an honest approximation of true arc length.
    double chord = hypot(p1.x - p0.x, p1.y - p0.y);
    int sub = (chord > 36.0) ? 64 : 32;

    for (int j = 0; j <= sub; j++) {
      double u = (double)j / (double)sub;
      Vec2 p  = hermitePos(p0, m0, p1, m1, u);
      Vec2 d1 = hermiteD1(p0, m0, p1, m1, u);
      Vec2 d2 = hermiteD2(p0, m0, p1, m1, u);

      double sp2 = d1.x*d1.x + d1.y*d1.y;
      double phi, k;
      if (sp2 < 1e-9) {
        // Zero derivative: coincident waypoints, or a tangent length of zero.
        // Nothing meaningful to say about direction or curvature here.
        phi = have_prev ? prev_phi : 0.0;
        k = 0.0;
        tr.err = "coincident waypoints";
      } else {
        phi = atan2(d1.y, d1.x);                          // tangent, math frame
        k = (d1.x*d2.y - d1.y*d2.x) / (sp2 * sqrt(sp2));  // CCW+, needs no conversion
      }

      if (!have_prev) {
        // Emit the very first sample exactly at s = 0.
        prev_p = p; prev_phi = phi; prev_k = k;
        have_prev = true;
        if (tr.n >= Trajectory::CAP) { tr.err = "too many samples"; return tr; }
        Sample& s0 = tr.s[tr.n++];
        s0.x = (float)p.x; s0.y = (float)p.y;
        s0.theta = (float)phi; s0.k = (float)k;
        s0.v = 0; s0.w = 0; s0.a = 0; s0.t = 0;
        s_next = lim.resolution;
        continue;
      }

      double step = hypot(p.x - prev_p.x, p.y - prev_p.y);
      // Skip the first segment's u = 0 point, which duplicates the previous
      // segment's endpoint and contributes no length.
      if (step > 1e-9) {
        // One fine step can span several resolution boundaries on a long chord,
        // hence the while rather than an if.
        while (s_accum + step >= s_next) {
          double frac = (s_next - s_accum) / step;
          if (tr.n >= Trajectory::CAP) { tr.err = "too many samples"; return tr; }
          Sample& sm = tr.s[tr.n++];
          sm.x = (float)(prev_p.x + frac * (p.x - prev_p.x));
          sm.y = (float)(prev_p.y + frac * (p.y - prev_p.y));
          // Interpolate the tangent through the wrapped difference, not the raw
          // one: two headings straddling +/-pi average to the direction exactly
          // opposite the right one otherwise.
          sm.theta = (float)(prev_phi + frac * wrapPi(phi - prev_phi));
          sm.k = (float)(prev_k + frac * (k - prev_k));
          sm.v = 0; sm.w = 0; sm.a = 0; sm.t = 0;
          s_next += lim.resolution;
        }
        s_accum += step;
        prev_p = p; prev_phi = phi; prev_k = k;
      }
    }
  }

  // Always land a sample exactly on the final waypoint. Without this the path
  // ends up to one resolution short of where it was asked to go, and the
  // follower's exit_radius is then measured from the wrong point.
  if (tr.n >= Trajectory::CAP) { tr.err = "too many samples"; return tr; }
  {
    double tail = hypot(prev_p.x - tr.s[tr.n-1].x, prev_p.y - tr.s[tr.n-1].y);
    // Only if it is far enough from the last emitted sample to be worth having;
    // a sliver of a segment would give the profile a near-zero ds to divide by.
    if (tail > 0.25 * lim.resolution) {
      Sample& sm = tr.s[tr.n++];
      sm.x = (float)prev_p.x; sm.y = (float)prev_p.y;
      sm.theta = (float)prev_phi; sm.k = (float)prev_k;
      sm.v = 0; sm.w = 0; sm.a = 0; sm.t = 0;
      s_accum += tail;
    }
  }

  if (tr.n < 2) { tr.err = "path too short"; return tr; }
  // The true polyline length, which is NOT quite (n-1)*resolution: the tail
  // sample above lands on the final waypoint rather than on a resolution
  // boundary. Reported, not used -- the profile below deliberately works in
  // uniform resolution steps.
  tr.total_s = (float)s_accum;

  // The spacing the profile below assumes. The final sample may sit slightly
  // closer than this, which biases its own dt a little; at 1 inch resolution
  // that is a couple of milliseconds and not worth carrying a per-sample ds.
  const double ds = lim.resolution;

  // ---- Curvature speed cap -----------------------------------------------
  //
  // Two independent limits, both applied:
  //
  // (a) Wheel feasibility, exact for a tank drive. On a curve of curvature k
  //     the outside wheel runs at v*(1 + |k|*W/2), so holding that at max_vel
  //     caps the chassis at max_vel / (1 + |k|*W/2). No separate tuning needed
  //     -- it falls out of max_vel and the track width.
  //
  // (b) Lateral slip: holding a radius 1/|k| at speed v needs a centripetal
  //     acceleration v^2 * |k|, so v <= sqrt(max_lat_accel / |k|). This is the
  //     analogue of boomerang's existing chase_power slip limiter.
  double W = distance_between_wheels;
  for (int i = 0; i < tr.n; i++) {
    double k = fabs(tr.s[i].k);
    double v = lim.max_vel / (1.0 + k * W * 0.5);
    if (k > 1e-6) {
      double v_slip = sqrt(lim.max_lat_accel / k);
      if (v_slip < v) v = v_slip;
    }
    tr.s[i].v = (float)v;
  }

  // ---- Forward pass: cannot accelerate faster than max_accel --------------
  if (lim.v_start < tr.s[0].v) tr.s[0].v = (float)lim.v_start;
  for (int i = 1; i < tr.n; i++) {
    double reach = sqrt(tr.s[i-1].v * tr.s[i-1].v + 2.0 * lim.max_accel * ds);
    if (reach < tr.s[i].v) tr.s[i].v = (float)reach;
  }

  // ---- Backward pass: must be able to brake to whatever comes next --------
  //
  // v_end is deliberately NOT zero -- see the note in ramsete.cpp. At v = 0 and
  // w = 0 the Ramsete gain k = 2*zeta*sqrt(0) is zero and the controller has no
  // authority whatsoever, so a path profiled to a dead stop ends with the robot
  // parked wherever momentum left it.
  if (lim.v_end < tr.s[tr.n-1].v) tr.s[tr.n-1].v = (float)lim.v_end;
  for (int i = tr.n - 2; i >= 0; i--) {
    double reach = sqrt(tr.s[i+1].v * tr.s[i+1].v + 2.0 * lim.max_decel * ds);
    if (reach < tr.s[i].v) tr.s[i].v = (float)reach;
  }

  // ---- Time, acceleration, angular rate ----------------------------------
  double t = 0;
  for (int i = 0; i < tr.n; i++) {
    tr.s[i].t = (float)t;
    if (i + 1 < tr.n) {
      double vsum = tr.s[i].v + tr.s[i+1].v;
      // Guard the degenerate case where the profile stalled at zero on both
      // ends of an interval; without it dt is infinite and the whole tail of
      // the trajectory becomes unreachable in time.
      if (vsum < 1e-3) vsum = 1e-3;
      t += 2.0 * ds / vsum;
      // Analytic from the profile rather than a difference of the v column: a
      // differentiated speed is noise, and this is exact for the constant
      // acceleration each interval was built with.
      tr.s[i].a = (float)((tr.s[i+1].v * tr.s[i+1].v - tr.s[i].v * tr.s[i].v) / (2.0 * ds));
    } else {
      tr.s[i].a = tr.s[i-1].a;
    }
  }
  tr.total_t = (float)t;

  // ---- Direction --------------------------------------------------------
  //
  // w = k * s_dot ALWAYS, using the UNSIGNED path speed. The tangent to the
  // path rotates the same way regardless of which end of the robot is leading;
  // writing w = k * v with the signed v inverts the steering feedforward on
  // every reverse path. That is the classic reverse-path bug and it presents as
  // the robot steering confidently the wrong way off the field.
  for (int i = 0; i < tr.n; i++) {
    tr.s[i].w = (float)(tr.s[i].k * tr.s[i].v);   // s_dot -- v is still unsigned here
    if (tr.dir < 0) {
      tr.s[i].theta = (float)wrapPi(tr.s[i].theta + M_PI);  // the robot faces backwards
      tr.s[i].v = -tr.s[i].v;
      tr.s[i].a = -tr.s[i].a;
    }
  }

  // "coincident waypoints" was recorded above but is a warning, not a failure:
  // the geometry is still followable, one sample just carried no curvature.
  tr.ok = true;

  if (motion_log) {
    double build_ms = Brain.timer(msec) - t_build_start;
    printf("# path build: n=%d  len=%.1f in  t=%.2f s  dir=%d  cost=%.1f ms%s\n",
           tr.n, (double)tr.total_s, (double)tr.total_t, tr.dir, build_ms,
           tr.err ? "  WARN: " : "");
    if (tr.err) printf("#   %s\n", tr.err);
    // 20 ms of blocking generation mid-auton is worth knowing about, and it
    // essentially only happens when path_resolution_in has been set far too
    // small.
    if (build_ms > 20) printf("# WARNING: path build took %.1f ms -- resolution too fine?\n", build_ms);
  }
  return tr;
}

// ============================================================================
// Lookup
// ============================================================================

Sample at(const Trajectory& tr, double t, int& cursor) {
  if (tr.n <= 0) { Sample z = {}; return z; }
  if (t <= 0) { cursor = 0; return tr.s[0]; }
  if (t >= tr.total_t) { cursor = tr.n - 1; return tr.s[tr.n - 1]; }

  // The follower calls this every tick with a monotonically increasing t, so
  // walking forward from the last answer is O(1) amortized over the whole path.
  // Clamped into range first in case a caller seeds a stale cursor.
  if (cursor < 0 || cursor >= tr.n - 1) cursor = 0;
  while (cursor > 0 && tr.s[cursor].t > t) cursor--;
  while (cursor + 1 < tr.n - 1 && tr.s[cursor + 1].t <= t) cursor++;

  const Sample& a = tr.s[cursor];
  const Sample& b = tr.s[cursor + 1];
  double span = b.t - a.t;
  double f = (span > 1e-6) ? (t - a.t) / span : 0.0;

  Sample r;
  r.x = (float)(a.x + f * (b.x - a.x));
  r.y = (float)(a.y + f * (b.y - a.y));
  r.theta = (float)(a.theta + f * wrapPi(b.theta - a.theta));  // wrapped, as above
  r.k = (float)(a.k + f * (b.k - a.k));
  r.v = (float)(a.v + f * (b.v - a.v));
  r.w = (float)(a.w + f * (b.w - a.w));
  r.a = (float)(a.a + f * (b.a - a.a));
  r.t = (float)t;
  return r;
}

double crossTrack(const Trajectory& tr, double px, double py, int cursor, int window) {
  if (tr.n <= 0) return 0;
  int lo = cursor - window; if (lo < 0) lo = 0;
  int hi = cursor + window; if (hi > tr.n - 1) hi = tr.n - 1;

  double best = 1e18;
  // Distance to each SEGMENT, not each sample: at 1 inch spacing, nearest-sample
  // distance alone would floor the reported error at up to half an inch on a
  // robot that is perfectly on the line.
  for (int i = lo; i < hi; i++) {
    double ax = tr.s[i].x,   ay = tr.s[i].y;
    double bx = tr.s[i+1].x, by = tr.s[i+1].y;
    double dx = bx - ax,     dy = by - ay;
    double len2 = dx*dx + dy*dy;
    double f = 0;
    if (len2 > 1e-9) {
      f = ((px - ax)*dx + (py - ay)*dy) / len2;
      if (f < 0) f = 0;
      if (f > 1) f = 1;
    }
    double d = hypot(px - (ax + f*dx), py - (ay + f*dy));
    if (d < best) best = d;
  }
  if (best > 1e17) best = hypot(px - tr.s[lo].x, py - tr.s[lo].y);
  return best;
}

void print(const Trajectory& tr) {
  printf("# trajectory n=%d ok=%d err=%s len=%.2f t=%.3f dir=%d\n",
         tr.n, (int)tr.ok, tr.err ? tr.err : "-",
         (double)tr.total_s, (double)tr.total_t, tr.dir);
  // theta is printed in BOTH frames: math for checking this file's arithmetic,
  // compass for checking it against a heading you can read off the brain.
  printf("i,t,x,y,theta_math,theta_compass,k,v,w,a\n");
  for (int i = 0; i < tr.n; i++) {
    const Sample& s = tr.s[i];
    printf("%d,%.4f,%.3f,%.3f,%.4f,%.2f,%.5f,%.3f,%.4f,%.3f\n",
           i, (double)s.t, (double)s.x, (double)s.y, (double)s.theta,
           mathToCompass(s.theta), (double)s.k, (double)s.v, (double)s.w, (double)s.a);
    // The console is not fast enough to swallow 512 lines back to back; without
    // a breather the tail of a long path is dropped.
    if ((i & 15) == 15) wait(20, msec);
  }
}

}  // namespace path
