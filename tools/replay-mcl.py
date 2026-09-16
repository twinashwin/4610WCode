#!/usr/bin/env python3
"""Re-run a logged MCL run on a laptop, with different numbers in it.

    python3 tools/replay-mcl.py MCL00007.CSV --verify
    python3 tools/replay-mcl.py MCL00007.CSV --set mcl_sigma_in=1.6
    python3 tools/replay-mcl.py MCL00007.CSV --odom
    python3 tools/replay-mcl.py MCL00007.CSV --sweep mcl_gain=0.1,0.2,0.4,0.8

The capture comes from motion/replay.cpp -- turn on `mcl_replay_log` in
config/tuning.cpp, run a skills routine with MCL enabled, pull the card. The
file carries its own parameter block, so this script needs nothing but the file.

No dependencies. Plain Python, no numpy, because the machine that needs to run
this is whatever laptop is at the competition. matplotlib is used if it happens
to be installed and skipped if it is not.


WHY THIS EXISTS
---------------
`mcl_log` prints what the filter decided. That tells you the estimate wandered;
it cannot tell you what the filter would have done with mcl_sigma_in at 1.6,
because the evidence has already been reduced to an answer. This reads the
INPUTS back -- the odometry delta, the heading, and the four wall sensors raw
and ungated -- and runs the filter again, as many times as you like, at
whatever parameters you like, against the run that actually went wrong.


VERIFY FIRST, ALWAYS
--------------------
An offline port of a filter is worth exactly as much as your confidence that it
still matches the firmware, and that confidence decays every time somebody edits
mcl.cpp. So the capture also records what the firmware's own filter produced from
each update, plus the RNG state at the top of every update.

    --verify

replays with the logged parameters, forces the RNG to the logged state each
update, feeds the filter the logged pose, and checks the result against the
logged estimate. That configuration has exactly one correct answer, and if this
script does not produce it then this script is wrong and nothing else it prints
means anything. Run it before you believe a sweep.

(The check is a tolerance, not bit equality: exp/cos/acos may differ in the last
ulp between the ARM libm and CPython's. Anything above ~1e-3 in is a real
divergence, not rounding.)


WHAT A COUNTERFACTUAL REPLAY CAN AND CANNOT TELL YOU
----------------------------------------------------
Changing a parameter and re-running is an OPEN-LOOP counterfactual. The robot's
real trajectory was shaped by the corrections it really made, so a filter with a
different gain would, on the real field, have produced a slightly different path
and therefore slightly different sensor readings. This replay cannot know that:
it feeds the new filter the old run's odometry and the old run's beams.

That approximation is good where the corrections are small compared to the
motion -- which, at the shipped mcl_max_step_in of 0.5 in per update, is most of
a run. It is worst exactly where you care most: a big divergence, corrected
hard. Treat a sweep as "which settings would have seen this evidence better",
not as "where the robot would have ended up".

What it is unambiguously good for:
  - did the gates throw away beams that were fine (--beams)
  - would a wider sigma have stopped the cloud collapsing (--sweep)
  - was the wandering estimate a filter problem or an odometry problem (--odom)
"""

import argparse
import math
import sys

# ============================================================================
# The capture file
# ============================================================================

WS_NAMES = ["front", "right", "back", "left"]


class Seed(object):
    """A '#seed' line: the cloud was scattered here, this wide, from this RNG."""

    def __init__(self, x, y, spread, rng, why):
        self.x, self.y, self.spread, self.rng, self.why = x, y, spread, rng, why


class Row(object):
    """One filter update, as the firmware saw it and as the firmware left it."""

    __slots__ = ("t_ms", "dt_s", "mdx", "mdy", "px", "py", "h", "omega",
                 "det", "dist", "vert_deg", "horiz_deg", "left_deg",
                 "right_deg", "imu_deg", "est_x", "est_y", "neff", "beams",
                 "fix_dx", "fix_dy", "rng", "event")


EVENT_NAMES = {0: "update", 1: "no-beams", 2: "pose-jump", 3: "lost-cloud",
               4: "weight-collapse"}


class Capture(object):
    def __init__(self):
        self.params = {}
        self.sensors = []      # (index, name, off_x, off_y, angle_offset_deg)
        self.events = []       # Seed and Row objects, in file order
        self.run = ""
        self.battery = None

    @property
    def rows(self):
        return [e for e in self.events if isinstance(e, Row)]


def _row(cols, line):
    f = line.split(",")
    if len(f) != len(cols):
        raise ValueError("bad row width")
    g = dict(zip(cols, f))
    r = Row()
    r.t_ms = float(g["t_ms"])
    r.dt_s = float(g["dt_s"])
    r.mdx = float(g["mdx"])
    r.mdy = float(g["mdy"])
    r.px = float(g["px"])
    r.py = float(g["py"])
    r.h = float(g["h"])
    r.omega = float(g["omega"])
    r.det = [int(g["det%d" % i]) for i in range(4)]
    r.dist = [float(g["d%d" % i]) for i in range(4)]
    r.vert_deg = float(g["vert_deg"])
    r.horiz_deg = float(g["horiz_deg"])
    r.left_deg = float(g["left_deg"])
    r.right_deg = float(g["right_deg"])
    r.imu_deg = float(g["imu_deg"])
    r.est_x = float(g["est_x"])
    r.est_y = float(g["est_y"])
    r.neff = float(g["neff"])
    r.beams = int(g["beams"])
    r.fix_dx = float(g["fix_dx"])
    r.fix_dy = float(g["fix_dy"])
    r.rng = int(g["rng"])
    r.event = int(g["event"])
    return r


def load(path):
    """Read a capture. A malformed final row is dropped, not fatal: the
    program is usually stopped before the last buffer reaches the card."""
    cap = Capture()
    cols = None
    dropped = 0
    sensors = {}
    with open(path, "r") as fh:
        lines = fh.readlines()
    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        try:
            if line.startswith("#p "):
                _, name, value = line.split(None, 2)
                cap.params[name] = float(value)
            elif line.startswith("#sensor "):
                # Keyed by index, not appended: a capture that was reopened
                # mid-session (MCL disabled and re-enabled) carries a second
                # copy of the whole header block, and four sensors must not
                # become eight.
                f = line.split()
                sensors[int(f[1])] = (int(f[1]), f[2], float(f[3]),
                                      float(f[4]), float(f[5]))
            elif line.startswith("#seed "):
                f = line.split(None, 5)
                cap.events.append(Seed(float(f[1]), float(f[2]), float(f[3]),
                                       int(f[4]), f[5] if len(f) > 5 else ""))
            elif line.startswith("#run "):
                cap.run = line[5:]
            elif line.startswith("#battery "):
                cap.battery = float(line.split()[1])
            elif line.startswith("#"):
                pass
            elif cols is None or line.startswith("t_ms,"):
                # The second condition catches the repeated header of a
                # reopened capture, which would otherwise be parsed as a data
                # row and reported as corruption.
                cols = line.split(",")
            else:
                cap.events.append(_row(cols, line))
        except (ValueError, KeyError, IndexError):
            dropped += 1
    if cols is None:
        raise SystemExit("%s: no CSV header -- not an MCL capture?" % path)
    cap.sensors = [sensors[i] for i in sorted(sensors)]
    if not cap.sensors:
        raise SystemExit("%s: no #sensor lines -- capture is incomplete" % path)
    if dropped:
        print("# note: dropped %d unparseable line(s) "
              "(a truncated last row is normal)" % dropped)
    return cap


# ============================================================================
# The port of motion/mcl.cpp
#
# Line for line where it matters. If you change mcl.cpp, change this, and prove
# it with --verify.
# ============================================================================

MCL_MAX_PARTICLES = 300      # config/tuning.h
U32 = 0xFFFFFFFF


class Rng(object):
    """xorshift32, in 32-bit arithmetic Python does not do for you."""

    def __init__(self, state=0x4610C0DE):
        self.state = state & U32

    def u32(self):
        x = self.state
        x ^= (x << 13) & U32
        x ^= x >> 17
        x ^= (x << 5) & U32
        self.state = x & U32
        return self.state

    def frand(self):
        return self.u32() * (1.0 / 4294967296.0)

    def grand(self):
        """Irwin-Hall: 12 uniforms minus 6. Same draw count as the firmware,
        which is what keeps the two in step when --verify forces the state."""
        s = 0.0
        for _ in range(12):
            s += self.frand()
        return s - 6.0


def cast_ray_to_wall(sx, sy, dx, dy, half):
    """motion/field-model.cpp. Returns (wall, t, approach, along) or None."""
    wall_nx = (0.0, 1.0, 0.0, -1.0)
    wall_ny = (1.0, 0.0, -1.0, 0.0)
    best = None
    for w in range(4):
        approach = dx * wall_nx[w] + dy * wall_ny[w]
        if approach <= 1e-6:
            continue
        gap = half - (sx * wall_nx[w] + sy * wall_ny[w])
        if gap <= 0:
            continue
        t = gap / approach
        if best is not None and t >= best[1]:
            continue
        best = (w, t, approach)
    if best is None:
        return None
    w, t, approach = best
    along = (sy + t * dy) if wall_nx[w] != 0 else (sx + t * dx)
    return (w, t, approach, along)


class Mcl(object):
    """The filter. `p` is the parameter dict; `sensors` the mounting table."""

    def __init__(self, p, sensors, rng):
        self.p = p
        self.sensors = sensors
        self.rng = rng
        self.n = int(max(1, min(MCL_MAX_PARTICLES, round(p["mcl_particles"]))))
        self.px = [0.0] * self.n
        self.py = [0.0] * self.n
        self.pw = [0.0] * self.n
        self.est_x = 0.0
        self.est_y = 0.0
        self.neff = 0.0
        self.beams = 0
        self.bad_updates = 0
        # The replay's own pose. In --verify this is overwritten with the
        # logged pose every update; in a counterfactual it is the filter's own
        # running answer, which is the whole point.
        self.pose_x = 0.0
        self.pose_y = 0.0
        # Per-update diagnostics the caller reads back.
        self.rejects = {}

    def seed(self, x, y, spread):
        for i in range(self.n):
            self.px[i] = x + spread * self.rng.grand()
            self.py[i] = y + spread * self.rng.grand()
            self.pw[i] = 1.0 / self.n
        self.est_x = x
        self.est_y = y
        self.neff = float(self.n)
        self.beams = 0
        self.bad_updates = 0
        self.pose_x = x
        self.pose_y = y

    # -- one update, mirroring updateOnce() --------------------------------
    def update(self, row, use_logged_pose):
        p = self.p
        n = self.n
        self.rejects = {}

        cur_x = row.px if use_logged_pose else self.pose_x
        cur_y = row.py if use_logged_pose else self.pose_y

        mdx, mdy = row.mdx, row.mdy
        dist = math.sqrt(mdx * mdx + mdy * mdy)
        if dist > p["mcl_reseed_jump_in"]:
            self.seed(cur_x, cur_y, p["mcl_seed_spread_in"])
            self.pose_x, self.pose_y = cur_x, cur_y
            return 2, 0.0, 0.0

        rot = abs(row.omega) * row.dt_s
        noise = (p["mcl_noise_floor_in"] + p["mcl_noise_per_in"] * dist +
                 p["mcl_noise_per_deg"] * rot)
        for i in range(n):
            self.px[i] += mdx + noise * self.rng.grand()
            self.py[i] += mdy + noise * self.rng.grand()

        # ---- gates ----
        h = row.h
        th = math.radians(h)
        cos_th, sin_th = math.cos(th), math.sin(th)
        acc = []      # (off_x, off_y, dir_x, dir_y, meas_perp, inv_2sig2)
        for s_idx, _name, off_x0, off_y0, ang in self.sensors:
            off_x = off_x0 * cos_th + off_y0 * sin_th
            off_y = -off_x0 * sin_th + off_y0 * cos_th
            beam = math.radians(h + ang)
            dir_x, dir_y = math.sin(beam), math.cos(beam)

            if not row.det[s_idx]:
                self.rejects[s_idx] = "no-detect"
                continue
            r = row.dist[s_idx]
            if r <= 0 or r > p["mcl_max_range_in"]:
                self.rejects[s_idx] = "range"
                continue

            ref = cast_ray_to_wall(cur_x + off_x, cur_y + off_y, dir_x, dir_y,
                                   p["field_half_size"])
            if ref is None:
                self.rejects[s_idx] = "no-wall"
                continue
            _w, ref_t, ref_approach, ref_along = ref
            approach = min(ref_approach, 1.0)
            incidence_deg = math.degrees(math.acos(approach))
            if incidence_deg > p["mcl_max_incidence_deg"]:
                self.rejects[s_idx] = "incidence"
                continue
            if abs(ref_along) > p["field_half_size"] - p["mcl_corner_margin_in"]:
                self.rejects[s_idx] = "corner"
                continue

            effective_deg = max(0.0,
                                incidence_deg - p["wall_reset_cone_half_angle_deg"])
            meas_perp = r * math.cos(math.radians(effective_deg))

            expected_perp = ref_t * ref_approach
            d = meas_perp - expected_perp
            if d < -p["mcl_gate_short_in"]:
                self.rejects[s_idx] = "short"
                continue
            if d > p["mcl_gate_long_in"]:
                self.rejects[s_idx] = "long"
                continue

            sigma = p["mcl_sigma_in"] + p["mcl_sigma_slope"] * meas_perp
            acc.append((off_x, off_y, dir_x, dir_y, meas_perp,
                        1.0 / (2.0 * sigma * sigma)))
        self.beams = len(acc)

        if not acc:
            self.est_x, self.est_y = cur_x, cur_y
            self.pose_x, self.pose_y = cur_x, cur_y
            return 1, 0.0, 0.0

        # ---- weighting ----
        floor = p["mcl_outlier_floor"]
        half = p["field_half_size"]
        mean_w = 0.0
        for i in range(n):
            w = 1.0
            xi, yi = self.px[i], self.py[i]
            for (ox, oy, dx, dy, meas, inv2s2) in acc:
                hit = cast_ray_to_wall(xi + ox, yi + oy, dx, dy, half)
                if hit is None:
                    w *= floor
                    continue
                e = meas - hit[1] * hit[2]
                w *= (1.0 - floor) * math.exp(-e * e * inv2s2) + floor
            self.pw[i] *= w
            mean_w += w
        mean_w /= n

        floor_all = floor ** len(acc)
        if mean_w < 2.0 * floor_all:
            self.bad_updates += 1
            if self.bad_updates >= p["mcl_bad_updates_reseed"]:
                self.seed(cur_x, cur_y, p["mcl_inject_spread_in"])
                self.pose_x, self.pose_y = cur_x, cur_y
                return 3, 0.0, 0.0
        else:
            self.bad_updates = 0

        total = sum(self.pw)
        if total < 1e-300:
            self.seed(cur_x, cur_y, p["mcl_inject_spread_in"])
            self.pose_x, self.pose_y = cur_x, cur_y
            return 4, 0.0, 0.0
        inv = 1.0 / total
        for i in range(n):
            self.pw[i] *= inv

        # ---- estimate ----
        ex = ey = sq = 0.0
        for i in range(n):
            ex += self.pw[i] * self.px[i]
            ey += self.pw[i] * self.py[i]
            sq += self.pw[i] * self.pw[i]
        self.est_x, self.est_y = ex, ey
        self.neff = 1.0 / sq

        # ---- low-variance resample ----
        if self.neff < p["mcl_resample_neff_frac"] * n:
            step = 1.0 / n
            u = self.rng.frand() * step
            c = self.pw[0]
            j = 0
            nx = [0.0] * n
            ny = [0.0] * n
            for i in range(n):
                while u > c and j < n - 1:
                    j += 1
                    c += self.pw[j]
                nx[i] = self.px[j]
                ny[i] = self.py[j]
                u += step
            for i in range(n):
                self.px[i] = nx[i]
                self.py[i] = ny[i]
                self.pw[i] = step
            inject = int(p["mcl_inject_frac"] * n + 0.5)
            for i in range(inject):
                self.px[i] = self.est_x + p["mcl_inject_spread_in"] * self.rng.grand()
                self.py[i] = self.est_y + p["mcl_inject_spread_in"] * self.rng.grand()

        # ---- correction ----
        fix_dx = fix_dy = 0.0
        gain = p["mcl_gain"]
        if gain > 0:
            cap = p["mcl_max_step_in"]
            cx = max(-cap, min(cap, gain * (self.est_x - cur_x)))
            cy = max(-cap, min(cap, gain * (self.est_y - cur_y)))
            if abs(cx) > 0.01 or abs(cy) > 0.01:
                fix_dx, fix_dy = cx, cy

        # The replay's pose advances by the logged motion plus its own
        # correction. No ledger is needed here: the logged delta already has
        # the FIRMWARE's corrections removed, and the replay's corrections were
        # never in it. That bookkeeping is the hardest part of mcl.cpp and it
        # simply does not arise offline.
        self.pose_x = cur_x + fix_dx
        self.pose_y = cur_y + fix_dy
        return 0, fix_dx, fix_dy


# ============================================================================
# Running a capture through the port
# ============================================================================

def replay(cap, params, verify=False, force_rng=False):
    """Returns (results, mismatches). results is a list of dicts, one per row."""
    rng = Rng()
    f = Mcl(params, cap.sensors, rng)
    seeded = False
    out = []
    mismatch = []

    for ev in cap.events:
        if isinstance(ev, Seed):
            # The firmware's own seeds. Replayed only for the FIRST one (which
            # establishes where the cloud started); later ones are consequences
            # of firmware decisions this replay is re-deciding for itself.
            if not seeded:
                if force_rng:
                    rng.state = ev.rng & U32
                f.seed(ev.x, ev.y, ev.spread)
                seeded = True
            continue

        if not seeded:
            # A capture whose first seed line was lost: start from the logged
            # pose rather than refusing to run.
            f.seed(ev.px, ev.py, params["mcl_seed_spread_in"])
            seeded = True

        if force_rng:
            rng.state = ev.rng & U32
        event, fix_dx, fix_dy = f.update(ev, use_logged_pose=verify)
        out.append({
            "t": ev.t_ms, "row": ev,
            "est_x": f.est_x, "est_y": f.est_y, "neff": f.neff,
            "beams": f.beams, "event": event,
            "fix_dx": fix_dx, "fix_dy": fix_dy,
            "pose_x": f.pose_x, "pose_y": f.pose_y,
            "rejects": dict(f.rejects),
        })
        if verify:
            de = math.hypot(f.est_x - ev.est_x, f.est_y - ev.est_y)
            if de > 1e-3 or event != ev.event or f.beams != ev.beams:
                mismatch.append((ev.t_ms, de, event, ev.event, f.beams,
                                 ev.beams))
    return out, mismatch


# ============================================================================
# Odometry re-integration
# ============================================================================

def integrate_odom(cap):
    """Re-derive the pose from the tracking wheels alone, at capture rate.

    Ports trackXYOdomWheel() from motion/odometry.cpp. NOT an exact
    reproduction: the robot integrates at motion_tick_msec (~10 ms) and this
    capture samples at mcl_update_msec (~40 ms), so every arc is approximated
    with a quarter as many chords. Expect agreement to a fraction of an inch on
    straights and visible disagreement through fast turns.

    What it is for: a tracking wheel with the wrong diameter, or one that is
    slipping, shows up as a SYSTEMATIC and GROWING gap on the straights, which
    survives the coarseness easily. Use it to answer "was the estimate wandering
    because the filter was wrong, or because the odometry underneath it was".
    """
    p = cap.params
    rows = cap.rows
    if not rows:
        return []
    hd = p["horizontal_tracker_diameter"]
    vd = p["vertical_tracker_diameter"]
    hc = p["horizontal_tracker_dist_from_center"]
    vc = p["vertical_tracker_dist_from_center"]
    eps = p.get("odom_heading_epsilon_rad", 1e-9)
    mind = p.get("odom_min_delta_in", 1e-9)

    x, y = rows[0].px, rows[0].py
    prev_h = math.radians(rows[0].h)
    prev_horiz = rows[0].horiz_deg
    prev_vert = rows[0].vert_deg
    out = [(rows[0].t_ms, x, y)]

    for r in rows[1:]:
        h = math.radians(r.h)
        dh = h - prev_h
        d_horiz = (r.horiz_deg - prev_horiz) * hd * math.pi / 360.0
        d_vert = (r.vert_deg - prev_vert) * vd * math.pi / 360.0

        if abs(dh) < eps:
            lx, ly = d_horiz, d_vert
        else:
            k = 2.0 * math.sin(dh / 2.0)
            lx = k * ((d_horiz / dh) + hc)
            ly = k * ((d_vert / dh) + vc)

        ang = 0.0 if (abs(lx) < mind and abs(ly) < mind) else math.atan2(ly, lx)
        rad = math.hypot(lx, ly)
        polar = ang - h + dh / 2.0
        x += rad * math.cos(polar)
        y += rad * math.sin(polar)

        out.append((r.t_ms, x, y))
        prev_h, prev_horiz, prev_vert = h, r.horiz_deg, r.vert_deg
    return out


# ============================================================================
# Reports
# ============================================================================

def summarize(cap, results, label):
    if not results:
        print("%-22s no updates" % label)
        return
    corr = [math.hypot(r["fix_dx"], r["fix_dy"]) for r in results]
    beams = [r["beams"] for r in results]
    neff = [r["neff"] for r in results]
    reseeds = sum(1 for r in results if r["event"] in (2, 3, 4))
    blind = sum(1 for r in results if r["event"] == 1)
    n = float(len(results))

    print("%-22s  updates %4d | beams %.2f avg, %d blind | neff %.0f avg, "
          "%.0f min | corr %.3f in avg, %.2f total | reseeds %d"
          % (label, len(results), sum(beams) / n, blind, sum(neff) / n,
             min(neff), sum(corr) / n, sum(corr), reseeds))


def report_beams(cap, results):
    """Which gate is eating the beams, per sensor.

    The most actionable table in this script. A sensor whose readings are
    nearly all rejected is contributing nothing to localization, and the reason
    says whether that is a tuning problem (incidence, corner, range: the beam is
    geometrically unusable and the gates are right) or a mounting or hardware
    problem (no-detect, short: the sensor is looking at something that is not
    the wall).
    """
    names = {i: n for (i, n, _x, _y, _a) in cap.sensors}
    order = ["accepted", "no-detect", "range", "no-wall", "incidence",
             "corner", "short", "long"]
    tally = {i: {k: 0 for k in order} for i in names}

    for r in results:
        for i in range(4):
            # A sensor that is not in the reject table survived every gate,
            # which is exactly what "accepted" means -- update() records a
            # reason for every beam it dropped and nothing else.
            tally[i][r["rejects"].get(i, "accepted")] += 1

    print("\n# beam accounting -- where each sensor's readings went")
    print("# %-7s %7s" % ("sensor", "total") +
          "".join("%11s" % k for k in order))
    for i in sorted(names):
        total = sum(tally[i].values())
        pct = lambda k: (100.0 * tally[i][k] / total) if total else 0.0
        print("  %-7s %7d" % (names[i], total) +
              "".join("%10.1f%%" % pct(k) for k in order))


def report_verify(cap, mismatches, results):
    print("\n# --verify: replay against the firmware's own answers")
    if not results:
        print("  nothing to check -- the capture has no update rows")
        return 1
    if not mismatches:
        print("  PASS -- %d updates, every estimate, beam count and event "
              "reproduced" % len(results))
        return 0
    worst = max(m[1] for m in mismatches)
    print("  *** FAIL *** %d of %d updates disagree, worst %.4f in"
          % (len(mismatches), len(results), worst))
    print("  The port in this file no longer matches motion/mcl.cpp. Fix that")
    print("  before trusting anything else this script prints.")
    print("  %-10s %10s  %-16s %-12s" % ("t_ms", "d_est(in)", "event r/f",
                                         "beams r/f"))
    for (t, de, ev_r, ev_f, b_r, b_f) in mismatches[:12]:
        print("  %-10.0f %10.4f  %-16s %-12s"
              % (t, de, "%s/%s" % (EVENT_NAMES.get(ev_r, ev_r),
                                   EVENT_NAMES.get(ev_f, ev_f)),
                 "%d/%d" % (b_r, b_f)))
    if len(mismatches) > 12:
        print("  ... %d more" % (len(mismatches) - 12))
    return 1


def report_odom(cap, results):
    odom = integrate_odom(cap)
    if len(odom) < 2:
        print("\n# --odom: not enough rows")
        return
    rows = cap.rows
    print("\n# --odom: tracking wheels re-integrated offline vs the pose the "
          "robot believed")
    print("#   capture rate %.0f ms vs odometry rate %.0f ms -- see the note in"
          % (cap.params.get("mcl_update_msec", 0.0),
             cap.params.get("motion_tick_msec", 0.0)))
    print("#   integrate_odom(). A growing gap on the straights is the real "
          "signal here.")
    gaps = [math.hypot(ox - r.px, oy - r.py)
            for (_t, ox, oy), r in zip(odom, rows)]
    print("  final wheels-only  (%.2f, %.2f)" % (odom[-1][1], odom[-1][2]))
    print("  final robot pose   (%.2f, %.2f)" % (rows[-1].px, rows[-1].py))
    print("  gap: %.2f in final, %.2f in worst" % (gaps[-1], max(gaps)))
    print("  (that gap IS the total correction the wall resets and MCL applied)")


def maybe_plot(cap, runs, odom, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("\n# (matplotlib not installed -- skipping the plot)")
        return
    fig, ax = plt.subplots(figsize=(7, 7))
    half = cap.params["field_half_size"]
    ax.add_patch(plt.Rectangle((-half, -half), 2 * half, 2 * half, fill=False,
                               lw=1.5, color="0.4"))
    rows = cap.rows
    ax.plot([r.px for r in rows], [r.py for r in rows], lw=2, color="k",
            label="robot pose (as flown)")
    if odom:
        ax.plot([o[1] for o in odom], [o[2] for o in odom], lw=1, ls="--",
                color="0.5", label="wheels only")
    for label, results in runs:
        ax.plot([r["est_x"] for r in results], [r["est_y"] for r in results],
                lw=1.2, label=label)
    ax.set_aspect("equal")
    ax.set_xlabel("x (in)")
    ax.set_ylabel("y (in)")
    ax.legend(fontsize=8)
    ax.set_title(path)
    out = path.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=130, bbox_inches="tight")
    print("\n# plot written to %s" % out)


# ============================================================================
# main
# ============================================================================

def parse_overrides(pairs):
    out = {}
    for item in pairs:
        if "=" not in item:
            raise SystemExit("--set wants name=value, got %r" % item)
        k, v = item.split("=", 1)
        out[k.strip()] = float(v)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", help="an MCLnnnnn.CSV from the SD card")
    ap.add_argument("--verify", action="store_true",
                    help="check this port against the firmware's own answers "
                         "-- run this first, and after any edit to mcl.cpp")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="override a parameter for the replay (repeatable)")
    ap.add_argument("--sweep", metavar="NAME=V1,V2,...",
                    help="replay once per value and print the summaries "
                         "side by side")
    ap.add_argument("--beams", action="store_true",
                    help="per-sensor table of which gate rejected what")
    ap.add_argument("--odom", action="store_true",
                    help="re-integrate the tracking wheels and compare")
    ap.add_argument("--plot", action="store_true",
                    help="write a PNG beside the capture (needs matplotlib)")
    args = ap.parse_args(argv)

    cap = load(args.capture)
    rows = cap.rows
    print("# %s" % args.capture)
    print("# run=%s battery=%s updates=%d seeds=%d span=%.1f s"
          % (cap.run or "?",
             ("%.2f V" % cap.battery) if cap.battery else "?",
             len(rows),
             sum(1 for e in cap.events if isinstance(e, Seed)),
             (rows[-1].t_ms - rows[0].t_ms) / 1000.0 if len(rows) > 1 else 0.0))

    if args.verify:
        results, mismatches = replay(cap, dict(cap.params), verify=True,
                                     force_rng=True)
        rc = report_verify(cap, mismatches, results)
        if args.beams:
            report_beams(cap, results)
        return rc

    base = dict(cap.params)
    over = parse_overrides(args.set)
    unknown = [k for k in over if k not in base]
    if unknown:
        print("# note: %s not in the capture's parameter block -- adding them"
              % ", ".join(unknown))
    base.update(over)

    runs = []
    print("\n# replay summaries")
    if args.sweep:
        name, values = args.sweep.split("=", 1)
        name = name.strip()
        for v in [float(x) for x in values.split(",")]:
            p = dict(base)
            p[name] = v
            results, _ = replay(cap, p)
            label = "%s=%g" % (name, v)
            summarize(cap, results, label)
            runs.append((label, results))
    else:
        results, _ = replay(cap, base)
        label = "as logged" if not over else "overridden"
        summarize(cap, results, label)
        runs.append((label, results))

    print("\n# 'corr total' is the sum of every correction the filter would "
          "have applied.")
    print("# Less is not better and more is not better -- it is the size of "
          "the argument the")
    print("# filter had with odometry. Read it next to the beam table and the "
          "neff minimum.")

    if args.beams:
        report_beams(cap, runs[-1][1])
    if args.odom:
        report_odom(cap, runs[-1][1])
    if args.plot:
        maybe_plot(cap, runs, integrate_odom(cap) if args.odom else None,
                   args.capture)
    return 0


if __name__ == "__main__":
    sys.exit(main())
