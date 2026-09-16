#!/usr/bin/env python3
"""Re-fit a drivetrain characterization from the samples, on a laptop.

    python3 tools/fit-sysid.py SYSID007.CSV --verify
    python3 tools/fit-sysid.py SYSID007.CSV --bins
    python3 tools/fit-sysid.py SYSID007.CSV --vmax 30
    python3 tools/fit-sysid.py SYSID007.CSV --per-test
    python3 tools/fit-sysid.py SYSID007.CSV --plot

The capture comes from tuner::characterize() with `sysid_sd_capture` on (it is
on by default). Run Routine::TuneSysId, pull the card.

No dependencies. Plain Python, no numpy. matplotlib is used if it is installed
and skipped if it is not.


WHY THIS EXISTS
---------------
The on-brain Regression in tuner/sysid.cpp keeps nine running sums and throws
every sample away as soon as it has been added to them. That is the right design
for a V5 that also has to hold a trajectory buffer -- and it means the fit can
be computed exactly once, from the data, in the order it arrived, with the gates
that were in force at the time.

Every question that occurs to you AFTER reading the printout needs the samples
back:

    the r2 is 0.91, is that the geared-up middle motors or one bad test?
        --per-test. A single test that fits badly on its own while the others
        are clean is a test that misbehaved, not a drivetrain that is nonlinear.

    what is kV below the knee?
        --vmax 30. The whole point of the knee warning characterize() prints is
        that a single line through a kinked curve is wrong at both ends; the fix
        is to fit only the range you will actually drive in, and you cannot do
        that without the samples.

    how much data did the gates throw away, and was it right to?
        --rejects. The capture records rejected samples too, with the gate that
        rejected them.

Two minutes of field time and a specific battery went into that capture. It
should be able to answer more than one question.


VERIFY FIRST
------------
The capture records the brain's own fit on a `#fit` line. `--verify` re-fits the
accepted samples here and checks it lands on the same coefficients. It should
agree to about six digits -- the arithmetic is deliberately the same Cramer's
rule in the same order. If it does not, this script and tuner/sysid.cpp have
drifted apart and the numbers below are not the robot's.
"""

import argparse
import math
import sys


# ============================================================================
# The capture file
# ============================================================================

class Sample(object):
    __slots__ = ("test", "kind", "t_ms", "volts", "v_raw", "v_mid", "a_mid",
                 "batt", "used", "reason")


class Capture(object):
    def __init__(self):
        self.params = {}
        self.samples = []
        self.brain_fits = {}     # "linear"/"angular" -> dict or None
        self.abort = None


def load(path):
    cap = Capture()
    cols = None
    dropped = 0
    for raw in open(path, "r"):
        line = raw.strip()
        if not line:
            continue
        try:
            if line.startswith("#p "):
                _, name, value = line.split(None, 2)
                cap.params[name] = float(value)
            elif line.startswith("#fit "):
                f = line.split()
                which = f[1]
                if len(f) > 2 and f[2] == "FAILED":
                    cap.brain_fits[which] = None
                else:
                    d = {}
                    for i in range(2, len(f) - 1, 2):
                        d[f[i]] = float(f[i + 1])
                    cap.brain_fits[which] = d
            elif line.startswith("#abort "):
                cap.abort = line[7:]
            elif line.startswith("#"):
                pass
            elif cols is None:
                cols = line.split(",")
            else:
                f = line.split(",")
                if len(f) != len(cols):
                    raise ValueError
                g = dict(zip(cols, f))
                s = Sample()
                s.test = g["test"]
                s.kind = g["kind"]
                s.t_ms = float(g["t_ms"])
                s.volts = float(g["volts"])
                s.v_raw = float(g["v_raw"])
                s.v_mid = float(g["v_mid"])
                s.a_mid = float(g["a_mid"])
                s.batt = float(g["batt"])
                s.used = g["used"] == "1"
                s.reason = g["reason"]
                cap.samples.append(s)
        except (ValueError, KeyError, IndexError):
            dropped += 1
    if cols is None:
        raise SystemExit("%s: no CSV header -- not a sysid capture?" % path)
    if dropped:
        print("# note: dropped %d unparseable line(s) "
              "(a truncated last row is normal)" % dropped)
    return cap


# ============================================================================
# The fit
#
# V = kS*sgn(v) + kV*v + kA*a, by the same normal equations and the same
# Cramer's rule expansion as Regression::solve() in tuner/sysid.cpp. Written
# the same way ON PURPOSE: --verify is only meaningful if the two are supposed
# to produce identical numbers.
# ============================================================================

class Fit(object):
    def __init__(self):
        self.kS = self.kV = self.kA = 0.0
        self.r2 = 0.0
        self.rms_resid = 0.0
        self.samples = 0
        self.v_max = 0.0
        self.ok = False

    def __str__(self):
        if not self.ok:
            return "FAILED (n=%d)" % self.samples
        return ("kS=%.4f kV=%.5f kA=%.6f  r2=%.4f rms=%.3f V  n=%d  vmax=%.2f"
                % (self.kS, self.kV, self.kA, self.r2, self.rms_resid,
                   self.samples, self.v_max))


def solve(points):
    """points: iterable of (v, a, volts). Returns a Fit."""
    out = Fit()
    s11 = s12 = s13 = s22 = s23 = s33 = 0.0
    b1 = b2 = b3 = 0.0
    sy = syy = 0.0
    n = 0
    vmax = 0.0
    for (v, a, volts) in points:
        sig = (1.0 if v > 0 else 0.0) - (1.0 if v < 0 else 0.0)
        s11 += sig * sig
        s12 += sig * v
        s13 += sig * a
        s22 += v * v
        s23 += v * a
        s33 += a * a
        b1 += sig * volts
        b2 += v * volts
        b3 += a * volts
        sy += volts
        syy += volts * volts
        n += 1
        if abs(v) > vmax:
            vmax = abs(v)
    out.samples = n
    out.v_max = vmax
    if n < 20:
        return out

    det = (s11 * (s22 * s33 - s23 * s23)
           - s12 * (s12 * s33 - s23 * s13)
           + s13 * (s12 * s23 - s22 * s13))
    scale = abs(s11 * s22 * s33)
    # Same scaled singularity test as the firmware: the entries span orders of
    # magnitude, so an absolute epsilon means nothing. A near-zero determinant
    # almost always means the dynamic steps produced no acceleration.
    if scale < 1e-12 or abs(det) < 1e-9 * scale:
        return out

    out.kS = (b1 * (s22 * s33 - s23 * s23)
              - s12 * (b2 * s33 - s23 * b3)
              + s13 * (b2 * s23 - s22 * b3)) / det
    out.kV = (s11 * (b2 * s33 - b3 * s23)
              - b1 * (s12 * s33 - s13 * s23)
              + s13 * (s12 * b3 - b2 * s13)) / det
    out.kA = (s11 * (s22 * b3 - b2 * s23)
              - s12 * (s12 * b3 - b2 * s13)
              + b1 * (s12 * s23 - s22 * s13)) / det

    ss_res = (syy
              - 2.0 * (out.kS * b1 + out.kV * b2 + out.kA * b3)
              + out.kS * out.kS * s11 + out.kV * out.kV * s22
              + out.kA * out.kA * s33
              + 2.0 * (out.kS * out.kV * s12 + out.kS * out.kA * s13
                       + out.kV * out.kA * s23))
    if ss_res < 0:
        ss_res = 0.0
    ss_tot = syy - sy * sy / n
    out.r2 = (1.0 - ss_res / ss_tot) if ss_tot > 1e-9 else 0.0
    out.rms_resid = math.sqrt(ss_res / n)
    out.ok = True
    return out


def points_of(samples, kind, vmax=None, include_rejected=False):
    for s in samples:
        if s.kind != kind:
            continue
        if not s.used and not include_rejected:
            continue
        if s.reason == "warmup":
            continue     # v_mid/a_mid do not exist yet; they are written as 0
        if vmax is not None and abs(s.v_mid) > vmax:
            continue
        yield (s.v_mid, s.a_mid, s.volts)


# ============================================================================
# Reports
# ============================================================================

KINDS = [("linear", "lin", "in/s"), ("angular", "ang", "rad/s")]


def report_verify(cap):
    print("\n# --verify: this script's fit against the brain's own")
    rc = 0
    for (name, kind, _u) in KINDS:
        brain = cap.brain_fits.get(name, "missing")
        mine = solve(points_of(cap.samples, kind))
        if brain == "missing":
            print("  %-8s no #fit line in the capture -- skipped" % name)
            continue
        if brain is None:
            print("  %-8s brain reported FIT FAILED; here it %s"
                  % (name, "also fails" if not mine.ok else
                     "SUCCEEDS (n=%d) -- investigate" % mine.samples))
            continue
        if not mine.ok:
            print("  %-8s *** FAIL *** brain fitted, this did not (n=%d)"
                  % (name, mine.samples))
            rc = 1
            continue
        # Tolerances are per coefficient and tied to the PRECISION THE FILE
        # WAS WRITTEN AT (see captureFit in tuner/sysid.cpp), with an order of
        # magnitude of margin. A single shared epsilon would be either useless
        # for kS or unmeetable for kA -- they are three orders of magnitude
        # apart in size.
        tol = {"kS": 1e-5, "kV": 1e-6, "kA": 1e-8}
        deltas = [(k, abs(getattr(mine, k) - brain[k]) / tol[k])
                  for k in ("kS", "kV", "kA")]
        dn = mine.samples - int(brain["n"])
        worst_name, worst = max(deltas, key=lambda d: d[1])
        ok = worst <= 1.0 and dn == 0
        print("  %-8s %s  n %+d, worst %s off by %.2fx its tolerance"
              % (name, "PASS" if ok else "*** FAIL ***", dn, worst_name, worst))
        if not ok:
            print("           brain  kS=%.6f kV=%.7f kA=%.9f n=%d"
                  % (brain["kS"], brain["kV"], brain["kA"], int(brain["n"])))
            print("           here   kS=%.6f kV=%.7f kA=%.9f n=%d"
                  % (mine.kS, mine.kV, mine.kA, mine.samples))
            rc = 1
    if rc:
        print("  This script and tuner/sysid.cpp disagree. One of them has")
        print("  been edited without the other; fix that before believing")
        print("  anything below.")
    return rc


def report_rejects(cap):
    print("\n# what the gates did, per test")
    tests = []
    for s in cap.samples:
        if s.test not in tests:
            tests.append(s.test)
    reasons = ["ok", "warmup", "settle", "slow", "sat"]
    print("# %-9s %7s" % ("test", "total") +
          "".join("%9s" % r for r in reasons))
    for t in tests:
        rows = [s for s in cap.samples if s.test == t]
        total = len(rows)
        counts = {r: sum(1 for s in rows if s.reason == r) for r in reasons}
        other = total - sum(counts.values())
        print("  %-9s %7d" % (t, total) +
              "".join("%8.1f%%" % (100.0 * counts[r] / total) for r in reasons)
              + (("   +%d other" % other) if other else ""))
    print("#   warmup  the +/-3 tick ring had not filled yet -- unavoidable, ~6 per test")
    print("#   settle  the voltage ramp had not been steady 250 ms -- quasistatic only")
    print("#   slow    |v| below the threshold, so sgn(v) means nothing")
    print("#   sat     the command was within 0.5 V of the battery: the motor")
    print("#           was saturated and the voltage axis stopped describing it")
    print("# A test that is mostly 'sat' ran on a tired battery. A quasistatic")
    print("# test that is mostly 'settle' had its ramp rate set too high.")


def report_per_test(cap):
    print("\n# each sub-test fitted on its own")
    print("# A single test that fits badly while its siblings are clean is a")
    print("# test that misbehaved -- a wheel off the tiles, a wall abort. That")
    print("# is a different problem from a drivetrain the model cannot describe,")
    print("# and the combined r2 cannot tell them apart.")
    tests = []
    for s in cap.samples:
        if s.test not in tests:
            tests.append(s.test)
    for t in tests:
        rows = [s for s in cap.samples if s.test == t]
        kind = rows[0].kind
        f = solve(points_of(rows, kind))
        print("  %-9s %-4s %s" % (t, kind, f))
    print("# NOTE a single quasistatic test cannot identify kA (its acceleration")
    print("# is near zero by construction) and a single dynamic test barely")
    print("# constrains kS. Read these for r2 and for outliers, not for gains --")
    print("# the combined fit is the one to paste.")


def report_bins(cap, width):
    """The knee diagnostic, off the samples rather than off running sums.

    Same idea as bandReport() in sysid.cpp -- bin the quasistatic samples by
    speed, take the secant slope between bin centroids, and call that the local
    kV -- but here the bin width is an argument rather than a compile-time
    constant, which is what lets you actually locate the knee instead of just
    being told there is one.
    """
    print("\n# local kV by speed band (quasistatic samples only, width %.1f)"
          % width)
    for (name, kind, unit) in KINDS:
        rows = [s for s in cap.samples
                if s.kind == kind and s.used and "Q" in s.test]
        if len(rows) < 30:
            print("  %-8s not enough quasistatic samples (%d)"
                  % (name, len(rows)))
            continue
        bins = {}
        for s in rows:
            i = int(abs(s.v_mid) / width)
            b = bins.setdefault(i, [0.0, 0.0, 0])
            b[0] += abs(s.v_mid)
            b[1] += abs(s.volts)
            b[2] += 1
        print("  %s (%s):" % (name, unit))
        print("    %10s %9s %6s %10s" % ("v_mid", "V", "n", "local kV"))
        prev = None
        first = None
        worst = 1.0
        for i in sorted(bins):
            sv, sV, n = bins[i]
            if n < 15:
                continue
            v, V = sv / n, sV / n
            slope = None
            if prev and v - prev[0] > 1e-3:
                slope = (V - prev[1]) / (v - prev[0])
                if first is None:
                    first = slope
                elif first > 1e-6:
                    worst = max(worst, slope / first)
            print("    %10.2f %9.3f %6d %10s"
                  % (v, V, n, ("%.5f" % slope) if slope else "--"))
            prev = (v, V)
        if first is not None and worst > 1.35:
            print("    >> KNEE: local kV reaches %.2fx its low-speed value." % worst)
            print("       Re-fit with --vmax set below where the slope starts")
            print("       climbing, and set path_max_vel there too.")
        elif first is not None:
            print("    >> no significant knee (within %.0f%% across the range)."
                  % ((worst - 1.0) * 100.0))


def report_fits(cap, vmax, include_rejected):
    fits = {}
    print("\n# combined fit%s%s"
          % ((" below |v| = %g" % vmax) if vmax else "",
             ", INCLUDING GATE-REJECTED SAMPLES" if include_rejected else ""))
    for (name, kind, unit) in KINDS:
        f = solve(points_of(cap.samples, kind, vmax, include_rejected))
        fits[name] = f
        print("  %-8s %s   (%s)" % (name, f, unit))
        if f.ok and f.r2 < 0.95:
            print("           r2 below 0.95: try --bins, then --per-test.")
    if include_rejected:
        print("  Samples the gates rejected are in this fit. They were rejected")
        print("  for reasons ('sat', 'slow') that make the voltage axis lie, so")
        print("  this is a diagnostic, not a number to paste.")
    return fits


def report_paste(fits, vmax):
    lin, ang = fits.get("linear"), fits.get("angular")
    if not (lin and lin.ok and ang and ang.ok):
        return
    print("\n# PASTE INTO config/tuning.cpp:")
    print("double drive_kS = %.3f, drive_kV = %.4f, drive_kA = %.5f;"
          % (lin.kS, lin.kV, lin.kA))
    print("double drive_kS_ang = %.3f, drive_kV_ang = %.4f, drive_kA_ang = %.5f;"
          % (ang.kS, ang.kV, ang.kA))
    # Same 0.85 as characterize() prints, and for the same reason: a profile
    # built to the fastest speed the test happened to reach leaves the follower
    # no headroom to correct with, and a saturated follower cannot steer.
    ceiling = vmax if vmax else lin.v_max
    print("double path_max_vel = %.1f;   // 0.85 of %.1f"
          % (0.85 * ceiling, ceiling))


def maybe_plot(cap, vmax, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("\n# (matplotlib not installed -- skipping the plot)")
        return
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    for ax, (name, kind, unit) in zip(axes, KINDS):
        tests = []
        for s in cap.samples:
            if s.kind == kind and s.test not in tests:
                tests.append(s.test)
        for t in tests:
            used = [(s.v_mid, s.volts) for s in cap.samples
                    if s.test == t and s.used]
            rej = [(s.v_mid, s.volts) for s in cap.samples
                   if s.test == t and not s.used and s.reason != "warmup"]
            if used:
                ax.plot([p[0] for p in used], [p[1] for p in used], ".",
                        ms=3, label=t)
            if rej:
                ax.plot([p[0] for p in rej], [p[1] for p in rej], "x", ms=3,
                        color="0.75")
        f = solve(points_of(cap.samples, kind, vmax))
        if f.ok:
            lo = -f.v_max
            hi = f.v_max
            xs = [lo + (hi - lo) * i / 200.0 for i in range(201)]
            ys = [f.kS * ((x > 0) - (x < 0)) + f.kV * x for x in xs]
            ax.plot(xs, ys, "k-", lw=1.5, label="fit (a=0)")
        ax.set_title("%s   %s" % (name, f))
        ax.set_xlabel("velocity (%s)" % unit)
        ax.set_ylabel("volts")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
    out = path.rsplit(".", 1)[0] + ".png"
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print("\n# plot written to %s  (grey x = rejected by a gate)" % out)


def main(argv=None):
    ap = argparse.ArgumentParser(
        description=__doc__.split("\n")[0],
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture", help="a SYSIDnnn.CSV from the SD card")
    ap.add_argument("--verify", action="store_true",
                    help="check this fit against the brain's -- run it first")
    ap.add_argument("--vmax", type=float, default=None, metavar="V",
                    help="fit only samples below this |velocity|, for fitting "
                         "under the geared-up motors' knee")
    ap.add_argument("--bins", action="store_true",
                    help="local kV by speed band -- finds the knee")
    ap.add_argument("--bin-width", type=float, default=None, metavar="W",
                    help="band width for --bins (default: "
                         "sysid_band_width_in_s from the capture)")
    ap.add_argument("--per-test", action="store_true",
                    help="fit each sub-test on its own")
    ap.add_argument("--rejects", action="store_true",
                    help="what the gates threw away, per test")
    ap.add_argument("--all", action="store_true",
                    help="include gate-rejected samples in the fit "
                         "(diagnostic only)")
    ap.add_argument("--plot", action="store_true",
                    help="write a PNG beside the capture (needs matplotlib)")
    args = ap.parse_args(argv)

    cap = load(args.capture)
    used = sum(1 for s in cap.samples if s.used)
    print("# %s" % args.capture)
    print("# %d samples, %d used by the brain, battery %.2f -> %.2f V%s"
          % (len(cap.samples), used,
             cap.params.get("battery_start", float("nan")),
             cap.params.get("battery_end", float("nan")),
             ("   ABORTED: " + cap.abort) if cap.abort else ""))
    if cap.abort:
        print("# The sequence did not finish. Every fit below is partial;")
        print("# treat it as suspect, exactly as characterize() said to.")

    if args.verify:
        return report_verify(cap)

    fits = report_fits(cap, args.vmax, args.all)
    if args.rejects:
        report_rejects(cap)
    if args.per_test:
        report_per_test(cap)
    if args.bins:
        report_bins(cap, args.bin_width
                    or cap.params.get("sysid_band_width_in_s", 10.0))
    report_paste(fits, args.vmax)
    if args.plot:
        maybe_plot(cap, args.vmax, args.capture)
    return 0


if __name__ == "__main__":
    sys.exit(main())
