#!/usr/bin/env python3
"""Summarize a "Tune: PID Data" recording.

    python3 tools/piddata.py logs/serial-1207-153012.txt   # from tools/capture.py
    python3 tools/piddata.py                                 # from the clipboard
    python3 tools/piddata.py <file> --moves                  # plus every move
    python3 tools/piddata.py /Volumes/<card>/PIDD012.CSV --save   # copy into logs/

Reads the terminal output (or the SD card's PIDDnnn.CSV, same format). If the
text holds several runs, the last one is used.

Answers, for each turn size and drive length:
  - how often the move ended on its own "arrived" test, and how long that took
  - how long it spent CLOSE (inside the big tolerance) before it arrived --
    the creep that makes autons sit out their time limits
  - overshoot, and the error it finished on
  - for moves that never arrived: was the error stuck outside the small
    tolerance (not enough push near the target), or was the robot still moving
    (oscillating / too fast to count as settled)
and, across the whole file, the lowest volts that got the robot moving from a
standstill and the highest that didn't (its breakaway voltage).
"""
import os
import re
import shutil
import sys
from collections import defaultdict
from statistics import median

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(text):
    # Last run only: a capture can hold several.
    start = text.rfind("PID DATA (records")
    if start >= 0:
        text = text[start:]
    params, moves, cur = {}, [], None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("#p "):
            _, k, v = line.split(None, 2)
            params[k] = float(v)
        elif line.startswith("#m "):
            f = line.split()
            cur = dict(n=int(f[1]), kind=f[2], target=float(f[3]), rep=int(f[4]),
                       batt=float(f[5]), ticks=[], reason="(cut off)", elapsed=None)
            moves.append(cur)
        elif line.startswith("#e ") and cur is not None:
            f = line.split()
            cur.update(reason=f[2], elapsed=float(f[3]), final=float(f[4]),
                       over=float(f[5]), settle=float(f[6]))
            if len(f) > 7 and f[7].isdigit():
                cur["rows_sent"] = int(f[7])
        elif cur is not None and (line.startswith("d,") or (line and line[0].isdigit())):
            f = line.split(",")
            if f[0] == "d":
                f = f[1:]
            if len(f) < 14:
                continue
            try:
                n, t, err, out, hout, L, R, x, y, h, vel, om, lr, rr = map(float, f[:14])
            except ValueError:
                continue  # a line garbled in transit
            cur["ticks"].append(dict(t=t, err=err, out=out, L=L, R=R, vel=vel, om=om,
                                     lr=lr, rr=rr))
    return params, moves


def analyse(m, p):
    turn = m["kind"] == "turn"
    tol = p.get("turn_tolerance_deg" if turn else "drive_tolerance_in", 1.0)
    big = tol * p.get("turn_big_tolerance_scale" if turn else "drive_big_tolerance_scale", 3)
    rate_lim = p.get("turn_settle_rate_deg_s" if turn else "drive_settle_rate_in_s", 2)
    ticks = m["ticks"]
    r = dict(tol=tol, big=big)
    if not ticks:
        return r
    first_big = next((k["t"] for k in ticks if abs(k["err"]) <= big), None)
    first_small = next((k["t"] for k in ticks if abs(k["err"]) <= tol), None)
    end = ticks[-1]["t"]
    r["first_big"] = first_big
    r["first_small"] = first_small
    r["close_ms"] = (end - first_big) if first_big is not None else None
    # What the last 150 ms looked like: the volts it was pushing with and
    # how fast it was still going.
    tail = [k for k in ticks if k["t"] >= end - 150]
    speed = (lambda k: abs(k["om"])) if turn else (lambda k: abs(k["vel"]))
    r["tail_volts"] = median(abs(k["L"]) for k in tail)
    r["tail_speed"] = median(speed(k) for k in tail)
    r["tail_err"] = median(abs(k["err"]) for k in tail)
    if m["reason"] != "arrived":
        if r["tail_err"] > tol and r["tail_speed"] <= rate_lim:
            r["why"] = "stuck %.2f out, pushing %.1f V and not moving" % (r["tail_err"], r["tail_volts"])
        elif r["tail_speed"] > rate_lim:
            r["why"] = "still moving %.1f/s (limit %.0f)" % (r["tail_speed"], rate_lim)
        else:
            r["why"] = "inside tolerance but never held it long enough"
    return r


def breakaway(moves):
    """Lowest volts that moved a stopped robot, highest that left it stopped."""
    moved, held = [], []
    for m in moves:
        turn = m["kind"] == "turn"
        tk = m["ticks"]
        for a, b in zip(tk, tk[1:]):
            sp_a = abs(a["om"]) if turn else abs(a["vel"])
            sp_b = abs(b["om"]) if turn else abs(b["vel"])
            still = 3 if turn else 0.5
            if sp_a < still and abs(a["L"]) > 0.2:
                (moved if sp_b > 2 * still else held).append((m["kind"], abs(a["L"])))
    out = {}
    for kind in ("turn", "drive"):
        mv = sorted(v for k, v in moved if k == kind)
        hd = sorted(v for k, v in held if k == kind)
        out[kind] = (mv[0] if mv else None, hd[-1] if hd else None, len(mv), len(hd))
    return out


def fmt(v, f="%.0f"):
    return "-" if v is None else f % v


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if args:
        path = args[0]
        text = open(path, errors="replace").read()
    else:
        import subprocess
        path = "clipboard"
        text = subprocess.run(["pbpaste"], capture_output=True, text=True).stdout
    params, moves = load(text)
    if not moves:
        sys.exit("no PID DATA moves found in %s" % path)
    if "--save" in sys.argv and args:
        dst = os.path.join(REPO, "logs", os.path.basename(path))
        shutil.copy(path, dst)
        print("saved to", os.path.relpath(dst, REPO))

    print("%s: %d moves, battery %.2f V at the start" %
          (os.path.basename(path), len(moves), params.get("battery_start", 0)))
    print("turn  kp %.3g ki %.3g kd %.3g | tol %.2g deg x%.3g, settle rate %.3g deg/s" % (
        params.get("turn_kp", 0), params.get("turn_ki", 0), params.get("turn_kd", 0),
        params.get("turn_tolerance_deg", 0), params.get("turn_big_tolerance_scale", 0),
        params.get("turn_settle_rate_deg_s", 0)))
    print("drive kp %.3g ki %.3g kd %.3g | tol %.2g in x%.3g, settle rate %.3g in/s" % (
        params.get("distance_kp", 0), params.get("distance_ki", 0), params.get("distance_kd", 0),
        params.get("drive_tolerance_in", 0), params.get("drive_big_tolerance_scale", 0),
        params.get("drive_settle_rate_in_s", 0)))

    lost = [(m["n"], m["rows_sent"] - len(m["ticks"])) for m in moves
            if m.get("rows_sent") is not None and m["rows_sent"] != len(m["ticks"])]
    if lost:
        print("WARNING: rows lost in transit on %d moves (%s); lower "
              "piddata_print_burst if it matters" % (
                  len(lost), ", ".join("#%d -%d" % l for l in lost[:8])))

    groups = defaultdict(list)
    for m in moves:
        m["a"] = analyse(m, params)
        groups[(m["kind"], abs(m["target"]))].append(m)

    print()
    print("%-6s %6s  %7s  %8s  %8s  %8s  %6s  %6s" % (
        "move", "size", "arrived", "exit ms", "close ms", "1st tol", "over", "final"))
    for (kind, size), ms in sorted(groups.items()):
        arr = [m for m in ms if m["reason"] == "arrived"]
        ex = [m["elapsed"] for m in arr if m["elapsed"] is not None]
        close = [m["a"]["close_ms"] for m in ms if m["a"].get("close_ms") is not None]
        fs = [m["a"]["first_small"] for m in ms if m["a"].get("first_small") is not None]
        print("%-6s %6g  %3d/%-3d  %8s  %8s  %8s  %6.2f  %6.2f" % (
            kind, size, len(arr), len(ms),
            fmt(median(ex) if ex else None), fmt(median(close) if close else None),
            fmt(median(fs) if fs else None),
            median(m.get("over", 0) for m in ms), median(m.get("final", 0) for m in ms)))
    print("(medians; 'close ms' = time from first inside the big tolerance to the end"
          " of the move, '1st tol' = when it first got inside the small one)")

    misses = [m for m in moves if m["reason"] != "arrived"]
    if misses:
        print("\nnever arrived:")
        for m in misses:
            print("  #%-3d %-5s %7.1f  %-16s %s" % (m["n"], m["kind"], m["target"],
                                                  m["reason"], m["a"].get("why", "")))

    print("\nbreakaway (from standstill): lowest volts that moved it / highest that didn't")
    for kind, (mv, hd, nm, nh) in breakaway(moves).items():
        print("  %-5s moved at %s V, stayed put at %s V  (%d / %d samples)" % (
            kind, fmt(mv, "%.2f"), fmt(hd, "%.2f"), nm, nh))

    if "--moves" in sys.argv:
        print("\nevery move:")
        for m in moves:
            a = m["a"]
            print("  #%-3d %-5s %7.1f rep %d  %-16s %5s ms  over %5.2f  final %5.2f  "
                  "close %5s ms  tail %.1f V" % (
                      m["n"], m["kind"], m["target"], m["rep"], m["reason"],
                      fmt(m["elapsed"]), m.get("over", 0), m.get("final", 0),
                      fmt(a.get("close_ms")), a.get("tail_volts", 0)))


if __name__ == "__main__":
    main()
