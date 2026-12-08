#!/usr/bin/env python3
"""Save a skills run's log and print where the time went.

Copy the run's text from the VEX terminal, then:

    python3 tools/runlog.py                 # reads the clipboard, saves it to logs/
    python3 tools/runlog.py "1-8 ok, 9 fell off"   # same, with a note saved in the file
    python3 tools/runlog.py logs/run-1202-153012.txt   # re-print a saved run
    python3 tools/runlog.py --nosave        # look at the clipboard, save nothing

Prints one row per delivery (a delivery ends at its `claw: score` line): its
time, how much of that was driving, turning and standing, the change against
the previous saved run, and the moves worth a look. If the clipboard holds
several runs, the last one is used.
"""
import datetime
import glob
import os
import re
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(REPO, "logs")

MOVE = re.compile(r"^#(\d+) (\w+) T\+([\d.]+) (\d+)/(\d+)ms (\S+)")
SCORE = re.compile(r"^claw: score(?: T\+([\d.]+))? \| (.*?) after (\d+) ms.*rocking (\d+)")
LIFT = re.compile(r"^cascade: (?:moveTo|zeroAtBottom).*\| (\d+) ms \|")
DRIVES = ("moveToPoint", "driveTo")


def last_run(text):
    """The text of the last run in a paste (runs start at '# RUN:' or '# skills: built')."""
    lines = text.splitlines()
    starts = [i for i, l in enumerate(lines)
              if l.startswith("# RUN:") or re.match(r"# \w+: built ", l)]
    # '# RUN:' is followed a few lines later by '# skills: built' of the same run
    runs = []
    for i in starts:
        if runs and i - runs[-1] < 12 and not any(MOVE.match(l) for l in lines[runs[-1]:i]):
            continue
        runs.append(i)
    runs = [i for i in runs if any(MOVE.match(l) for l in lines[i:])]
    if not runs:
        return "\n".join(lines)
    return "\n".join(lines[runs[-1]:])


def parse(text):
    run = dict(built="", battery="", note="", deliveries=[], tail=[])
    cur = dict(moves=[], rejected=0, end=None, rocking=None, opened=True)
    last_move_end, since_move_ms = 0.0, 0.0
    for line in text.splitlines():
        line = line.rstrip()
        m = re.match(r"# \w+: built (.*)", line)
        if m:
            run["built"] = m[1]
        m = re.match(r"# battery=(.*)", line)
        if m:
            run["battery"] = m[1]
        m = re.match(r"# note: (.*)", line)
        if m:
            run["note"] = m[1]
        m = MOVE.match(line)
        if m:
            v = re.search(r"v0 (-?\d+)(?: v1 (-?\d+))?", line)
            miss = re.search(r"miss ([\d.]+)", line)
            mv = dict(n=int(m[1]), kind=m[2], t=float(m[3]), used=int(m[4]) / 1000.0,
                      limit=int(m[5]) / 1000.0, reason=m[6],
                      v1=int(v[2]) if v and v[2] is not None else None,
                      miss=float(miss[1]) if miss else None)
            cur["moves"].append(mv)
            last_move_end, since_move_ms = mv["t"] + mv["used"], 0.0
            continue
        m = LIFT.match(line)
        if m:
            since_move_ms += int(m[1])
            continue
        if "POSE RESET REJECTED" in line:
            cur["rejected"] += 1
            continue
        m = SCORE.match(line)
        if m:
            since_move_ms += int(m[3])
            # Stamped by the robot (builds from 2026-12-02); older logs: the
            # last move's end plus the lift and claw times printed after it.
            cur["end"] = float(m[1]) if m[1] else last_move_end + since_move_ms / 1000.0
            cur["stamped"] = bool(m[1])
            cur["rocking"] = int(m[4])
            cur["opened"] = "NOT" not in m[2]
            run["deliveries"].append(cur)
            cur = dict(moves=[], rejected=0, end=None, rocking=None, opened=True)
    run["tail"] = cur["moves"]
    return run


def notes_for(d):
    out = []
    for mv in d["moves"]:
        tag = "#%d %s" % (mv["n"], mv["kind"])
        timed_out = mv["reason"].startswith("timeout")
        v1 = abs(mv["v1"]) if mv["v1"] is not None else None
        if mv["kind"] == "swing" and timed_out and mv["limit"] >= 1.0:
            out.append("%s sat until its %.0f ms limit" % (tag, mv["limit"] * 1000))
        elif mv["kind"] in DRIVES and timed_out and v1 is not None and v1 >= 20:
            out.append("%s cut off at %d in/s%s" % (
                tag, v1, ", %.1f in short" % mv["miss"] if mv["miss"] else ""))
        elif mv["kind"] in DRIVES and mv["reason"] in ("stalled", "arrived") and mv["used"] >= 1.0:
            out.append("%s %s after %.0f ms" % (tag, mv["reason"], mv["used"] * 1000))
        elif mv["reason"] == "stop_when":
            out.append("%s ended on contact, %.0f ms" % (tag, mv["used"] * 1000))
    if d["rocking"] is not None and d["rocking"] >= 20:
        out.append("rocking %d at release" % d["rocking"])
    if not d["opened"]:
        out.append("claw did NOT open")
    if d["rejected"]:
        out.append("%d reset%s rejected" % (d["rejected"], "" if d["rejected"] == 1 else "s"))
    return out


def rows(run):
    out, prev_end = [], 0.0
    for d in run["deliveries"]:
        total = d["end"] - prev_end
        drive = sum(m["used"] for m in d["moves"] if m["kind"] in DRIVES)
        turn = sum(m["used"] for m in d["moves"] if m["kind"] not in DRIVES)
        out.append(dict(total=total, drive=drive, turn=turn, stand=total - drive - turn,
                        end=d["end"], notes=notes_for(d)))
        prev_end = d["end"]
    return out


def report(run, prev=None, label=""):
    r = rows(run)
    p = rows(prev) if prev else []
    head = "run built %s" % (run["built"] or "?")
    if run["battery"]:
        head += " | battery " + run["battery"]
    print(head + (" | " + label if label else ""))
    if run["note"]:
        print("note: " + run["note"])
    print("%-4s %6s %6s %6s %6s %7s  %s" % ("del", "time", "drive", "turn", "stand",
                                            "vs prev" if p else "", "look at"))
    for i, row in enumerate(r):
        delta = "%+.2f" % (row["total"] - p[i]["total"]) if i < len(p) else ""
        print("%-4d %6.2f %6.2f %6.2f %6.2f %7s  %s" % (
            i + 1, row["total"], row["drive"], row["turn"], row["stand"], delta,
            "; ".join(row["notes"])))
    if r:
        end = r[-1]["end"]
        line = "%d scores, last one at %.2f s" % (len(r), end)
        if len(p) >= len(r) and p:
            line += " (%+.2f s against the previous run at the same score)" % (end - p[len(r) - 1]["end"])
        line += ": %.2f s %s 60" % (abs(60 - end), "under" if end <= 60 else "OVER")
        if not run["deliveries"][-1].get("stamped"):
            line += " (older build: score times are estimated from the lift and claw lines)"
        print(line)
    else:
        print("no `claw: score` lines found in this text")
    if run["tail"]:
        print("after the last score: %d more move%s logged (#%d-#%d)" % (
            len(run["tail"]), "" if len(run["tail"]) == 1 else "s",
            run["tail"][0]["n"], run["tail"][-1]["n"]))


def previous_saved(exclude):
    files = sorted(f for f in glob.glob(os.path.join(LOGS, "run-*.txt"))
                   if os.path.abspath(f) != os.path.abspath(exclude or ""))
    if exclude and os.path.dirname(os.path.abspath(exclude)) == LOGS:
        files = [f for f in files if os.path.basename(f) < os.path.basename(exclude)]
    return files[-1] if files else None


def main():
    args = [a for a in sys.argv[1:] if a != "--nosave"]
    nosave = "--nosave" in sys.argv[1:]
    path, note = None, ""
    if args and os.path.isfile(args[0]):
        path = args[0]
        text = open(path).read()
    else:
        note = " ".join(args)
        if not sys.stdin.isatty():
            text = sys.stdin.read()
        else:
            text = subprocess.run(["pbpaste"], capture_output=True, text=True).stdout
        text = last_run(text)
        if not any(MOVE.match(l) for l in text.splitlines()):
            sys.exit("No motion log in the clipboard. Copy the run from the VEX "
                     "terminal (from '# RUN:' to the last line) and run this again.")
        if note:
            text = "# note: %s\n%s" % (note, text)
        if not nosave:
            os.makedirs(LOGS, exist_ok=True)
            path = os.path.join(LOGS, datetime.datetime.now().strftime("run-%m%d-%H%M%S.txt"))
            open(path, "w").write(text if text.endswith("\n") else text + "\n")
    run = parse(text)
    prev_path = previous_saved(path)
    prev = parse(open(prev_path).read()) if prev_path else None
    if path is None:
        label = "not saved"
    elif os.path.abspath(path).startswith(LOGS):
        label = os.path.relpath(path, REPO)
    else:
        label = path
    report(run, prev, label)
    if prev_path:
        print("vs prev = against %s" % os.path.relpath(prev_path, REPO))


if __name__ == "__main__":
    main()
