# The SD card

The card is **optional equipment**. Nothing in this project needs one: pull it and every
feature below degrades to exactly what the code did before the card existed. That rule is
stated at the top of `custom/include/sdcard.h` and it is not negotiable — there is no card at
a competition, or it is full, or somebody formatted it wrong, and none of that is allowed to
cost you an auton.

Three things use it.

| What | Files it writes / reads | Turned on by |
|---|---|---|
| **Localization replay** — re-run a logged MCL/odometry run on a laptop | `MCLnnnnn.CSV` | `mcl_replay_log` |
| **Characterization capture** — re-fit kS/kV/kA from the samples | `SYSIDnnn.CSV` | `sysid_sd_capture` (default on) |
| **Brain-screen artwork** — field minimap, boot splash, tab-bar logo | `FIELD.BMP`, `LOGO.BMP`, `LOGO24.BMP` | `sd_images` (default on) |

Plus one bookkeeping file, `RUNSEQ.TXT`, holding a counter that is incremented once per power
cycle so this boot's captures do not overwrite the last one's.

---

## Table of contents

1. [Card setup](#1--card-setup)
2. [Localization replay](#2--localization-replay)
3. [Characterization capture](#3--characterization-capture)
4. [Brain-screen artwork](#4--brain-screen-artwork)
5. [How the writing works, and what it costs](#5--how-the-writing-works-and-what-it-costs)
6. [File format reference](#6--file-format-reference)

---

## 1 · Card setup

- **FAT32.** Not exFAT, not NTFS. Any size the brain accepts; a 4 GB card is plenty and less
  likely to arrive exFAT-formatted out of the box.
- **8.3 uppercase filenames, root directory, no folders.** VEXos is FatFs underneath, and a
  competition is not the place to discover which long-name variant it supports. Every name
  this project writes or reads fits 8.3 already; keep yours that way too.
- The **SYSTEM tab** of the selector reports the card. It shows one of:

  ```
  SD      none                    nothing in the slot
  SD      ready (run 7)           card in, nothing captured yet this boot
  SD      art: file not found     card in, but the artwork did not load (see §4)
  SD      MCL00007.CSV 214k       a capture is open (green) or finished (white)
  ```

  That green line is the answer to "did the log actually record", which is the question you
  will be asked afterwards.

---

## 2 · Localization replay

### The problem it solves

`mcl_log` prints what the filter **decided**. That tells you the estimate wandered. It cannot
tell you what the filter would have done at a different `mcl_sigma_in`, because by the time it
prints, the evidence has already been reduced to an answer. Tuning a particle filter by
re-driving the run and hoping the same thing goes wrong is not tuning, it is waiting.

So `mcl_replay_log` writes the filter's **inputs** instead:

- the odometry delta, with MCL's own corrections already subtracted (the correction ledger
  from `mcl.cpp` — see [overview §5.5](overview.md#55-the-pose-correction-protocol-wall-resets-and-mcl));
- the heading and turn rate;
- all four wall sensors **raw and ungated**, because which beams the gates threw away is one of
  the things worth changing offline, so the log is not allowed to have decided it already;
- the tracking-wheel and drive encoder counts, which the filter never looks at — they are what
  make this an *odometry* capture as well as an MCL one;
- and, for verification, what the firmware's own filter produced from those same inputs, plus
  the RNG state at the top of every update.

### Taking a capture

```cpp
// config/tuning.cpp
bool mcl_replay_log = true;
```

Run a routine that enables MCL. **None does at the moment** — the old `skills1()` was the only one,
and it has been deleted — so add `mcl::initialize(...)` / `mcl::setEnabled(true)` to one first (see
§14.14 of `overview.md`). `mcl::setEnabled(true)` opens the file and
`setEnabled(false)` closes it, so the capture brackets exactly the part of the run the filter
was live for. A ~60 s skills run is a few hundred KB.

### Reading it

```sh
python3 tools/replay-mcl.py MCL00007.CSV --verify        # ALWAYS FIRST
python3 tools/replay-mcl.py MCL00007.CSV --beams
python3 tools/replay-mcl.py MCL00007.CSV --odom
python3 tools/replay-mcl.py MCL00007.CSV --sweep mcl_sigma_in=0.8,1.0,1.4,2.0
python3 tools/replay-mcl.py MCL00007.CSV --set mcl_gain=0.4 --plot
```

Plain Python, no numpy — the machine that needs to run this is whatever laptop is at the
competition. matplotlib is used for `--plot` if it happens to be installed and skipped if it
is not.

The capture carries its own parameter block, so the script needs nothing but the file: not this
build of `config/tuning.cpp`, not the field size, not the sensor offsets.

### `--verify`, and why it is not optional

An offline port of a filter is worth exactly as much as your confidence that it still matches
the firmware, and that confidence decays every time somebody edits `mcl.cpp`.

`--verify` replays with the logged parameters, forces the RNG to the logged state each update,
feeds the filter the logged pose, and checks the result against the logged estimate. That
configuration has **exactly one correct answer**:

```
# --verify: replay against the firmware's own answers
  PASS -- 1483 updates, every estimate, beam count and event reproduced
```

If it fails, `tools/replay-mcl.py` is wrong and nothing else it prints means anything. Fix the
port first. (The check is a tolerance, not bit equality — `exp`/`cos`/`acos` can differ in the
last ulp between the ARM libm and CPython. Anything above ~1e-3 in is a real divergence.)

### What a counterfactual replay can and cannot tell you

Changing a parameter and re-running is an **open-loop counterfactual**. The robot's real
trajectory was shaped by the corrections it really made, so a filter with a different gain
would, on the real field, have driven a slightly different path and therefore seen slightly
different beams. The replay cannot know that: it feeds the new filter the old run's odometry
and the old run's readings.

That approximation is good where corrections are small compared to the motion — which, at the
shipped `mcl_max_step_in` of 0.5 in per update, is most of a run. It is worst exactly where you
care most: a large divergence, corrected hard. Read a sweep as *"which settings would have seen
this evidence better"*, not as *"where the robot would have ended up"*.

What it is unambiguously good for:

**`--beams`** — where every sensor's readings went, per gate:

```
# sensor    total   accepted  no-detect      range    no-wall  incidence     corner      short       long
  front      1483      41.2%       6.1%      12.4%       0.0%      28.9%       9.1%       2.1%       0.2%
  right      1483       3.4%      88.0%       0.0%       0.0%       6.2%       2.4%       0.0%       0.0%
```

A sensor whose readings are nearly all rejected is contributing nothing. The *reason* says
whether that is fine (`incidence`, `corner`, `range` — the beam is geometrically unusable and
the gates are right) or a mounting or hardware problem (`no-detect`, `short` — the sensor is
looking at something that is not the wall). The `right` row above is a sensor that is not
seeing anything at all for 88% of the run; that is a hardware conversation, not a tuning one.

**`--odom`** — the tracking wheels re-integrated offline, against the pose the robot believed.
The gap between them *is* the total correction the wall resets and MCL applied. This is how you
tell "the filter was wrong" from "the odometry underneath it was wrong". Note the caveat the
tool prints: the robot integrates at `motion_tick_msec` (~10 ms) and the capture samples at
`mcl_update_msec` (~40 ms), so every arc offline is approximated with a quarter as many chords.
Expect agreement to a fraction of an inch on straights and visible disagreement through fast
turns — which is fine, because a wheel with the wrong diameter shows up as a systematic and
*growing* gap on the straights, and that survives the coarseness easily.

**`--sweep`** — the same run at several values of one parameter, summarised side by side. Read
`corr total` (the sum of every correction the filter would have applied) next to the beam table
and the `neff` minimum. More correction is not better and less is not better — it is the size
of the argument the filter had with odometry.

---

## 3 · Characterization capture

### The problem it solves

The on-brain `Regression` in `tuner/sysid.cpp` keeps nine running sums and throws each sample
away as soon as it has been added to them. That O(1) memory is the right design for a V5 that
also has to hold a 16 KB trajectory buffer — and it means the fit can be computed exactly once,
from the data, in the order it arrived, with the gates that were in force at the time.

Every question that occurs to you *after* reading the printout needs the samples back. Two
minutes of field time and one specific battery went into that run; it should be able to answer
more than one question.

`sysid_sd_capture` is **on by default**, because `characterize()` is a debug-only routine that
already takes two minutes, and the capture is a no-op with no card in.

### Taking a capture

Run `Routine::TuneSysId` (needs `debug = true`; read the space requirements at the top of
`tuner/sysid.cpp` first). Every loop iteration of every sub-test is written, accepted and
rejected alike, with the gate that rejected it.

### Reading it

```sh
python3 tools/fit-sysid.py SYSID007.CSV --verify      # ALWAYS FIRST
python3 tools/fit-sysid.py SYSID007.CSV --bins        # find the knee
python3 tools/fit-sysid.py SYSID007.CSV --vmax 30     # re-fit below it
python3 tools/fit-sysid.py SYSID007.CSV --per-test    # is one test misbehaving?
python3 tools/fit-sysid.py SYSID007.CSV --rejects     # what did the gates eat?
python3 tools/fit-sysid.py SYSID007.CSV --plot
```

`--verify` re-fits the accepted samples with the same Cramer's-rule expansion in the same order
and checks it lands on the coefficients the brain printed. Same contract as above: if this
fails, the script and `tuner/sysid.cpp` have drifted apart and nothing below it is the robot's.

### The one that matters: `--bins` then `--vmax`

This drivetrain's `*2` motors are green cartridges geared up, so they back-drive as a brake
above their own free speed — a **kink** in the voltage/speed curve, not a friction term, and no
single `kV` describes it. `characterize()` already warns about this; the capture lets you do
something about it.

```
# local kV by speed band (quasistatic samples only, width 10.0)
  linear (in/s):
         v_mid         V      n   local kV
          6.00     2.375    590         --
         15.00     4.365    736    0.22107
         24.99     6.574    736    0.22110
         32.83     8.363    440    0.22834
    >> no significant knee (within 3% across the range).
```

When there *is* a knee, the slope climbs in the top bins. Re-fit under it with `--vmax`, and set
`path_max_vel` there too. A line fitted through a kinked curve is wrong at both ends; a line
fitted to the range you will actually drive in is right where it matters.

`--per-test` answers the other common question. A single sub-test that fits badly on its own
while its siblings are clean is a test that *misbehaved* — a wheel off the tiles, a wall abort —
which is a completely different problem from a drivetrain the model cannot describe, and the
combined r² cannot tell them apart. (Do not read gains off individual tests: a quasistatic test
cannot identify `kA` because its acceleration is near zero by construction, and a dynamic test
barely constrains `kS`. The tool says so too.)

---

## 4 · Brain-screen artwork

Three optional pictures. Each falls back to what the UI drew before there was a card.

| File | Size | Where it appears |
|---|---|---|
| `FIELD.BMP` | **exactly 160 × 160** | behind the selector's minimap, under the route lines |
| `LOGO.BMP` | up to 480 × 240 | full-screen splash at power-on, during IMU calibration |
| `LOGO24.BMP` | up to 42 × 30 | the gap between the last tab and the alliance pill |

### Format

**Uncompressed BMP, 24- or 32-bit.** Not PNG, not paletted, not RLE.

That is a strange requirement in 2026 and it is the right one. `Brain.Screen.drawImageFromFile`
will happily decode a PNG — but it re-reads and re-decodes the file on *every call*, and the
selector redraws the whole screen 25 times a second. Once per frame that is a flash read plus an
image decode inside the UI loop, and the frame rate takes the touch handling down with it. So
`sdimage::Image` reads the file **once**, into a buffer of finished screen pixels, and every
frame after that is a rectangle copy. Reading an uncompressed BMP is fifty lines and cannot fail
in an interesting way; shipping a PNG decoder into a robot program to save space on a card with
gigabytes free is not a trade worth making.

`LOGO.BMP` is the exception — it is drawn once and never in a loop, so it goes through
`drawImageFromFile` and may be a PNG.

**Alpha is read and ignored.** Every pixel draws opaque; the V5 display copy has no blend step,
so a transparent image would composite against nothing and come out black. Flatten the art onto
its background before exporting.

### Producing the files

macOS has `sips` built in, and it produces exactly the right thing (top-down 24-bit BI_RGB):

```sh
sips -s format bmp -z 160 160 field.png --out FIELD.BMP
sips -s format bmp -z 240 480 splash.png --out LOGO.BMP     # note: -z is HEIGHT WIDTH
sips -s format bmp -z 24 24  logo.png   --out LOGO24.BMP
```

In GIMP: *File → Export As…*, name it `.bmp`, and in *Compatibility Options* leave "Do not write
colour space information" as you like but make sure **Advanced → 24 bits R8 G8 B8** is selected
and RLE is off.

### When the picture does not appear

The sizes are **checked, not assumed** — `sdimage` draws at the image's own size with no clipping,
so a 640 px "minimap" would paint over the routine grid and the tab bar. Art that is the wrong
size is treated exactly like art that is not there.

The SYSTEM tab reports why:

```
SD      art: wrong size (need 160x160)
SD      art: need 24 or 32 bpp
SD      art: compressed BMP
SD      art: file not found
```

Set `sd_images = false` to force the drawn-in-code version even with a card in, which is how you
tell "the artwork is wrong" from "the UI is wrong".

---

## 5 · How the writing works, and what it costs

`sd::Writer` (`custom/include/sdcard.h`) is an append-only text file with a 2 KB RAM buffer in
front of it. An SD write is a blocking flash transaction and the loops that want to log run at
20–100 Hz, so batching puts the cost on one tick in sixty instead of on every tick.

Two behaviours worth knowing:

- **`open()` does not touch the card.** The file is created and truncated by the *first flush*,
  so a capture that produces no lines leaves no file rather than littering the card with empty
  ones.
- **Failure latches.** Once a write comes up short — full card, card pulled, faulty card — the
  writer goes quiet permanently. Retrying every line would put a failing flash transaction
  inside the loop the capture is only supposed to be *watching*.

Where the flushes land:

- **MCL replay** — on the MCL task, roughly one write every ten updates. That task's budget
  already absorbs a millisecond of filter time per update; a flush of the same order lands in
  the same place, and no control loop is involved.
- **sysid** — inside the 10 ms test loop, roughly three writes a second, plus a free one during
  each `restBetweenTests()` (the robot is stopped and nothing is being measured, so an abort or
  a brownout costs the test in progress rather than the whole sequence). A captured run therefore
  takes slightly **fewer** samples than an uncaptured one. It does not take **wrong** ones:
  `ringCentral()` differentiates against real timestamps rather than an assumed tick, and
  `robot_vel_in_s` is maintained by the odometry thread, which is not the thread that stalls.
  The on-brain fit runs identically either way, so if you suspect the capture perturbed a run,
  re-run with `sysid_sd_capture = false` and compare the two printed fits directly.

**Leave `mcl_replay_log` off for a match.** Not because it is dangerous — it is not — but
because a match is not the place to find out the card is full.

---

## 6 · File format reference

Both captures are self-describing, and both use the same three-line-kind convention. The
readers index CSV columns **by header name**, so a new column may be *appended* freely; never
insert or reorder one.

### `MCLnnnnn.CSV` — written by `custom/src/motion/replay.cpp`

```
#run <label>                       what opened the capture
#battery <volts>
#p <name> <value>                  one tuning constant, read live at begin()
#sensor <i> <name> <off_x> <off_y> <angle_deg>
#seed <x> <y> <spread> <rng> <why>       the cloud was scattered, here, this wide
t_ms,dt_s,mdx,mdy,px,py,h,omega,...      one row per filter update
```

| Column | Meaning |
|---|---|
| `mdx`, `mdy` | odometry delta with MCL's own corrections removed — the motion the cloud follows |
| `px`, `py`, `h`, `omega` | the fused pose, heading and turn rate the update ran against |
| `det0..3`, `d0..3` | the four wall sensors, **raw**, in front / right / back / left order |
| `vert_deg`, `horiz_deg`, `left_deg`, `right_deg`, `imu_deg` | raw odometry inputs, for re-integration |
| `est_x`, `est_y`, `neff`, `beams` | what the firmware's filter produced |
| `fix_dx`, `fix_dy` | the correction it posted into the pose, 0 if none |
| `rng` | RNG state at the **top** of the update — the hook `--verify` runs in lockstep with |
| `event` | 0 update · 1 no-beams · 2 pose-jump · 3 lost-cloud · 4 weight-collapse |

Precision is part of the contract. `h` is written to five decimals because at 40 in of range a
thousandth of a degree is already 7e-4 in of predicted distance, which is inside `--verify`'s
tolerance.

### `SYSIDnnn.CSV` — written by `custom/src/tuner/sysid.cpp`

```
#p <name> <value>
#test <name> <kind>                which sub-test the following rows belong to
test,kind,t_ms,volts,v_raw,v_mid,a_mid,batt,used,reason
#fit <which> kS <..> kV <..> kA <..> r2 <..> rms <..> n <..> vmax <..>
#abort <why>                       only if the sequence did not finish
```

`kind` is `lin` (velocities in in/s) or `ang` (rad/s) — **the two halves of the sequence are not
in the same units**, and the reader has to know which it is holding.

`v_mid`/`a_mid` are the ring's central-difference values and do not exist until the ring has
filled; those rows carry `reason = warmup`. The other reasons are `settle` (the quasistatic ramp
had not been steady 250 ms), `slow` (`|v|` too small for `sgn(v)` to mean anything), and `sat`
(the command was within 0.5 V of the battery, so the motor was saturated and the voltage axis
stopped describing it).

`kA` is written to nine decimals: it is around 0.005, so the `%.5f` the console prints is three
significant figures, and `--verify` cannot check past the precision it was given.
