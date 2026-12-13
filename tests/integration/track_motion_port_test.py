"""track_motion.py (check_float_log.py's replay of an arm-pd track log)
against the C++ it ports (track_motion_dump: model::ZvsTrajectory,
model::SplineTrajectory::fromZvs and gravity/track_support.hpp's
trackColumn), on generated motions: 8-value and 9-value frames, comments
and the delimiters zm reads, other spacings, speeds and smoothing, and
times before, inside, on the knots of and after the motion. Every figure
must agree within PORT_TOL (the port does each operation in the C++'s
order, so the largest difference is expected to be 0); the largest seen
is printed. Files the app refuses must be refused here too.

    python3 track_motion_port_test.py TRACK_MOTION_DUMP SCRATCH_DIR

Run from the repository root (the dump reads models/). Writes its motions
into SCRATCH_DIR (created when missing; files there are overwritten, never
deleted)."""

import math
import os
import random
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import track_motion  # noqa: E402

PORT_TOL = 1e-9

dump, scratch = sys.argv[1], sys.argv[2]
os.makedirs(scratch, exist_ok=True)


def write_motion(name, frames, dt, nine=False, decorate=False):
    """A .zvs file of the frames (canonical; with nine=True the model's
    nine values, finger B mirroring finger A), each frame's dt as given;
    decorate adds comments and zm's other delimiters."""
    path = os.path.join(scratch, name)
    with open(path, "w") as out:
        if decorate:
            out.write("% a generated motion\n%\n")
        for k, q in enumerate(frames):
            values = list(q) + ([q[7]] if nine else [])
            text = " ".join(repr(v) for v in values)
            if decorate and k % 3 == 1:
                out.write(f"{dt!r}, {len(values)} {{ {text} }} % frame {k}\n")
            elif decorate and k % 3 == 2:
                out.write(f"{dt!r}\t{len(values)}\n( {text.replace(' ', ';')}"
                          " )\n")
            else:
                out.write(f"{dt!r} {len(values)} ( {text} )\n")
    return path


def smooth_motion(seed, count, dt, steps=False):
    """Every column a sum of slow sines from its own offset; with steps
    True whole encoder counts (a taught motion's frames)."""
    rng = random.Random(seed)
    base = [rng.uniform(-1.0, 1.0) for _ in range(8)]
    waves = [[(rng.uniform(0.05, 0.4), rng.uniform(0.2, 1.5),
               rng.uniform(0.0, 6.3)) for _ in range(3)] for _ in range(8)]
    count_rad = 2.0 * math.pi / 4096.0
    frames = []
    for k in range(count):
        t = k * dt
        q = []
        for j in range(8):
            v = base[j] + sum(a * math.sin(2.0 * math.pi * f * t + p)
                              for a, f, p in waves[j])
            q.append(round(v / count_rad) * count_rad if steps else v)
        frames.append(q)
    return frames


def times_for(duration, rng):
    """Times before, inside, on the knots of and after the motion."""
    ts = [-1.0, -1e-9, 0.0, 1e-9, duration, duration * (1 - 1e-12),
          duration + 1e-9, duration + 0.5]
    ts += [k * 0.001 for k in range(0, int(duration / 0.001) + 1, 7)]
    ts += [rng.uniform(0.0, duration) for _ in range(200)]
    return ts


def compare(path, speed, window, passes, rest, seed):
    rng = random.Random(seed)
    spline, frames, dt = track_motion.from_zvs(path, speed, window, passes,
                                              rest)
    ts = times_for(spline.duration(), rng)
    result = subprocess.run(
        [dump, path, repr(speed), str(window), str(passes), str(rest)]
        + [repr(t) for t in ts], capture_output=True, text=True, check=False)
    assert result.returncode == 0, (path, result.stderr)
    worst = 0.0
    samples = 0
    for line in result.stdout.splitlines():
        words = line.split()
        key, values = words[0], words[1:]
        if key == "frames":
            assert int(values[0]) == frames, (path, line, frames)
        elif key == "spacing":
            worst = max(worst, abs(float(values[0]) - dt))
        elif key == "spline_frames":
            assert int(values[0]) == spline.frames(), (path, line)
        elif key == "duration":
            worst = max(worst, abs(float(values[0]) - spline.duration()))
        elif key == "column":
            ours = spline.column(int(values[0]))
            keys = ("first_rad", "last_rad", "min_rad", "max_rad",
                    "peak_speed_rad_s", "peak_accel_rad_s2")
            for k, v in zip(keys, values[1:]):
                worst = max(worst, abs(float(v) - ours[k]))
        elif key == "sample":
            t = float(values[0])
            q, dq, ddq = spline.sample(t)
            theirs = [float(v) for v in values[1:]]
            for a, b in zip(theirs, q + dq + ddq):
                worst = max(worst, abs(a - b))
            samples += 1
        else:
            raise AssertionError(f"unexpected dump line {line}")
    assert samples == len(ts), (path, samples, len(ts))
    assert worst <= PORT_TOL, (path, worst)
    return worst, samples


def refused_alike(path, why):
    """The app's classes refuse the file, and so does the port."""
    result = subprocess.run([dump, path, "1", "5", "3", "20"],
                            capture_output=True, text=True, check=False)
    assert result.returncode == 1, (path, result.stdout, result.stderr)
    try:
        track_motion.from_zvs(path, 1.0, 5, 3, 20)
    except track_motion.MotionError as e:
        return f"{why}: C++ '{result.stderr.strip()}', port '{e}'"
    raise AssertionError(f"{path}: refused by the C++, read by the port")


cases = [
    ("smooth8.zvs", smooth_motion(1, 301, 0.01), 0.01, False, False,
     (1.0, 5, 3, 20)),
    ("counts8.zvs", smooth_motion(2, 400, 0.01, steps=True), 0.01, False,
     True, (1.0, 5, 3, 20)),
    ("counts9.zvs", smooth_motion(3, 250, 0.004, steps=True), 0.004, True,
     True, (1.0, 5, 3, 20)),
    ("speed.zvs", smooth_motion(4, 120, 0.02), 0.02, False, False,
     (0.5, 3, 1, 7)),
    ("fast.zvs", smooth_motion(5, 90, 0.01), 0.01, True, False,
     (2.0, 7, 0, 0)),
    ("two.zvs", smooth_motion(6, 2, 0.01), 0.01, False, False,
     (1.0, 5, 3, 20)),
]
worst_all = 0.0
for name, frames, dt, nine, decorate, (speed, window, passes, rest) in cases:
    path = write_motion(name, frames, dt, nine=nine, decorate=decorate)
    worst, samples = compare(path, speed, window, passes, rest, len(name))
    worst_all = max(worst_all, worst)
    print(f"{name}: {samples} samples and every column's figures, largest "
          f"difference {worst:.3g}")

# The smoke's fixtures' shape (pd_smoke.sh's all_fixture: dt repr'd 0.01,
# 8 values): the same reader.
frames = smooth_motion(7, 301, 0.01)
path = write_motion("fixture_like.zvs", frames, 0.01)
worst, _ = compare(path, 1.0, 5, 3, 20, 99)
worst_all = max(worst_all, worst)

# Refusals: the app's classes and the port refuse alike.
bad = smooth_motion(8, 10, 0.01)
mimic = os.path.join(scratch, "mimic.zvs")
with open(mimic, "w") as out:
    for q in bad:
        out.write("0.01 9 ( " + " ".join(repr(v) for v in q)
                  + f" {q[7] + 1e-6!r} )\n")
uneven = os.path.join(scratch, "uneven.zvs")
with open(uneven, "w") as out:
    for k, q in enumerate(bad):
        out.write(f"{0.01 if k != 4 else 0.011} 8 ( "
                  + " ".join(repr(v) for v in q) + " )\n")
width = os.path.join(scratch, "width.zvs")
with open(width, "w") as out:
    for q in bad:
        out.write("0.01 7 ( " + " ".join(repr(v) for v in q[:7]) + " )\n")
one = os.path.join(scratch, "one.zvs")
with open(one, "w") as out:
    out.write("0.01 8 ( " + " ".join(repr(v) for v in bad[0]) + " )\n")
for path, why in ((mimic, "finger B off finger A"),
                  (uneven, "uneven spacing"), (width, "7 values"),
                  (one, "one frame")):
    print("refused alike: " + refused_alike(path, why))
print(f"largest difference over every case: {worst_all:.3g} "
      f"(tolerance {PORT_TOL:g})")
print("track motion port OK")
