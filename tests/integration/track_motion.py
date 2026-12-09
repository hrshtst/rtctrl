"""The recorded motion x7_pd --track follows, rebuilt in Python for
check_float_log.py's replay of an arm-pd track log (x7_pd --joint all
--track): the .zvs file read as the app reads it (rtctrl::model::
ZvsTrajectory over zm's zSeqScanFile), then rtctrl::model::
SplineTrajectory::fromZvs (include/rtctrl/model/spline_trajectory.hpp) and
gravity/track_support.hpp's trackColumn, each operation in the C++'s order
so that the doubles come out the same. track_motion_port_test.py compares
it with the C++ itself (track_motion_dump, a test helper built from the
library's own classes) on generated motions.

Only what the app accepts is read: a file the app would refuse, or one
this reader cannot read exactly as zm does (a quoted or bracketed token, a
number that is not plain decimal text, a comment line longer than zm's
buffer), raises MotionError with the reason, and the checker refuses the
log's check with it."""

import math
import re

# The model's degrees of freedom (rtctrl::model::kModelDof) and the
# canonical ones (kCanonicalDof): a .zvs frame carries either.
MODEL_DOF = 9
CANONICAL_DOF = 8
# A 9-value frame's canonical joints: JointMap's offsets on
# models/crane_x7/crane_x7.ztk (rkChainFindLinkJointIDOffset of each
# canonical link: the revolute links in the file's order, pan to finger A,
# are offsets 0 to 7) and finger B's (8), which must mirror finger A within
# ZvsTrajectoryOptions' mimic_tolerance. track_motion_port_test.py checks
# this mapping against the C++ on a 9-value file.
MODEL_OFFSETS = (0, 1, 2, 3, 4, 5, 6, 7)
FINGER_B_OFFSET = 8
MIMIC_TOLERANCE = 1e-9
# zeda's delimiters (zeda_string.c's zeda_delimiter_default: (char)EOF,
# \t \v \f \n \r, space , ; : | ( ) { }), its comment character (%) and
# fgets' buffer for a comment's rest (BUFSIZ).
_DELIMITERS = frozenset(b"\xff\t\v\f\n\r ,;:|(){}")
_COMMENT = ord("%")
_FENCES = frozenset(b"\"'[")
_BUFSIZ = 8192
# The plain decimal numbers this reader takes (atof's and atoi's text
# beyond these, such as hexadecimal, inf, nan or trailing letters, is
# refused rather than guessed).
_DECIMAL = re.compile(r"[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?")
_INTEGER = re.compile(r"[+-]?\d+")
# SplineTrajectory::evenSpacing's tolerance on the frames' spacing [s].
SPACING_TOLERANCE = 1e-9
# track_support.hpp's kTrackCheckGridS: the grid trackColumn samples [s].
CHECK_GRID_S = 1e-3


class MotionError(Exception):
    """The motion cannot be rebuilt as the app builds it."""


def _tokens(data):
    """zeda's tokens of the file's bytes, in order (zFToken after
    zFSkipComment: delimiters skipped, a token starting with % skips the
    rest of its line)."""
    out = []
    n = len(data)
    i = 0
    while True:
        while i < n and data[i] in _DELIMITERS:
            i += 1
        if i >= n:
            return out
        if data[i] == _COMMENT:
            end = data.find(b"\n", i)
            end = n if end < 0 else end
            if end - i >= _BUFSIZ - 1:
                raise MotionError(
                    "a comment line longer than zm reads in one piece")
            i = end + 1
            continue
        if data[i] in _FENCES:
            raise MotionError(
                f"a quoted or bracketed token at byte {i}, which this "
                "reader does not take")
        start = i
        while i < n and data[i] not in _DELIMITERS:
            i += 1
        out.append(data[start:i].decode("ascii", errors="replace"))


def _number(token, what):
    if not _DECIMAL.fullmatch(token):
        raise MotionError(f"{what} {token!r} is not plain decimal text")
    return float(token)


def read_zvs(path):
    """The file's frames as ZvsTrajectory takes them: (durations, frames),
    each frame canonical (8 values), in the file's order. Raises
    MotionError where ZvsTrajectory throws, or where this reader cannot
    follow zm."""
    with open(path, "rb") as f:
        data = f.read()
    tokens = _tokens(data)
    durations, frames = [], []
    k = 0
    while k < len(tokens):
        dt = _number(tokens[k], "a frame's dt")
        if k + 1 >= len(tokens):
            raise MotionError("a frame's dt without its values")
        if not _INTEGER.fullmatch(tokens[k + 1]):
            raise MotionError(
                f"a frame's size {tokens[k + 1]!r} is not a whole number")
        size = int(tokens[k + 1])
        values = tokens[k + 2:k + 2 + size]
        if size < 0 or len(values) != size:
            raise MotionError("a frame with fewer values than its size")
        k += 2 + size
        if not (math.isfinite(dt) and dt > 0.0):
            raise MotionError("every frame needs a finite positive dt")
        v = [_number(t, "a value") for t in values]
        if size == CANONICAL_DOF:
            q = list(v)
        elif size == MODEL_DOF:
            if abs(v[MODEL_OFFSETS[-1]] - v[FINGER_B_OFFSET]) \
                    > MIMIC_TOLERANCE:
                raise MotionError("finger mimic coordinates disagree")
            q = [v[o] for o in MODEL_OFFSETS]
        else:
            raise MotionError(f"expected 8 or 9 values, got {size}")
        if not all(math.isfinite(x) for x in q):
            raise MotionError("non-finite displacement")
        durations.append(dt)
        frames.append(q)
    if not frames:
        raise MotionError("sequence is empty")
    return durations, frames


def frame_times(durations):
    """ZvsTrajectory's frameTimes(): each frame's start, the durations
    added in order from 0."""
    times = []
    time = 0.0
    for dt in durations:
        times.append(time)
        time += dt
        if not math.isfinite(time):
            raise MotionError("duration overflow")
    return times


def even_spacing(times):
    """SplineTrajectory::evenSpacing."""
    if len(times) < 2:
        raise MotionError("fewer than two frames")
    dt = times[1] - times[0]
    for k in range(1, len(times)):
        if not abs(times[k] - times[k - 1] - dt) <= SPACING_TOLERANCE:
            raise MotionError("the frames are not evenly spaced")
    return dt


def _averaged(y, window):
    """SplineTrajectory::averaged: one centred moving average, the end
    values standing in past either end."""
    n = len(y)
    half = window // 2
    out = []
    for k in range(n):
        total = 0.0
        for d in range(-half, half + 1):
            total += y[min(max(k + d, 0), n - 1)]
        out.append(total / window)
    return out


def _second_derivatives(y, h):
    """SplineTrajectory::secondDerivatives: zero rate at both ends."""
    n = len(y)
    diag = [4.0] * n
    rhs = [0.0] * n
    m = [0.0] * n
    diag[0] = 2.0
    diag[-1] = 2.0
    rhs[0] = 6.0 * (y[1] - y[0]) / (h * h)
    rhs[-1] = -6.0 * (y[n - 1] - y[n - 2]) / (h * h)
    for k in range(1, n - 1):
        rhs[k] = 6.0 * (y[k + 1] - 2.0 * y[k] + y[k - 1]) / (h * h)
    for k in range(1, n):
        w = 1.0 / diag[k - 1]
        diag[k] -= w
        rhs[k] -= w * rhs[k - 1]
    m[n - 1] = rhs[n - 1] / diag[n - 1]
    for k in range(n - 2, -1, -1):
        m[k] = (rhs[k] - m[k + 1]) / diag[k]
    return m


class Spline:
    """SplineTrajectory over the frames (frames[k][j], k x dt apart)."""

    def __init__(self, frames, dt, speed, smooth_window, smooth_passes,
                 rest_frames):
        if len(frames) < 2:
            raise MotionError("fewer than two frames")
        if not (dt > 0.0 and math.isfinite(dt)):
            raise MotionError("invalid frame spacing")
        if not (speed > 0.0 and math.isfinite(speed)):
            raise MotionError("invalid speed")
        if smooth_window < 1 or smooth_window % 2 == 0 \
                or smooth_passes < 0 or rest_frames < 0:
            raise MotionError("invalid smoothing")
        width = len(frames[0])
        if width == 0 or any(len(f) != width for f in frames):
            raise MotionError("frames empty or of different widths")
        self.dt, self.speed, self.width = dt, speed, width
        self.rest_frames = rest_frames
        n = len(frames)
        self.y = []
        for j in range(width):
            column = ([frames[0][j]] * rest_frames
                      + [frames[k][j] for k in range(n)]
                      + [frames[n - 1][j]] * rest_frames)
            for _ in range(smooth_passes):
                column = _averaged(column, smooth_window)
            self.y.append(column)
        self.m = [_second_derivatives(column, dt) for column in self.y]
        self.last = len(self.y[0]) - 1

    def frames(self):
        return self.last + 1

    def duration(self):
        return self.dt * float(self.last) / self.speed

    def sample(self, t):
        """(q, dq, ddq) at time t, every column (SplineTrajectory::sample)."""
        s = t * self.speed
        before = not s >= 0.0
        after = s > self.dt * float(self.last)
        if before or after:
            q = [col[0] if before else col[-1] for col in self.y]
            zero = [0.0] * self.width
            return q, list(zero), list(zero)
        i = min(int(s / self.dt), self.last - 1)
        b = s / self.dt - float(i)
        a = 1.0 - b
        h = self.dt
        q, dq, ddq = [], [], []
        for j in range(self.width):
            y0, y1 = self.y[j][i], self.y[j][i + 1]
            m0, m1 = self.m[j][i], self.m[j][i + 1]
            q.append(a * y0 + b * y1
                     + ((a * a * a - a) * m0 + (b * b * b - b) * m1)
                     * h * h / 6.0)
            dq.append(self.speed * ((y1 - y0) / h
                                    - (3.0 * a * a - 1.0) * h * m0 / 6.0
                                    + (3.0 * b * b - 1.0) * h * m1 / 6.0))
            ddq.append(self.speed * self.speed * (a * m0 + b * m1))
        return q, dq, ddq

    def jerk_bound(self, j):
        """The largest rate of change of column j's acceleration [rad/s^3]:
        the acceleration is linear between the knots, its slope
        speed^3 (m[i+1] - m[i]) / dt."""
        m = self.m[j]
        steepest = max((abs(m[i + 1] - m[i]) for i in range(self.last)),
                       default=0.0)
        return self.speed ** 3 * steepest / self.dt

    def accel_bound(self, j):
        """The largest magnitude of column j's acceleration [rad/s^2]:
        linear between the knots, so the largest knot's speed^2 |m[i]|
        (0 outside the motion)."""
        return self.speed ** 2 * max(abs(v) for v in self.m[j])

    def edge_accel(self, j):
        """The acceleration column j's spline has at either end [rad/s^2]
        (the larger magnitude): sample() gives 0 just outside the motion,
        so this is the step there."""
        return self.speed ** 2 * max(abs(self.m[j][0]), abs(self.m[j][-1]))

    def column(self, j, grid_s=CHECK_GRID_S):
        """track_support.hpp's trackColumn of column j: first, last, min,
        max, peak speed and peak acceleration in magnitude, sampled at
        k x grid_s up to the duration and at the duration itself."""
        duration = self.duration()
        steps = max(1, math.ceil(duration / grid_s))
        first = last = lo = hi = 0.0
        peak_v = peak_a = 0.0
        for k in range(steps + 1):
            t = min(float(k) * grid_s, duration)
            q, dq, ddq = self.sample(t)
            p, v, a = q[j], dq[j], ddq[j]
            if k == 0:
                first = lo = hi = p
            last = p
            lo = min(lo, p)
            hi = max(hi, p)
            peak_v = max(peak_v, abs(v))
            peak_a = max(peak_a, abs(a))
        return {"first_rad": first, "last_rad": last, "min_rad": lo,
                "max_rad": hi, "peak_speed_rad_s": peak_v,
                "peak_accel_rad_s2": peak_a}


def from_zvs(path, speed, smooth_window, smooth_passes, rest_frames):
    """SplineTrajectory::fromZvs(ZvsTrajectory(path, map), options), with
    the file's frame count and spacing: (spline, frames, dt)."""
    durations, frames = read_zvs(path)
    dt = even_spacing(frame_times(durations))
    spline = Spline(frames, dt, speed, smooth_window, smooth_passes,
                    rest_frames)
    return spline, len(frames), dt
