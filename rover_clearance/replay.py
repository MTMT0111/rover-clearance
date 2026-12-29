"""Read two pose streams, align them without extrapolation and score each sample."""

from bisect import bisect_left
import csv
from dataclasses import asdict, dataclass
from decimal import Decimal, InvalidOperation
from math import isfinite, pi, tau
from pathlib import Path

from .geometry import Pose, Size, signed_gap

NS = 1_000_000_000
EPSILON = 1e-9
MAX_SAMPLES = 200_000
FIELDS = ['time_s', 'rover', 'x_m', 'y_m', 'yaw_rad']


def nanoseconds(text: str) -> int:
    """Preserve timestamp differences before converting relative durations to float."""
    try:
        seconds = Decimal(text)
    except InvalidOperation as exc:
        raise ValueError('invalid time in seconds') from exc
    if not seconds.is_finite() or not 0 <= seconds < 10**10:
        raise ValueError('time must be finite, nonnegative and below 10^10 seconds')
    if seconds.as_tuple().exponent < -9:
        raise ValueError('provide at most nine decimal places for seconds')
    return int(seconds * NS)


@dataclass(frozen=True)
class Settings:
    size_a: Size = Size()
    size_b: Size = Size()
    step_ns: int = 50_000_000
    max_gap_ns: int = NS
    margin_m: float = 0.0
    trim: bool = False

    def __post_init__(self):
        if self.step_ns <= 0 or self.max_gap_ns <= 0:
            raise ValueError('step and maximum source gap must both be positive')
        if not 0 <= self.margin_m <= 1e6:
            raise ValueError('margin must be finite and between 0 and 1e6 m')
        for size in (self.size_a, self.size_b):
            if not all(1e-6 <= v <= 1e6 for v in (size.length, size.width)):
                raise ValueError('chassis dimensions must be between 1e-6 and 1e6 m')


@dataclass(frozen=True)
class Frame:
    time_s: float
    a: Pose
    b: Pose
    gap_m: float


@dataclass
class Run:
    name: str
    frames: list[Frame]
    source_counts: dict[str, int]
    start_ns: int
    trimmed: bool
    settings: Settings

    @property
    def minimum(self):
        return min(self.frames, key=lambda frame: frame.gap_m)

    @property
    def failed(self):
        return self.minimum.gap_m <= self.settings.margin_m + EPSILON

    def summary(self):
        violations = [f.time_s for f in self.frames if f.gap_m <= self.settings.margin_m + EPSILON]
        return {
            'name': self.name,
            'status': 'fail' if violations else 'pass',
            'source_counts': self.source_counts,
            'start_ns': self.start_ns,
            'trimmed': self.trimmed,
            'duration_s': self.frames[-1].time_s,
            'samples': len(self.frames),
            'start_gap_m': self.frames[0].gap_m,
            'end_gap_m': self.frames[-1].gap_m,
            'minimum': asdict(self.minimum),
            'violation_samples': len(violations),
            'first_violation_s': violations[0] if violations else None,
        }


def _read(path, settings):
    tracks = {'A': {}, 'B': {}}
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != FIELDS:
            raise ValueError('expected CSV header ' + ','.join(FIELDS))
        for row in rows:
            try:
                if len(row) != 5 or row[1] not in tracks:
                    raise ValueError('expected five fields and rover A or B')
                track = tracks[row[1]]
                t = nanoseconds(row[0])
                if track:
                    interval = t - next(reversed(track))
                    if interval <= 0:
                        raise ValueError('timestamps must increase strictly for each rover')
                    if interval > settings.max_gap_ns:
                        raise ValueError(f'rover {row[1]} source gap {interval/NS:g} s exceeds limit')
                if len(track) >= MAX_SAMPLES:
                    raise ValueError(f'more than {MAX_SAMPLES} input poses for one rover')
                pose = Pose(*map(float, row[2:]))
                if max(abs(pose.x), abs(pose.y), abs(pose.yaw)) > 1e6:
                    raise ValueError('use local coordinates and radians within ±1e6')
                track[t] = pose
            except ValueError as exc:
                raise ValueError(f'line {rows.line_num}: {exc}') from exc
    if min(map(len, tracks.values())) < 2:
        raise ValueError('need at least two poses for each rover')
    return tracks


def at(track: dict[int, Pose], times: list[int], t: int) -> Pose:
    """Linear motion and shortest-arc yaw. Exactly half a turn goes clockwise."""
    if t in track:
        return track[t]
    i = bisect_left(times, t)
    if i == 0 or i == len(times):
        raise ValueError('cannot extrapolate poses')
    start, end = times[i - 1], times[i]
    a, b = track[start], track[end]
    alpha = (t - start) / (end - start)
    turn = (b.yaw - a.yaw + pi) % tau - pi
    return Pose(a.x + alpha * (b.x - a.x), a.y + alpha * (b.y - a.y), a.yaw + alpha * turn)


def replay(path: Path, settings: Settings = Settings()) -> Run:
    tracks = _read(path, settings)
    a, b = tracks['A'], tracks['B']
    ta, tb = list(a), list(b)
    start, end = max(ta[0], tb[0]), min(ta[-1], tb[-1])
    if end <= start:
        raise ValueError('tracks need a shared interval of positive duration')
    trimmed = ta[0] != tb[0] or ta[-1] != tb[-1]
    if trimmed and not settings.trim:
        raise ValueError('track endpoints differ; use --trim to analyze only the shared interval')
    knots = sorted(t for t in a.keys() | b.keys() if start <= t <= end)
    frames = []

    def sample(t):
        pa, pb = at(a, ta, t), at(b, tb, t)
        gap = signed_gap(pa, pb, settings.size_a, settings.size_b)
        if not isfinite(gap):
            raise ValueError('clearance is out of numerical range')
        frames.append(Frame((t - start) / NS, pa, pb, round(gap, 12)))

    sample(start)
    for left, right in zip(knots, knots[1:]):
        span = right - left
        count = (span + settings.step_ns - 1) // settings.step_ns
        if len(frames) + count > MAX_SAMPLES:
            raise ValueError(f'more than {MAX_SAMPLES} samples; split the run or increase --step')
        for j in range(1, count + 1):
            sample(left + span * j // count)
    counts = {key: len(track) for key, track in tracks.items()}
    return Run(path.stem, frames, counts, start, trimmed, settings)
