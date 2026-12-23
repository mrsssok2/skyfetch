"""Target localization: detections (class, colour, map point) -> confirmed targets (docs/design.md §4.4)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class Track:
    cls: str
    color: str | None
    points: list = field(default_factory=list)

    @property
    def mean(self):
        n = len(self.points)
        return tuple(sum(p[i] for p in self.points) / n for i in range(3))

    @property
    def cov_xy(self):
        m, n = self.mean, len(self.points)
        if n < 2:
            return (0.0, 0.0, 0.0)
        sxx = sum((p[0] - m[0]) ** 2 for p in self.points) / (n - 1)
        syy = sum((p[1] - m[1]) ** 2 for p in self.points) / (n - 1)
        sxy = sum((p[0] - m[0]) * (p[1] - m[1]) for p in self.points) / (n - 1)
        return (sxx, sxy, syy)


class TargetTracker:
    def __init__(self, confirm_hits: int = 3, cluster_m: float = 0.3):
        self.confirm_hits, self.cluster_m = confirm_hits, cluster_m
        self.tracks: list[Track] = []

    def add(self, cls: str, color: str | None, point) -> Track:
        best, bd = None, self.cluster_m
        for t in self.tracks:
            if t.cls == cls and t.color == color:
                m = t.mean
                d = math.hypot(point[0] - m[0], point[1] - m[1])
                if d <= bd:
                    best, bd = t, d
        if best is None:
            best = Track(cls, color)
            self.tracks.append(best)
        best.points.append(tuple(point))
        return best

    def beats(self, t: Track, ratio: float) -> bool:
        """t's hits within cluster_m of its mean >= ratio x the hits of the strongest OTHER label (class, colour)
        there: the same object seen as something else more often does not confirm t."""
        m = t.mean
        near = lambda p: math.hypot(p[0] - m[0], p[1] - m[1]) <= self.cluster_m   # noqa: E731
        own = sum(1 for p in t.points if near(p))
        other = {}
        for o in self.tracks:
            if o is t or (o.cls, o.color) == (t.cls, t.color):
                continue
            other[(o.cls, o.color)] = other.get((o.cls, o.color), 0) + sum(1 for p in o.points if near(p))
        return own >= ratio * max(other.values(), default=0)

    def confirmed(self, cls: str, color: str | None = None, beat_ratio: float | None = None) -> Track | None:
        """Best confirmed track of the asked class (and colour, if given). beat_ratio (flag confirm_class_vote,
        INC-2026-12-23-01): the asked label must beat every other label at the spot by this ratio."""
        ok = [t for t in self.tracks if t.cls == cls and (color is None or t.color == color)
              and len(t.points) >= self.confirm_hits and (beat_ratio is None or self.beats(t, beat_ratio))]
        return max(ok, key=lambda t: len(t.points)) if ok else None
