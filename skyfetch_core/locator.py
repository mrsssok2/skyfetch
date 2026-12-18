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

    def confirmed(self, cls: str, color: str | None = None) -> Track | None:
        """Best confirmed track of the asked class (and colour, if given)."""
        ok = [t for t in self.tracks if t.cls == cls and (color is None or t.color == color)
              and len(t.points) >= self.confirm_hits]
        return max(ok, key=lambda t: len(t.points)) if ok else None
