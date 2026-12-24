"""Circular Cartesian primitives shared by planners, renderers and motion adapters."""

import math
from dataclasses import dataclass


def vector(value):
    if len(value) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in value):
        raise ValueError("Expected three finite Cartesian coordinates")
    return tuple(float(x) for x in value)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def difference(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


@dataclass(frozen=True)
class CircularArc:
    center: tuple
    radius: float
    x_axis: tuple
    y_axis: tuple
    sweep: float
    via_fraction: float

    @classmethod
    def through(cls, start, via, end):
        start, via, end = map(vector, (start, via, end))
        u, v = difference(via, start), difference(end, start)
        normal = cross(u, v)
        norm2, uu, vv = dot(normal, normal), dot(u, u), dot(v, v)
        if min(uu, vv) < 1e-14 or norm2 <= 1e-12 * uu * vv:
            raise ValueError("Circular arc needs three distinct non-collinear points")
        a, b = cross(v, normal), cross(normal, u)
        center = tuple(s + (uu * x + vv * y) / (2 * norm2) for s, x, y in zip(start, a, b))
        radius = math.dist(start, center)
        x_axis = tuple(x / radius for x in difference(start, center))
        y_axis = cross(tuple(x / math.sqrt(norm2) for x in normal), x_axis)

        def angle(p):
            d = difference(p, center)
            return math.atan2(dot(d, y_axis), dot(d, x_axis)) % math.tau

        middle, sweep = angle(via), angle(end)
        if not 0 < middle < sweep < math.tau:
            raise ValueError("Ambiguous circular arc ordering")
        return cls(center, radius, x_axis, y_axis, sweep, middle / sweep)

    @property
    def length(self):
        return self.radius * self.sweep

    def point(self, fraction):
        if not 0 <= fraction <= 1:
            raise ValueError("Arc fraction outside 0..1")
        a = fraction * self.sweep
        return tuple(
            c + self.radius * (x * math.cos(a) + y * math.sin(a))
            for c, x, y in zip(self.center, self.x_axis, self.y_axis)
        )

    def tangent(self, fraction):
        a = fraction * self.sweep
        return tuple(-x * math.sin(a) + y * math.cos(a) for x, y in zip(self.x_axis, self.y_axis))

    def samples(self, spacing=0.001):
        if not math.isfinite(spacing) or spacing <= 0:
            raise ValueError("Invalid arc sample spacing")
        count = max(2, math.ceil(self.length / spacing))
        if count > 10000:
            raise ValueError("Arc sample count exceeds limit")
        fractions = sorted({*(i / count for i in range(count + 1)), self.via_fraction})
        return [self.point(t) for t in fractions]

    def nearest(self, point):
        d = difference(vector(point), self.center)
        angle = math.atan2(dot(d, self.y_axis), dot(d, self.x_axis)) % math.tau
        candidates = [0.0, 1.0]
        if angle <= self.sweep:
            candidates.append(angle / self.sweep)
        fraction = min(candidates, key=lambda t: math.dist(self.point(t), point))
        return fraction, math.dist(self.point(fraction), point)
