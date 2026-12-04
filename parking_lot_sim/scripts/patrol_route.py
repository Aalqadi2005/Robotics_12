"""Rear-axle inspection geometry for autonomous inspection and online mapping.

Coordinates are relative to the initial vehicle centre, with x facing into
the lot. The optional world pose is only for spawn/independent validation.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Point:
    x: float
    y: float
    yaw: float
    curvature: float
    direction: int = 1


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def transform(point, origin):
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return Point(origin[0]+c*point.x-s*point.y,
                 origin[1]+s*point.x+c*point.y,
                 wrap(point.yaw+origin[2]), point.curvature, point.direction)


def route_lengths(points):
    lengths = [0.0]
    for a, b in zip(points, points[1:]):
        lengths.append(lengths[-1]+math.hypot(b.x-a.x, b.y-a.y))
    return lengths


def limit_command(v, w, maximum_speed, reverse_speed, maximum_curvature):
    if not all(math.isfinite(n) for n in (v, w)):
        return 0.0, 0.0
    clipped = min(maximum_speed, max(-reverse_speed, v))
    if abs(v) < 1e-4:
        return 0.0, 0.0
    curvature = max(-maximum_curvature, min(maximum_curvature, w/v))
    return clipped, clipped*curvature
