"""Tangent native-arc transfers, with protected vertical half-strokes and exact crests."""

import math

from robot_application_toolkit.circular_path import CircularArc

from .geometry import cartesian_route


def _half(length, height):
    """Two tangent circular arcs from vertical to horizontal in an XZ plane."""
    theta = math.atan2(length, height)
    c, s = math.cos(theta), math.sin(theta)
    determinant = 1 - c - s
    r1 = (length * (1 - s) - height * c) / determinant
    r2 = ((1 - c) * height - s * length) / determinant
    if min(r1, r2) <= 0:
        raise ValueError("Invalid tangent arc geometry")

    def first(a):
        return (r1 * (1 - math.cos(a)), r1 * math.sin(a))

    middle = first(theta)
    angle = (theta + math.pi / 2) / 2
    via2 = (length - r2 * math.cos(angle), height - r2 + r2 * math.sin(angle))
    return first(theta / 2), middle, via2


def rounded_route(board, home, orientation):
    """One C1 curve between features; zero programmed dwell, exact feature reversals.

    Each transfer has vertical lower halves and a symmetric three-arc upper
    arch. Its central arc contains the full original height as an interior
    point, so the crest is not a blendable command endpoint. Unequal feature
    heights extend the shorter vertical stroke to their common upper boundary.
    """
    original = cartesian_route(board, home, orientation)
    visits = [s for s in original if s["phase"] == "position"]
    speeds, accelerations = board["visit_speeds"], board["visit_accelerations"]
    steps = []
    height = home[2]

    def append(phase, point, index, *, via=None):
        rate = "approach" if phase == "position" else phase
        step = dict(
            phase=phase,
            index=index,
            tcp_m=list(point),
            orientation=list(orientation),
            speed=speeds[rate],
            acceleration=accelerations[rate],
            interpolation="Arc" if via is not None else "MovL",
            # Exact target reversals and final return; all tangent joins blend.
            cp=0 if phase == "position" or (phase == "return" and point == home) else 100,
        )
        if via is not None:
            step["via_m"] = list(via)
        steps.append(step)

    def mapping(a, b, z):
        length = math.dist(a[:2], b[:2])
        if length < 1e-6:
            raise ValueError("Rounded transfers need distinct feature XY positions")
        direction = [(y - x) / length for x, y in zip(a[:2], b[:2])]

        def point(xz):
            x, h = xz
            return [a[0] + direction[0] * x, a[1] + direction[1] * x, z + h]

        return length, point

    # Start and finish use half-arches, avoiding an unblended right-angle corner.
    first = visits[0]["tcp_m"]
    middle_z = (height + first[2]) / 2
    if math.dist(home[:2], first[:2]) > 1e-6:
        length, point = mapping(first, home, middle_z)
        via1, joint, via2 = _half(length, height - middle_z)
        append("traverse", point(joint), visits[0]["index"], via=point(via2))
        append("traverse", point((0, 0)), visits[0]["index"], via=point(via1))
    append("position", first, visits[0]["index"])

    for previous, target in zip(visits, visits[1:]):
        a, b = previous["tcp_m"], target["tcp_m"]
        z = max((a[2] + height) / 2, (b[2] + height) / 2)
        append("lift", [*a[:2], z], previous["index"])
        length, point = mapping(a, b, z)
        half, rise = length / 2, height - z
        if math.isclose(half, rise, rel_tol=1e-10, abs_tol=1e-12):
            append("traverse", point((length, 0)), target["index"], via=point((half, rise)))
        else:
            via1, joint, _ = _half(half, rise)
            append("traverse", point(joint), target["index"], via=point(via1))
            append(
                "traverse",
                point((length - joint[0], joint[1])),
                target["index"],
                via=point((half, rise)),
            )
            append(
                "traverse",
                point((length, 0)),
                target["index"],
                via=point((length - via1[0], via1[1])),
            )
        append("position", b, target["index"])

    last = visits[-1]["tcp_m"]
    z = (height + last[2]) / 2
    append("lift", [*last[:2], z], visits[-1]["index"])
    if math.dist(home[:2], last[:2]) > 1e-6:
        length, point = mapping(last, home, z)
        via1, joint, via2 = _half(length, height - z)
        append("return", point(joint), None, via=point(via1))
        append("return", home, None, via=point(via2))
    else:
        append("return", home, None)
    return steps


def sampled_route(start, steps):
    points = [list(start)]
    for step in steps:
        end = step["tcp_m"]
        if step["interpolation"] == "Arc":
            arc = CircularArc.through(points[-1], step["via_m"], end)
            points.extend([list(p) for p in arc.samples()[1:-1]])
        points.append(list(end))
    return points
