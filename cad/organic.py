"""Shaping tools for print-native, load-following structure (ADR-011).

Rules these helpers encode:
- A cantilever's bending moment grows linearly from the tip to the root, M(x) = P (L - x) + M_tip.
  For a constant-stress beam of fixed thickness the section depth should grow as sqrt(M), so links taper:
  deep at the root, slim toward the tip. No constant cross-sections along a span.
- Material near the neutral axis carries little bending stress, so lightening windows sit on the centre line
  and shrink where the section is shallow. Keep a ligament of at least MIN_LIGAMENT mm around every window.
- Every outline is smoothed: concave corners get a fillet (stress relief), convex corners get a round
  (looks organic, no sharp carbon-fibre corners for small hands).
- Rims (flanges) on the plate edge carry out-of-plane bending and torsion; their height also follows the moment.
"""
from __future__ import annotations

import math
from collections.abc import Callable, Sequence

from build123d import (
    Align,
    Box,
    Face,
    Line,
    Part,
    Plane,
    Polyline,
    Pos,
    Sketch,
    SlotCenterPoint,
    Spline,
    Wire,
    extrude,
    make_face,
    offset,
)

MIN_LIGAMENT = 4.0
BOT = (Align.CENTER, Align.CENTER, Align.MIN)


def smooth(face: Face | Sketch, concave: float = 6.0, convex: float = 3.0) -> Sketch:
    """Round concave corners (offset out then in) and convex corners (offset in then out)."""
    s = face
    if concave:
        s = offset(offset(s, concave), -concave)
    if convex:
        s = offset(offset(s, -convex), convex)
    return s


def moment_depth(x: float, length: float, root: float, tip: float, tip_moment: float = 0.25) -> float:
    """Section depth at distance x from the root of a cantilever of given length.

    Depth follows sqrt of a moment that falls linearly from the root to the tip, where it keeps a share
    (tip_moment) for the load that the next joint hangs on the tip. Clamped so the tip is never below `tip`.
    """
    m = tip_moment + (1 - tip_moment) * max(0.0, 1 - x / length)
    return max(tip, root * math.sqrt(m))


def beam_outline(x0: float, x1: float, depth: Callable[[float], float], centre: Callable[[float], float] = lambda x: 0.0,
                 n: int = 9) -> Face:
    """Closed outline of a beam from x0 to x1 whose depth and centre line vary along x (smooth splines)."""
    xs = [x0 + (x1 - x0) * i / (n - 1) for i in range(n)]
    top = [(x, centre(x) + depth(x) / 2) for x in xs]
    bot = [(x, centre(x) - depth(x) / 2) for x in reversed(xs)]
    w = Wire([Spline(*top), Line(top[-1], bot[0]), Spline(*bot), Line(bot[-1], top[0])])
    return make_face(w)


def plate(outline: Face | Sketch, thickness: float) -> Part:
    return extrude(outline, amount=thickness)


def tapered_rim(outline: Face | Sketch, width: float, z0: float, height: Callable[[float], float],
                x_range: tuple[float, float], keep_out: Sequence[Part] = ()) -> Part:
    """Edge flange of the given width on top of a plate, whose height follows height(x) along the span."""
    ring = outline - offset(outline, -width)
    hmax = max(height(x_range[0]), height(x_range[1]), height(sum(x_range) / 2))
    rim = Pos(0, 0, z0) * extrude(ring, amount=hmax)
    xs = [x_range[0] + (x_range[1] - x_range[0]) * i / 8 for i in range(9)]
    side = [(x, z0 + height(x)) for x in xs]
    prof = Plane.XZ * make_face(Polyline((xs[0], z0 - 1), *side, (xs[-1], z0 - 1), close=True))
    env = extrude(prof, amount=400, both=True)
    rim &= env
    for k in keep_out:
        rim -= k
    return rim


def window(x0: float, x1: float, y: float, width: float, depth: float, z0: float = -1.0) -> Part:
    """Stadium-shaped lightening window from x0 to x1 (through the plate)."""
    if x1 - x0 <= width or width < 4:
        return Box(0.01, 0.01, 0.01)
    s = SlotCenterPoint((0, 0), ((x1 - x0) / 2 - width / 2, 0), width)
    return Pos((x0 + x1) / 2, y, z0) * extrude(s, amount=depth + 2)


def windows_along(x0: float, x1: float, depth: Callable[[float], float], centre: Callable[[float], float] = lambda x: 0.0,
                  share: float = 0.42, count: int = 2, gap: float = 6.0, thickness: float = 10.0) -> Part:
    """Chain of centre-line windows whose width is a share of the local section depth (shear web stays)."""
    out = None
    span = (x1 - x0 - gap * (count - 1)) / count
    for i in range(count):
        a = x0 + i * (span + gap)
        b = a + span
        xm = (a + b) / 2
        w = min(depth(a), depth(b)) * share
        if min(depth(a), depth(b)) - w < 2 * MIN_LIGAMENT:
            w = min(depth(a), depth(b)) - 2 * MIN_LIGAMENT
        wn = window(a, b, centre(xm), w, thickness)
        out = wn if out is None else out + wn
    return out


def truss_windows(region: Face | Sketch, x0: float, x1: float, bays: int, member: float = 4.0,
                  chord: float = 5.0, depth: float = 10.0, round_r: float = 2.0, z0: float = -1.0) -> Part | None:
    """Warren-truss lightening: the web inside `region` between x0 and x1 is cut away, leaving the chords
    (an inset of `chord` from the outline) and zig-zag diagonals of width `member`. Window corners are rounded."""
    inner = offset(region, -chord)
    bb = inner.bounding_box()
    y0, y1 = bb.min.Y - 1, bb.max.Y + 1
    from build123d import Rectangle
    span = Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)
    web = inner & span
    if web.area < 1:
        return None
    step = (x1 - x0) / bays
    bars = None
    for i in range(bays + 1):
        xa = x0 + i * step
        # verticals at each node keep the windows triangular when the region is curved
        pts = [(xa, y0), (xa + step / 2, y1)] if i < bays else []
        if i > 0:
            pts_b = [(xa - step / 2, y1), (xa, y0)]
            bars = _bar(*pts_b, member) if bars is None else bars + _bar(*pts_b, member)
        if pts:
            bars = _bar(*pts, member) if bars is None else bars + _bar(*pts, member)
    holes = web - bars if bars is not None else web
    faces = [f for f in holes.faces() if f.area > 12]
    out = None
    for f in faces:
        try:
            g = offset(offset(f, -round_r), round_r)
        except (RuntimeError, ValueError):   # a window too small to round keeps its sharp corners
            g = f
        if g.area < 8:
            continue
        cut = Pos(0, 0, z0) * extrude(g, amount=depth + 2)
        out = cut if out is None else out + cut
    return out


def _bar(p, q, width):
    from build123d import Rectangle, Rot
    dx, dy = q[0] - p[0], q[1] - p[1]
    length = math.hypot(dx, dy)
    return Pos((p[0] + q[0]) / 2, (p[1] + q[1]) / 2) * Rot(0, 0, math.degrees(math.atan2(dy, dx))) * Rectangle(length + width, width)


def tub(outline: Face | Sketch, skin: float, wall: float, height: float) -> Part:
    """Semi-monocoque shell: a skin plate plus a perimeter wall (the fuselage skin), open on top for a cover."""
    ring = outline - offset(outline, -wall)
    return extrude(outline, amount=skin) + extrude(ring, amount=height)


def truss_ribs(region: Face | Sketch, x0: float, x1: float, bays: int, member: float, z0: float, height: float) -> Part:
    """Internal Warren-truss shear ribs inside a shell (the frames and stringers of a semi-monocoque link)."""
    from build123d import Rectangle
    bb = region.bounding_box()
    y0, y1 = bb.min.Y - 2, bb.max.Y + 2
    strip = Pos((x0 + x1) / 2, (y0 + y1) / 2) * Rectangle(x1 - x0, y1 - y0)
    step = (x1 - x0) / bays
    bars = None
    for i in range(bays):
        xa = x0 + i * step
        for p, q in (((xa, y0), (xa + step / 2, y1)), ((xa + step / 2, y1), (xa + step, y0))):
            b = _bar(p, q, member)
            bars = b if bars is None else bars + b
    return Pos(0, 0, z0) * extrude(region & strip & bars, amount=height)
