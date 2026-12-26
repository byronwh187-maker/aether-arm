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


def break_edges(part: Part, r: float, edges=None, min_len: float = 0.0, op: str = "fillet") -> tuple[Part, int, int]:
    """Fillet as many edges as OCCT allows: try all, then bisect the edge set and keep every group that works.
    Returns (part, edges broken, edges tried). Edges that cannot take the radius (thin ribs, tangencies) stay sharp."""
    todo = [e for e in (edges if edges is not None else part.edges()) if e.length > min_len]
    done = 0
    failed: list = []

    def attempt(p, group):
        nonlocal done
        if not group:
            return p
        try:
            q = p.fillet(r, group) if op == "fillet" else p.chamfer(r, None, group)
            if q.is_valid and abs(q.volume - p.volume) < 0.05 * p.volume:
                done += len(group)
                return q
        except Exception:  # noqa: BLE001, S110 - OCCT raises a zoo of errors on impossible fillets
            pass
        if len(group) == 1:
            failed.append((group[0].center(), group[0].length))
            return p
        # edges are invalidated by a successful fillet, so re-find each half's edges on the current part by position
        half = len(group) // 2
        keys = [(e.center(), e.length) for e in group]
        p = attempt(p, group[:half])
        rest = _match(p, keys[half:])
        return attempt(p, rest)

    out = attempt(part, todo)
    for r2 in (r / 2, r / 4):        # edges that refused the full radius get a smaller one (thin ribs, short edges)
        keys, failed[:] = list(failed), []
        r_keep, r = r, r2
        out = attempt(out, _match(out, keys))
        r = r_keep
    return out, done, len(todo)


def _match(p: Part, keys) -> list:
    """Edges of p that sit where the given (centre, length) keys were (edges survive untouched fillets)."""
    found = []
    edges = p.edges()
    for c, length in keys:
        for e in edges:
            if abs(e.length - length) < 1e-3 and (e.center() - c).length < 1e-3:
                found.append(e)
                break
    return found


def sharp_edges(part: Part, min_angle: float = 12.0) -> list:
    """Edges where the two faces meet at a real corner (skips the tangent seams of splines and existing fillets)."""
    import math as _m

    owner: dict = {}
    for f in part.faces():
        for e in f.edges():
            owner.setdefault(e, []).append(f)
    out = []
    for e, faces in owner.items():
        if len(faces) != 2:
            continue
        pt = e.center()
        try:
            n1, n2 = faces[0].normal_at(pt), faces[1].normal_at(pt)
        except Exception:  # noqa: BLE001
            out.append(e)
            continue
        ang = _m.degrees(_m.acos(max(-1.0, min(1.0, n1.dot(n2)))))
        if ang > min_angle:
            out.append(e)
    return out


def tie_anchor(angle: float = 0.0, length: float = 10.0, width: float = 7.0, height: float = 4.0) -> Part:
    """Zip-tie anchor: a bridge with a tunnel for a 2.5-3.6 mm tie. The tunnel runs along local X (across the
    cable); the cable lies on top along local Y. Rotated by `angle` about Z; sits on z = 0."""
    from build123d import Box, Rot

    block = Box(length, width, height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    tunnel = Pos(0, 0, 0.8) * Box(length + 2, 4.0, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return Rot(0, 0, angle) * (block - tunnel)


def foot(height: float, d: float = 14.0, peg_d: float = 5.8, peg_len: float = 4.0) -> Part:
    """Separate press-in foot (base and pod print flat on the bed). Crush ribs make the peg a press fit in a
    6.2 mm hole; a 10 mm recess underneath takes an adhesive rubber bumper if wanted."""
    from build123d import Box, Cylinder

    body = Cylinder(d / 2, height, align=(Align.CENTER, Align.CENTER, Align.MIN))
    body -= Cylinder(5.1, 0.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    peg = Pos(0, 0, height) * Cylinder(peg_d / 2, peg_len, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for i in range(4):
        rib = Pos(0, 0, height) * Box(0.8, peg_d / 2 + 0.3, peg_len - 0.6, align=(Align.CENTER, Align.MIN, Align.MIN))
        from build123d import Rot
        peg += Rot(0, 0, 90 * i) * rib
    return body + peg


def place_tie_anchors(part: Part, xs, ys, z_floor: float, n: int = 2, min_gap: float = 30.0, angle: float = 0.0):
    """Add up to n tie anchors on solid skin: each footprint must sit on full material below z_floor and touch
    nothing above it. Returns (part, positions)."""
    from build123d import Box

    probe_d = 1.5
    placed = []
    for x in xs:
        for y in ys:
            if any(abs(x - px) < min_gap for px, _ in placed):
                continue
            a = Pos(x, y, z_floor) * tie_anchor(angle)
            bb = a.bounding_box()
            fp = Pos((bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, z_floor - probe_d) * Box(
                bb.size.X, bb.size.Y, probe_d, align=(Align.CENTER, Align.CENTER, Align.MIN))
            under = part & fp
            if not under or sum(s.volume for s in under.solids()) < 0.98 * fp.volume:
                continue
            clash = part & (Pos(0, 0, 0.05) * a)
            if clash and sum(s.volume for s in clash.solids()) > 0.05:
                continue
            part = part + a
            placed.append((x, y))
            if len(placed) >= n:
                return part, placed
    return part, placed


# ---------------- clean 2D profiles (ADR-032) ----------------
# Chains of OCCT offsets leave micron-long edges that break meshing and fillets. Link profiles are therefore combined as
# polygons and refitted with exact lines and arcs: few edges, no slivers.
def poly(face):
    """Shapely polygon of a build123d face or sketch (edges sampled to about 0.01 mm)."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    def ring(w):
        pts = []
        for e in w.order_edges():
            n = 1 if e.geom_type.name == "LINE" else max(8, int(e.length / 0.4))
            pts += [((e @ (i / n)).X, (e @ (i / n)).Y) for i in range(n)]
        return pts

    return unary_union([Polygon(ring(f.outer_wire()), [ring(w) for w in f.inner_wires()]).buffer(0) for f in face.faces()])


def rounded(p, concave: float = 0.0, convex: float = 0.0):
    """Shapely version of smooth()."""
    q = 48
    if concave:
        p = p.buffer(concave, quad_segs=q).buffer(-concave, quad_segs=q)
    if convex:
        p = p.buffer(-convex, quad_segs=q).buffer(convex, quad_segs=q)
    return p


def bar(p, q, width: float):
    from shapely.geometry import LineString
    return LineString([p, q]).buffer(width / 2)


def _arc_fit(ring, tol: float) -> list:
    """Closed polygon ring to a chain of lines and circular arcs within tol (greedy, longest piece first)."""
    import numpy as np

    n = max(60, int(ring.length / 0.25))
    pts = np.array([ring.interpolate(i / n, normalized=True).coords[0] for i in range(n)])

    def fit(i, j):
        q = pts[np.arange(i, j + 1) % n]
        a, b, m = q[0], q[-1], q[len(q) // 2]
        d = b - a
        ln = np.hypot(*d)
        if ln < 1e-6:
            return None
        if np.abs((q[:, 0] - a[0]) * d[1] - (q[:, 1] - a[1]) * d[0]).max() / ln < tol:
            return (a, b)
        try:
            c = np.linalg.solve(2 * np.array([m - a, b - a]), np.array([m @ m - a @ a, b @ b - a @ a]))
        except np.linalg.LinAlgError:
            return None
        r = np.hypot(*(a - c))
        return (a, m, b) if np.abs(np.hypot(*(q - c).T) - r).max() < tol else None

    out, i = [], 0
    while i < n:
        j = min(i + 2, n)
        best = fit(i, j) or (pts[i], pts[j % n])
        step = 4
        while j < n:
            k = min(j + step, n)
            f = fit(i, k) if k - i < 0.45 * n else None
            if f:
                best, j, step = f, k, min(2 * step, 40)
            elif step > 1:
                step = max(1, step // 2)
            else:
                break
        out.append(best)
        i = j
    return out


def arc_faces(p, tol: float = 0.01) -> list[Face]:
    """Faces bounded by exact lines and arcs. (Interpolated splines looked cleaner but OCCT misreads the volume of
    faces they bound by up to 10 %, which would corrupt the mass check.)"""
    from build123d import ThreePointArc

    out = []
    for g in getattr(p, "geoms", [p]):
        wires = []
        for r in (g.exterior, *g.interiors):
            wires.append(Wire([Line(tuple(q[0]), tuple(q[1])) if len(q) == 2 else ThreePointArc(*[tuple(v) for v in q])
                               for q in _arc_fit(r, tol)]))
        out.append(Face(wires[0], wires[1:]))
    return out


def prism(p, height: float, z0: float = 0.0) -> Part:
    out = None
    for f in arc_faces(p):
        e = Pos(0, 0, z0) * extrude(f, amount=height if f.normal_at().Z > 0 else -height)
        out = e if out is None else out + e
    return out
