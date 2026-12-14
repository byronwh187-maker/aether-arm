"""Edge finishing for print files (DFMA pass, ADR-018).

Rules:
- Convex edges: fillet `finish.convex_r` (falls back to half and a quarter where a rib is too thin). Handles,
  rims and outlines stop being sharp; small fillets also stop corners lifting on the bed.
- First-layer edges (in print orientation): chamfer `finish.bed_chamfer` against elephant's foot, so mating
  faces stay true and inserts and bearings still drop in.
- Concave corners are left sharp on purpose: bearing, servo, sled and insert seats must bottom out flush.
  Load-path roots are already rounded in plan by organic.smooth (ADR-011).
- Gear teeth (gripper pinion and rack): first-layer chamfer only, so the involutes are untouched.

Finishing is slow (OCCT tries fillets edge group by edge group), so results are cached by geometry hash.
"""
from __future__ import annotations

import hashlib
import math
from pathlib import Path

from build123d import Location, Part, export_brep, import_brep

from . import organic as og
from .params import P

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / "out" / "cache" / "finish"
FN = P.finish
TEETH_ONLY_CHAMFER = set(FN.chamfer_only)


def _hash(part: Part) -> str:
    tmp = CACHE / "_hash.brep"
    tmp.parent.mkdir(parents=True, exist_ok=True)
    export_brep(part, str(tmp))
    h = hashlib.sha1(tmp.read_bytes() + repr((FN.convex_r, FN.bed_chamfer)).encode()).hexdigest()[:16]
    tmp.unlink()
    return h


def convex_edges(part: Part, edges) -> list:
    out = []
    owner: dict = {}
    for f in part.faces():
        for e in f.edges():
            owner.setdefault(e, []).append(f)
    for e in edges:
        faces = owner.get(e, [])
        if len(faces) != 2:
            continue
        c = e.center()
        try:
            n = faces[0].normal_at(c) + faces[1].normal_at(c)
        except Exception:  # noqa: BLE001, S112 - degenerate faces have no normal; skip the edge
            continue
        if n.length < 1e-6:
            continue
        probe = c + n.normalized() * 0.15
        if not part.is_inside(probe):
            out.append(e)
    return out


def bad_faces(part: Part) -> list:
    """Faces that the mesher can't triangulate (OCCT fillet slivers): they leave holes in STL/3MF meshes."""
    bad = []
    for f in part.faces():
        try:
            _, tris = f.tessellate(0.05, 0.3)
            if not tris:
                bad.append(f)
        except Exception:  # noqa: BLE001
            bad.append(f)
    return bad


def _do_finish(name: str, part: Part, bed_only: bool = False, avoid=()) -> tuple[Part, tuple[int, int, int, int]]:
    zmin = part.bounding_box().min.Z
    out = part
    n_cx = n_f = 0
    if not bed_only and name not in TEETH_ONLY_CHAMFER:
        # fillet first: OCCT accepts more convex edges before the first-layer chamfer exists
        sharp = [e for e in og.sharp_edges(out) if e.center().Z > zmin + 1e-3]
        cx = convex_edges(out, sharp)
        cx = [e for e in cx if all((e.center() - c).length > rad for c, rad in avoid)]
        out, n_f, n_cx = og.break_edges(out, FN.convex_r, edges=cx)
    bed = [e for e in out.edges() if abs(e.center().Z - zmin) < 1e-3 and abs(e.bounding_box().size.Z) < 1e-3]
    out, n_ch, n_bed = og.break_edges(out, FN.bed_chamfer, edges=bed, op="chamfer")
    return out, (n_cx, n_f, n_bed, n_ch)


def finish(name: str, part: Part) -> tuple[Part, dict]:
    """Return the finished part (in print orientation) and stats. Cached by geometry hash. OCCT can crash the
    whole interpreter on some fillets, so the work runs in a child process; if it dies, the part gets the
    first-layer chamfer only and the report says so."""
    import subprocess
    import sys

    key = _hash(part)
    hit = CACHE / f"{name}_{key}.brep"
    stats_file = hit.with_suffix(".txt")
    if not (hit.exists() and stats_file.exists()):
        CACHE.mkdir(parents=True, exist_ok=True)
        src = CACHE / f"_in_{name}.brep"
        export_brep(part, str(src))
        code = ("import sys; sys.path.insert(0, %r)\n"  # noqa: UP031
                "from build123d import import_brep, export_brep\n"
                "from cad import finish as F\n"
                "src = import_brep(%r); name = %r\n"
                "out, st = F._do_finish(name, src); mode = 'full'\n"
                "bad = F.bad_faces(out)\n"
                "if bad:\n"
                "    avoid = [(f.center(), max(f.bounding_box().diagonal, 1.0) + 2.0) for f in bad]\n"
                "    out, st = F._do_finish(name, src, avoid=avoid); mode = 'repaired'\n"
                "    if F.bad_faces(out):\n"
                "        out, st = F._do_finish(name, src, bed_only=True); mode = 'fallback'\n"
                "        if F.bad_faces(out):\n"
                "            out, st = src, (0, 0, 0, 0); mode = 'unfinished'\n"
                "export_brep(out, %r); open(%r, 'w').write(' '.join(map(str, st)) + ' ' + mode)\n"
                ) % (str(ROOT), str(src), name, str(hit), str(stats_file))
        r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=1800, check=False)
        if r.returncode != 0 or not hit.exists():   # the kernel crashed: first-layer chamfer only, else unfinished
            out, st = _do_finish(name, part, bed_only=True)
            mode = "fallback (crash)"
            if bad_faces(out):
                out, st, mode = part, (0, 0, 0, 0), "unfinished (crash)"
            export_brep(out, str(hit))
            stats_file.write_text(" ".join(map(str, st)) + " " + mode.replace(" ", "_"))
        src.unlink(missing_ok=True)
    words = stats_file.read_text().split()
    a, b, c, d = (int(x) for x in words[:4])
    return import_brep(str(hit)), {"convex": a, "filleted": b, "bed": c, "chamfered": d,
                                   "mode": words[4] if len(words) > 4 else "full"}


_ = (math, Location)
