"""Print coupons for the racetrack-bar horn drive: a dummy horn, the bar, the crank end.

The "racetrack bar round both heads" drive on the horn-drive page
(plots/horn_drive.html), as three parts to print and wrench against each other:

    dummy_horn   the X330 horn's face (Ø16, four Ø1.6 pilots on the 12 mm circle,
                 blind) on a 15 mm hex to clamp or put a socket on. Prints hex down.
    bar          one racetrack round two opposite screws: Ø2.1 shank holes through
                 the same 3.4 mm flange as today's hub, Ø3.7 x 1.8 counterbores for
                 the heads, two line widths of wall round them. 5.2 tall, like the
                 hub, so the M2 x 6 tapping screws go 2.6 mm into the horn just as
                 now. Prints base down.
    crank_end    an Ø18 journal end with a straight slot across it, open at both
                 ends so it slides over the bar from the side, on a 15 mm hex.
                 Prints hex down, slot up. One per slot clearance (CLEARANCES,
                 0 (on size) / 0.10 / 0.15 / 0.20 a side), told apart by 1-4 dimples on
                 one half's face: the bar's fit is set by the printer's line
                 widths, so the crank side is the one to vary.

    bar_ac,      the same two with 3 degrees of anti-cam (ANTICAM_DEG): the bar's straight
    crank_end_ac sides and round ends lean out going up from the horn, and the slot's walls
                 with them, a slight dovetail, so the crank can't lift off the bar. Widths
                 are set at the counterbores' floor (the flange's top), where the bar's wall
                 round them is thinnest: two line widths there, more above and below. On
                 size; the bar has a dimple in the middle of its top, the crank one dimple on
                 the other half. Slides on from the side like the plain ones.
    hex_sleeve   joins two 15 mm hexes end to end (two crank ends), so two coupons run back
                 to back take the same torque and the weaker breaks.

In the test the crank's face rests on the dummy horn's face (no 0.5 mm gap as in
the bike, where the frame sets it), so the slot engages the bar's full height.
Nothing holds the crank centred along the slot: keep the two hexes in line.

    python analysis/mechanism/horn_drive_coupons.py              # write docs/cad/horn_coupon.fs
    python analysis/mechanism/horn_drive_coupons.py --stl        # + STLs in traces/horn_drive_coupons/
    python analysis/mechanism/horn_drive_coupons.py --check      # build + measure in Onshape: 1 call
    python analysis/mechanism/horn_drive_coupons.py --push       # the studio: 1 call

Writes the Onshape feature `Horn coupon` (and, with --stl, binary STLs of the same
parts, mm, each standing in its print orientation) (docs/cad/horn_coupon.fs; tabs
`horn_coupon_features` / `horn_coupon` in config/cad/onshape.yaml). Its 45-degree
flares are true cones; the STL steps them in 0.2 mm layers, so its horn and crank
are ~0.1 mm taller and ~1 % fuller. Dimensions from the yamls via
horn_drive.gather(); the print-side choices are the constants below.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.polygon import orient

sys.path.insert(0, str(Path(__file__).resolve().parent))
from horn_drive import ROOT, gather  # noqa: E402

LINE = 0.45          # line width: the bar's wall round each counterbore is two of them
WALLS = 2
HEX_AF = 15.0        # the wrench/clamp hex on the horn's and the crank's far ends
HEX_LEN = 10.0
HORN_T = 3.0         # the dummy horn's disc (the real one is Ø16 x 3)
PILOT_DEPTH = 4.0    # blind: an M2 x 6 reaches 2.6 below the face
CRANK_WEB = 4.0      # solid crank between the slot's roof and the hex
SLOT_TOP = 0.3       # the slot's roof clears the bar's top
SEG = 32             # quarter-circle segments
CLEARANCES = (0.00, 0.10, 0.15, 0.20)   # the crank slot's clearance a side (0 = exactly on size), one crank end each
MARK_D, MARK_DEPTH, MARK_PITCH, MARK_Y = 1.5, 0.6, 2.5, 6.5   # dimples: 1, 2, 3 by clearance
ANTICAM_DEG = 3.0    # the anti-cam pair's lean (horn_drive page: "Bar, solid, anti-cam 3°")
LAYER = 0.2          # the STL steps the leaning walls one layer at a time, as printed
SLEEVE_CLR = 0.2     # the hex sleeve's bore, a side over the 15 mm hex
SLEEVE_DEPTH = 9.0   # each hex goes this far in (the hexes are 10 long); they butt in the middle
SLEEVE_R = 13.0      # Ø26 round outside: 4 mm of wall at the bore's corners


def hexagon(af: float) -> Polygon:
    r = af / 2 / math.cos(math.pi / 6)
    return Polygon([(r * math.cos(k * math.pi / 3), r * math.sin(k * math.pi / 3)) for k in range(6)])


def disc(r: float, x: float = 0.0, y: float = 0.0):
    return Point(x, y).buffer(r, quad_segs=SEG)


def flare(base, r0: float, r1: float, z0: float, step: float = 0.2) -> tuple[list, float]:
    """Layers stepping out from `base` (whose flats are at r0) to a disc of r1 at 45
    degrees, `step` out per `step` up, so a disc over a hex prints without a bare ledge."""
    out, r, z = [], r0, z0
    while r < r1 - 1e-9:
        r = min(r + step, r1)
        out.append((base.union(disc(r)), z, z + step)); z += step
    return out, z


def drill(layers: list, holes, z: float) -> list:
    """Blind holes from the top down to height z: split the layer z falls in, cut above it."""
    out = []
    for g, z0, z1 in layers:
        if z1 <= z + 1e-9:
            out.append((g, z0, z1))
        elif z0 >= z - 1e-9:
            out.append((g.difference(holes), z0, z1))
        else:
            out += [(g, z0, z), (g.difference(holes), z, z1)]
    return out


# ---------------------------------------------------------------- a stack of prisms -> one mesh
def _parts(g):
    return [p for p in getattr(g, "geoms", [g]) if not p.is_empty and p.area > 1e-9]


def _cap(tris: list, g, z: float, up: bool) -> None:
    for p in _parts(g):
        for t in shapely.constrained_delaunay_triangles(p).geoms:
            a = np.array([[x, y, z] for x, y in list(t.exterior.coords)[:3]])
            if (np.cross(a[1] - a[0], a[2] - a[0])[2] > 0) != up:
                a = a[[0, 2, 1]]
            tris.append(a)


def _walls(tris: list, g, z0: float, z1: float) -> None:
    for p in _parts(g):
        p = orient(p, 1.0)            # outside CCW, holes CW: walking a ring, material is on the left
        for ring in [p.exterior, *p.interiors]:
            cs = list(ring.coords)
            for (x0, y0), (x1, y1) in zip(cs[:-1], cs[1:]):
                tris.append(np.array([[x0, y0, z0], [x1, y1, z0], [x1, y1, z1]]))
                tris.append(np.array([[x0, y0, z0], [x1, y1, z1], [x0, y0, z1]]))


def _coords(g) -> list:
    if g.is_empty:
        return []
    if hasattr(g, "geoms"):
        return [c for p in g.geoms for c in _coords(p)]
    if isinstance(g, Polygon):
        return [c for r in [g.exterior, *g.interiors] for c in r.coords]
    return list(g.coords)


def _densify(g, pts: np.ndarray, tol: float = 1e-6):
    """Every ring of `g` with a vertex at each of `pts` lying on it, and each vertex snapped
    to the nearest of `pts`: every cap and wall then shares its vertices exactly with its
    neighbours (no T-junctions, a closed mesh)."""
    def snap(c):
        d = np.hypot(pts[:, 0] - c[0], pts[:, 1] - c[1]); k = int(d.argmin())
        return tuple(pts[k]) if d[k] < 1e-5 else tuple(c)

    def ring(cs):
        out = []
        for a, b in zip(cs[:-1], cs[1:]):
            a, b = np.array(snap(a)), np.array(snap(b))
            out.append(tuple(a))
            ab = b - a; L2 = ab @ ab
            if L2 < 1e-18:
                continue
            t = ((pts - a) @ ab) / L2
            off = np.abs((pts[:, 0] - a[0]) * ab[1] - (pts[:, 1] - a[1]) * ab[0]) / np.sqrt(L2)
            on = (t > 1e-9) & (t < 1 - 1e-9) & (off < tol)
            out += [tuple(pts[k]) for k in np.flatnonzero(on)[np.argsort(t[on])]]
        return out

    polys = [Polygon(ring(list(p.exterior.coords)), [ring(list(h.coords)) for h in p.interiors]) for p in _parts(g)]
    return polys[0] if len(polys) == 1 else shapely.MultiPolygon(polys)


def stack(layers: list) -> np.ndarray:
    """layers: [(outline, z0, z1)], each starting where the last ended."""
    # one shared vertex set: every layer's vertices and where any two outlines cross
    gs = [g for g, _, _ in layers]
    pts = [c for g in gs for c in _coords(g)]
    for i in range(len(gs)):
        for j in range(i + 1, len(gs)):
            pts += _coords(gs[i].boundary.intersection(gs[j].boundary))
    pts = np.unique(np.round(np.array(pts), 9), axis=0)
    D = lambda g: _densify(g, pts) if not g.is_empty and g.area > 1e-9 else g  # noqa: E731
    layers = [(D(g), z0, z1) for g, z0, z1 in layers]
    tris: list = []
    _cap(tris, layers[0][0], layers[0][1], up=False)
    for i, (g, z0, z1) in enumerate(layers):
        _walls(tris, g, z0, z1)
        if i + 1 < len(layers):
            nxt = layers[i + 1][0]
            _cap(tris, D(g.difference(nxt)), z1, up=True)       # ledges facing up
            _cap(tris, D(nxt.difference(g)), z1, up=False)      # overhangs facing down
    _cap(tris, layers[-1][0], layers[-1][2], up=True)
    return np.array(tris)


def volume(t: np.ndarray) -> float:
    return float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)


def write_stl(path: Path, t: np.ndarray, name: str) -> None:
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    with open(path, "wb") as fh:
        fh.write(name.encode()[:80].ljust(80, b" "))
        fh.write(struct.pack("<I", len(t)))
        for nn, tri in zip(n, t):
            fh.write(struct.pack("<12fH", *nn, *tri.reshape(-1), 0))


# ---------------------------------------------------------------- the three parts
def parts() -> dict:
    d = gather()
    hn, hub, cp = d["horn"], d["hub"], d["coupling"]
    pcd = hn["pcd"] / 2
    screws = [(pcd * math.cos(k * math.pi / 2), pcd * math.sin(k * math.pi / 2)) for k in range(hn["hole_n"])]
    pair = [screws[0], screws[2]]
    cbr = hub["cb_d"] / 2
    hw = cbr + WALLS * LINE                       # the bar's half-width
    flange = hub["thickness"] - hub["cb_depth"]
    bar_h = hub["thickness"]
    slot_hw = hw + cp["clr"]

    pilots = shapely.union_all([disc(hn["hole_d"] / 2, x, y) for x, y in screws])
    horn = disc(hn["horn_d"] / 2)
    hexa = hexagon(HEX_AF)
    # hex, a 45-degree step out to the horn's Ø16 (it overhangs the hex's flats), the face
    # one hex all the way up, its corners trimmed in at 45 degrees to the Ø16 horn (steps in only)
    hexr = HEX_AF / 2 / math.cos(math.pi / 6)
    cham, r, zf = [], hexr, HEX_LEN
    while r > hn["horn_d"] / 2 + 1e-9:
        r = max(r - 0.2, hn["horn_d"] / 2)
        cham.append((hexa.intersection(disc(r)), zf, zf + 0.2)); zf += 0.2
    face = hexa.intersection(horn)
    dummy = drill([(hexa, 0, HEX_LEN)] + cham + [(face, zf, zf + HORN_T)], pilots, zf + HORN_T - PILOT_DEPTH)

    track = LineString(pair).buffer(hw, quad_segs=SEG)
    shanks = shapely.union_all([disc(hub["shank_d"] / 2, x, y) for x, y in pair])
    cbs = shapely.union_all([disc(cbr, x, y) for x, y in pair])
    bar = [(track.difference(shanks), 0, flange), (track.difference(cbs), flange, bar_h)]

    R = d["steering"]["upper_r"]
    journal = disc(R)
    fl, zf = flare(hexa, HEX_AF / 2, R, HEX_LEN)
    z1 = zf + CRANK_WEB
    top = z1 + bar_h + SLOT_TOP
    out = {"dummy_horn": dummy, "bar": bar}
    info = {"bar": f"{2 * (pcd + hw):.2f} x {2 * hw:.2f} x {bar_h:.2f} mm; counterbore Ø{2 * cbr:.2f} x {hub['cb_depth']:.2f}, "
                   f"shank Ø{hub['shank_d']:.2f}, wall round the heads {hw - cbr:.2f}",
            "dummy_horn": f"Ø{hn['horn_d']:.1f} x {HORN_T:.1f} face, {hn['hole_n']} x Ø{hn['hole_d']:.2f} pilots "
                          f"{PILOT_DEPTH:.1f} deep on Ø{hn['pcd']:.0f}, hex {HEX_AF:.0f} AF"}
    for k, c in enumerate(CLEARANCES):
        shw = hw + c
        slot = box(-R - 1, -shw, R + 1, shw)
        # k+1 dimples on one half's face tell the clearances apart once printed
        marks = shapely.union_all([disc(MARK_D / 2, x, MARK_Y) for x in mark_xs(k + 1)])
        crank = [(hexa, 0, HEX_LEN)] + fl + [(journal, zf, z1), (journal.difference(slot), z1, top - MARK_DEPTH),
                                             (journal.difference(slot).difference(marks), top - MARK_DEPTH, top)]
        name = f"crank_end_c{round(c * 100):03d}"
        out[name] = crank
        info[name] = (f"Ø{2 * R:.1f}, slot {2 * shw:.2f} wide ({c:.2f} a side) x {bar_h + SLOT_TOP:.2f} deep, "
                      f"{k + 1} dimple{'s' * (k > 0)}, hex {HEX_AF:.0f} AF")
    # ---- the anti-cam pair: everything leans out going up by ANTICAM_DEG, widths set at the
    # flange's top (the counterbores' floor). Stepped a layer at a time, as printed.
    ta = math.tan(math.radians(ANTICAM_DEG))
    half = lambda zb: hw + (zb - flange) * ta        # noqa: E731  the bar's half-width at zb above the horn
    bar_ac = []
    for z0, z1_ in layer_bounds(0.0, bar_h, [flange, bar_h - MARK_DEPTH]):
        zm = (z0 + z1_) / 2
        g = LineString(pair).buffer(half(zm), quad_segs=SEG).difference(shanks if zm < flange else cbs)
        if zm > bar_h - MARK_DEPTH:
            g = g.difference(disc(MARK_D / 2))
        bar_ac.append((g, z0, z1_))
    out["bar_ac"] = bar_ac
    info["bar_ac"] = (f"{ANTICAM_DEG:.1f} deg anti-cam: {2 * half(0):.2f} wide at the horn, {2 * hw:.2f} at the "
                      f"counterbores' floor, {2 * half(bar_h):.2f} at the top; dimple on top")
    mark_ac = disc(MARK_D / 2, 0, -MARK_Y)
    crank = [(hexa, 0, HEX_LEN)] + fl + [(journal, zf, z1)]
    for z0, z1_ in layer_bounds(z1, top, [top - MARK_DEPTH]):
        zm = (z0 + z1_) / 2
        shw = half(top - zm)                           # the bar's height here, from the crank's face
        g = journal.difference(box(-R - 1, -shw, R + 1, shw))
        crank.append((g.difference(mark_ac) if zm > top - MARK_DEPTH else g, z0, z1_))
    out["crank_end_ac"] = crank
    info["crank_end_ac"] = (f"Ø{2 * R:.1f}, on size, slot {2 * half(0):.2f} wide at the face, {2 * half(bar_h + SLOT_TOP):.2f} "
                            f"at the roof, {bar_h + SLOT_TOP:.2f} deep; one dimple on the other half")
    # ---- the hex sleeve
    bore = hexagon(HEX_AF + 2 * SLEEVE_CLR)
    out["hex_sleeve"] = [(disc(SLEEVE_R).difference(bore), 0, 2 * SLEEVE_DEPTH)]
    info["hex_sleeve"] = (f"Ø{2 * SLEEVE_R:.0f} x {2 * SLEEVE_DEPTH:.0f}, hex bore {HEX_AF + 2 * SLEEVE_CLR:.1f} AF through; "
                          f"print solid")
    return out, info


def layer_bounds(z0: float, z1: float, cuts: list) -> list:
    """Layers LAYER thick from z1 down to z0 (the last one may be thinner), also split at `cuts`."""
    zs = {round(z0, 6), round(z1, 6)} | {round(c, 6) for c in cuts if z0 < c < z1}
    k = 1
    while z1 - k * LAYER > z0 + 1e-6:
        zs.add(round(z1 - k * LAYER, 6)); k += 1
    zs = sorted(zs)
    return list(zip(zs[:-1], zs[1:]))


def mark_xs(n: int) -> list:
    return [(i - (n - 1) / 2) * MARK_PITCH for i in range(n)]


def dims() -> dict:
    """The numbers both outputs (STL, FeatureScript) are built from."""
    d = gather()
    hn, hub = d["horn"], d["hub"]
    cbr = hub["cb_d"] / 2
    return {"pcd": hn["pcd"] / 2, "pilot_r": hn["hole_d"] / 2, "horn_r": hn["horn_d"] / 2,
            "cbr": cbr, "hw": cbr + WALLS * LINE, "shank_r": hub["shank_d"] / 2,
            "flange": hub["thickness"] - hub["cb_depth"], "bar_h": hub["thickness"],
            "R": d["steering"]["upper_r"], "ta": math.tan(math.radians(ANTICAM_DEG))}


# ---------------------------------------------------------------- the same parts as FeatureScript
FS_PATH = ROOT / "docs" / "cad" / "horn_coupon.fs"
GAP = 26.0       # parts laid out along X, this far apart


def featurescript() -> str:
    """One custom feature, `Horn coupon`, no dialog: the dummy horn, the bar and one crank
    end per clearance, side by side along X, each standing in its print orientation. The
    45-degree flares are true cones here (the STL steps them in 0.2 mm layers)."""
    m = dims()
    n = lambda v: f"{v:.4f}"  # noqa: E731
    hexr = HEX_AF / 2 / math.cos(math.pi / 6)
    hz = HEX_LEN
    hch = hexr - m["horn_r"]                         # the horn's corner chamfer: height = run, at 45
    htop = hz + hch + HORN_T
    cf = m["R"] - HEX_AF / 2
    z1 = hz + cf + CRANK_WEB
    top = z1 + m["bar_h"] + SLOT_TOP
    body = []
    add = body.append
    # the dummy horn: ONE hex all the way up, its corners (r 8.66, past the Ø16 horn) trimmed
    # in at 45 degrees to Ø16 for the top HORN_T -- the outline only ever steps in, never out
    # again. Its face is the hex inside Ø16: round where the corners were, flat at r 7.5.
    x = -GAP
    add(f'hexPrism(context, id + "horn" + "hex", {n(x)}, 0, {n(htop)});')
    add(f'cyl(context, id + "hornEnv" + "base", {n(x)}, 0, -0.1, {n(hz)}, {n(hexr + 1)});')
    add(f'fCone(context, id + "hornEnv" + "cham", {{"bottomCenter": vector({n(x)}, 0, {n(hz)}) * millimeter, '
        f'"topCenter": vector({n(x)}, 0, {n(hz + hch)}) * millimeter, "bottomRadius": {n(hexr)} * millimeter, '
        f'"topRadius": {n(m["horn_r"])} * millimeter}});')
    add(f'cyl(context, id + "hornEnv" + "face", {n(x)}, 0, {n(hz + hch)}, {n(htop + 0.1)}, {n(m["horn_r"])});')
    add('opBoolean(context, id + "hornEnvU", {"tools": qBodyType(qCreatedBy(id + "hornEnv", EntityType.BODY), BodyType.SOLID), '
        '"operationType": BooleanOperationType.UNION});')
    add('opBoolean(context, id + "hornI", {"tools": qBodyType(qUnion([qCreatedBy(id + "horn", EntityType.BODY), '
        'qCreatedBy(id + "hornEnv", EntityType.BODY), qCreatedBy(id + "hornEnvU", EntityType.BODY)]), BodyType.SOLID), '
        '"operationType": BooleanOperationType.INTERSECTION});')
    for i in range(4):
        a = i * math.pi / 2
        add(f'cyl(context, id + "hornCut" + "p{i}", {n(x + m["pcd"] * math.cos(a))}, {n(m["pcd"] * math.sin(a))}, '
            f'{n(htop - PILOT_DEPTH)}, {n(htop + 0.1)}, {n(m["pilot_r"])});')
    add('part(context, id, "horn", "dummy horn");')
    # the bar
    p, hw = m["pcd"], m["hw"]
    # (a parent id's operations must be contiguous in the history: all the bar's pieces, then its cutters)
    for s, sx in (("a", -p), ("b", p)):
        add(f'cyl(context, id + "bar" + "end{s}", {n(sx)}, 0, 0, {n(m["bar_h"])}, {n(hw)});')
    add(f'fCuboid(context, id + "bar" + "mid", {{"corner1": vector({n(-p)}, {n(-hw)}, 0) * millimeter, '
        f'"corner2": vector({n(p)}, {n(hw)}, {n(m["bar_h"])}) * millimeter}});')
    for s, sx in (("a", -p), ("b", p)):
        add(f'cyl(context, id + "barCut" + "shank{s}", {n(sx)}, 0, -0.1, {n(m["bar_h"] + 0.1)}, {n(m["shank_r"])});')
        add(f'cyl(context, id + "barCut" + "cb{s}", {n(sx)}, 0, {n(m["flange"])}, {n(m["bar_h"] + 0.1)}, {n(m["cbr"])});')
    add('part(context, id, "bar", "bar");')
    # the crank ends, one per clearance
    for k, c in enumerate(CLEARANCES):
        x = (k + 1) * GAP
        tag = f"crank{k}"
        shw = hw + c
        # the hex runs on up through the 45-degree bevel, so the outline only ever grows
        add(f'hexPrism(context, id + "{tag}" + "hex", {n(x)}, 0, {n(hz + cf)});')
        add(f'fCone(context, id + "{tag}" + "flare", {{"bottomCenter": vector({n(x)}, 0, {n(hz)}) * millimeter, '
            f'"topCenter": vector({n(x)}, 0, {n(hz + cf)}) * millimeter, "bottomRadius": {n(HEX_AF / 2)} * millimeter, '
            f'"topRadius": {n(m["R"])} * millimeter}});')
        add(f'cyl(context, id + "{tag}" + "journal", {n(x)}, 0, {n(hz + cf)}, {n(top)}, {n(m["R"])});')
        add(f'fCuboid(context, id + "{tag}Cut" + "slot", {{"corner1": vector({n(x - m["R"] - 1)}, {n(-shw)}, {n(z1)}) * millimeter, '
            f'"corner2": vector({n(x + m["R"] + 1)}, {n(shw)}, {n(top + 0.1)}) * millimeter}});')
        for j, mx in enumerate(mark_xs(k + 1)):
            add(f'cyl(context, id + "{tag}Cut" + "mark{j}", {n(x + mx)}, {n(MARK_Y)}, {n(top - MARK_DEPTH)}, {n(top + 0.1)}, {n(MARK_D / 2)});')
        label = "crank end, on size" if c == 0 else f"crank end, {c:.2f} a side"
        add(f'part(context, id, "{tag}", "{label}");')
    # the anti-cam bar: cones at the round ends, a trapezoid prism between, all leaning out
    # going up by ANTICAM_DEG; widths set at the flange's top
    x = 5 * GAP
    fl_, bh, ta = m["flange"], m["bar_h"], m["ta"]
    h0, h1 = hw - fl_ * ta, hw + (bh - fl_) * ta
    for s, sx in (("a", -p), ("b", p)):
        add(f'fCone(context, id + "barAC" + "end{s}", {{"bottomCenter": vector({n(x + sx)}, 0, 0) * millimeter, '
            f'"topCenter": vector({n(x + sx)}, 0, {n(bh)}) * millimeter, "bottomRadius": {n(h0)} * millimeter, '
            f'"topRadius": {n(h1)} * millimeter}});')
    add(f'trapX(context, id + "barAC" + "mid", {n(x - p)}, {n(x + p)}, [{n(-h0)}, 0, {n(h0)}, 0, {n(h1)}, {n(bh)}, {n(-h1)}, {n(bh)}]);')
    for s, sx in (("a", -p), ("b", p)):
        add(f'cyl(context, id + "barACCut" + "shank{s}", {n(x + sx)}, 0, -0.1, {n(bh + 0.1)}, {n(m["shank_r"])});')
        add(f'cyl(context, id + "barACCut" + "cb{s}", {n(x + sx)}, 0, {n(fl_)}, {n(bh + 0.1)}, {n(m["cbr"])});')
    add(f'cyl(context, id + "barACCut" + "mark", {n(x)}, 0, {n(bh - MARK_DEPTH)}, {n(bh + 0.1)}, {n(MARK_D / 2)});')
    add(f'part(context, id, "barAC", "bar, {ANTICAM_DEG:.0f} deg anti-cam");')
    # the anti-cam crank end: on size, its slot leaning with the bar (narrowest at the face)
    x = 6 * GAP
    sh_face, sh_roof = hw - fl_ * ta, hw + (bh + SLOT_TOP - fl_) * ta
    add(f'hexPrism(context, id + "crankAC" + "hex", {n(x)}, 0, {n(hz + cf)});')
    add(f'fCone(context, id + "crankAC" + "flare", {{"bottomCenter": vector({n(x)}, 0, {n(hz)}) * millimeter, '
        f'"topCenter": vector({n(x)}, 0, {n(hz + cf)}) * millimeter, "bottomRadius": {n(HEX_AF / 2)} * millimeter, '
        f'"topRadius": {n(m["R"])} * millimeter}});')
    add(f'cyl(context, id + "crankAC" + "journal", {n(x)}, 0, {n(hz + cf)}, {n(top)}, {n(m["R"])});')
    add(f'trapX(context, id + "crankACCut" + "slot", {n(x - m["R"] - 1)}, {n(x + m["R"] + 1)}, '
        f'[{n(-sh_roof)}, {n(z1)}, {n(sh_roof)}, {n(z1)}, {n(sh_face - 0.1 * ta)}, {n(top + 0.1)}, {n(-sh_face + 0.1 * ta)}, {n(top + 0.1)}]);')
    add(f'cyl(context, id + "crankACCut" + "mark", {n(x)}, {n(-MARK_Y)}, {n(top - MARK_DEPTH)}, {n(top + 0.1)}, {n(MARK_D / 2)});')
    add(f'part(context, id, "crankAC", "crank end, on size, {ANTICAM_DEG:.0f} deg anti-cam");')
    # the hex sleeve
    x = 7 * GAP
    add(f'cyl(context, id + "sleeve" + "body", {n(x)}, 0, 0, {n(2 * SLEEVE_DEPTH)}, {n(SLEEVE_R)});')
    add(f'hexPrismR(context, id + "sleeveCut" + "bore", {n(x)}, -0.1, {n(2 * SLEEVE_DEPTH + 0.1)}, '
        f'{n((HEX_AF / 2 + SLEEVE_CLR) / math.cos(math.pi / 6))});')
    add('part(context, id, "sleeve", "hex sleeve");')
    inner = "\n        ".join(body)
    helpers = f"""
        const hexPrism = function(ctx is Context, hid is Id, x is number, z0 is number, z1 is number)
        {{
            const sk = newSketchOnPlane(ctx, hid + "sk", {{"sketchPlane": plane(vector(x, 0, z0) * millimeter, vector(0, 0, 1))}});
            skRegularPolygon(sk, "hex", {{"center": vector(0, 0) * millimeter, "firstVertex": vector({n(hexr)}, 0) * millimeter, "sides": 6}});
            skSolve(sk);
            opExtrude(ctx, hid + "ex", {{"entities": qSketchRegion(hid + "sk"), "direction": vector(0, 0, 1),
                                           "endBound": BoundingType.BLIND, "endDepth": (z1 - z0) * millimeter}});
            opDeleteBodies(ctx, hid + "del", {{"entities": qCreatedBy(hid + "sk")}});
        }};
        const hexPrismR = function(ctx is Context, hid is Id, x is number, z0 is number, z1 is number, r is number)
        {{
            const sk = newSketchOnPlane(ctx, hid + "sk", {{"sketchPlane": plane(vector(x, 0, z0) * millimeter, vector(0, 0, 1))}});
            skRegularPolygon(sk, "hex", {{"center": vector(0, 0) * millimeter, "firstVertex": vector(r, 0) * millimeter, "sides": 6}});
            skSolve(sk);
            opExtrude(ctx, hid + "ex", {{"entities": qSketchRegion(hid + "sk"), "direction": vector(0, 0, 1),
                                           "endBound": BoundingType.BLIND, "endDepth": (z1 - z0) * millimeter}});
            opDeleteBodies(ctx, hid + "del", {{"entities": qCreatedBy(hid + "sk")}});
        }};
        // a prism along X from x0 to x1 over a quadrilateral in the YZ plane: c = [y0, z0, y1, z1, ...]
        const trapX = function(ctx is Context, hid is Id, x0 is number, x1 is number, c is array)
        {{
            const sk = newSketchOnPlane(ctx, hid + "sk", {{"sketchPlane": plane(vector(x0, 0, 0) * millimeter, vector(1, 0, 0), vector(0, 1, 0))}});
            skPolyline(sk, "quad", {{"points": [vector(c[0], c[1]) * millimeter, vector(c[2], c[3]) * millimeter,
                                                vector(c[4], c[5]) * millimeter, vector(c[6], c[7]) * millimeter,
                                                vector(c[0], c[1]) * millimeter]}});
            skSolve(sk);
            opExtrude(ctx, hid + "ex", {{"entities": qSketchRegion(hid + "sk"), "direction": vector(1, 0, 0),
                                           "endBound": BoundingType.BLIND, "endDepth": (x1 - x0) * millimeter}});
            opDeleteBodies(ctx, hid + "del", {{"entities": qCreatedBy(hid + "sk")}});
        }};
        const cyl = function(ctx is Context, hid is Id, x is number, y is number, z0 is number, z1 is number, r is number)
        {{
            fCylinder(ctx, hid, {{"bottomCenter": vector(x, y, z0) * millimeter, "topCenter": vector(x, y, z1) * millimeter,
                                    "radius": r * millimeter}});
        }};
        // union a part's pieces, subtract its cutters (ids <tag>Cut...), name it
        const part = function(ctx is Context, hid is Id, tag is string, label is string)
        {{
            // the part's body, whichever of its own, union or subtract operations it is attributed to
            const q = qBodyType(qUnion([qCreatedBy(hid + tag, EntityType.BODY), qCreatedBy(hid + (tag ~ "U"), EntityType.BODY),
                                        qCreatedBy(hid + (tag ~ "S"), EntityType.BODY), qCreatedBy(hid + (tag ~ "Env"), EntityType.BODY),
                                        qCreatedBy(hid + (tag ~ "EnvU"), EntityType.BODY), qCreatedBy(hid + (tag ~ "I"), EntityType.BODY)]),
                                BodyType.SOLID);
            if (size(evaluateQuery(ctx, q)) > 1)
                opBoolean(ctx, hid + (tag ~ "U"), {{"tools": q, "operationType": BooleanOperationType.UNION}});
            const cuts = qBodyType(qCreatedBy(hid + (tag ~ "Cut"), EntityType.BODY), BodyType.SOLID);
            opBoolean(ctx, hid + (tag ~ "S"), {{"targets": q, "tools": cuts, "operationType": BooleanOperationType.SUBTRACTION}});
            setProperty(ctx, {{"entities": q, "propertyType": PropertyType.NAME, "value": label}});
        }};"""
    return helpers, inner


def studio_text() -> str:
    helpers, inner = featurescript()
    return f"""FeatureScript 3044;
import(path : "onshape/std/geometry.fs", version : "3044.0");

/* GENERATED, do not hand-edit: the next push overwrites the whole studio.
 *   python analysis/mechanism/horn_drive_coupons.py --push
 * Print coupons for the racetrack-bar horn drive: a dummy horn, the bar, and a
 * crank end per slot clearance ({", ".join(f"{c:.2f}" for c in CLEARANCES)} mm a side; 1-4 dimples, tightest first);
 * the bar and an on-size crank end with {ANTICAM_DEG:.0f} deg of anti-cam; a hex sleeve joining two crank ends.
 * Dimensions from the yamls via analysis/mechanism/horn_drive.py gather(). */

annotation {{ "Feature Type Name" : "Horn coupon" }}
export const hornCoupon = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {{
    }}
    {{{helpers}
        {inner}
    }});
"""


def check_script() -> str:
    """The feature's body as ONE bare function: build everything, then print each named
    part's volume and box. One billable call."""
    helpers, inner = featurescript()
    return f"""function(context is Context, queries)
{{
    const id = newId() + "coupon";{helpers}
        {inner}
    for (var b in evaluateQuery(context, qBodyType(qCreatedBy(id, EntityType.BODY), BodyType.SOLID)))
    {{
        const bb = evBox3d(context, {{"topology": b}});
        println("PART|" ~ getProperty(context, {{"entity": b, "propertyType": PropertyType.NAME}}) ~ "|"
                ~ toString(roundToPrecision(evVolume(context, {{"entities": b}}) / millimeter ^ 3, 2)) ~ "|"
                ~ toString(roundToPrecision((bb.maxCorner[0] - bb.minCorner[0]) / millimeter, 2)) ~ "|"
                ~ toString(roundToPrecision((bb.maxCorner[1] - bb.minCorner[1]) / millimeter, 2)) ~ "|"
                ~ toString(roundToPrecision((bb.maxCorner[2] - bb.minCorner[2]) / millimeter, 2)));
    }}
}}"""


def lint(text: str) -> list:
    bad = []
    for o, c in ("()", "[]", "{}"):
        if text.count(o) != text.count(c):
            bad.append(f"unbalanced {o}{c}: {text.count(o)} vs {text.count(c)}")
    import re
    for w in ("box", "case"):
        if re.search(rf"\b(var|const)\s+{w}\b", text):
            bad.append(f"variable named the reserved word {w!r}")
    return bad


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stl", nargs="?", type=Path, const=ROOT / "traces" / "horn_drive_coupons", default=None,
                    metavar="DIR", help="also write STLs (default dir traces/horn_drive_coupons); the parts "
                                        "are exported from Onshape, so this is only a fallback")
    ap.add_argument("--check", action="store_true", help="build it in Onshape's `check` tab and measure: ONE call")
    ap.add_argument("--print-check", action="store_true", help="print the check script, spend nothing")
    ap.add_argument("--push", action="store_true", help="push the studio to the `horn_coupon_features` tab: ONE call")
    ap.add_argument("--insert", action="store_true",
                    help="insert `Horn coupon` into the `horn_coupon` tab, ONCE ever (one call after --push)")
    a = ap.parse_args()
    layers, info = parts()
    for name in layers:
        print(f"{name:18s} {info[name]}")
    if a.stl:
        a.stl.mkdir(parents=True, exist_ok=True)
        for name, ls in layers.items():
            t = stack(ls)
            want = sum(g.area * (z1 - z0) for g, z0, z1 in ls)
            write_stl(a.stl / f"{name}.stl", t, f"horn_drive coupon {name}")
            print(f"  {name}.stl: {len(t)} triangles, volume {volume(t):.1f} mm^3 (layers {want:.1f})")
        print(f"wrote {a.stl}")

    text = studio_text()
    FS_PATH.write_text(text)
    print(f"wrote {FS_PATH.relative_to(ROOT)}")
    problems = lint(text) + lint(check_script())
    if problems:
        raise SystemExit("lint: " + "; ".join(problems))
    if a.print_check:
        print(check_script())
    if not (a.check or a.push or a.insert):
        return 0
    from aow_sim.cad import onshape
    if a.check:
        reply = onshape.eval_featurescript(check_script(), onshape.resolve(None, "check"))
        for line in onshape.notice_lines(reply):
            print(line)
        console = reply.get("console") or ""
        rows = [r.split("|")[1:] for r in console.splitlines() if r.startswith("PART|")]
        for r in rows:
            print("  {:28s} volume {:>9s} mm^3, box {} x {} x {}".format(*r))
        if len(rows) != 5 + len(CLEARANCES) or any(l.startswith("[ERROR") for l in onshape.notice_lines(reply)):
            raise SystemExit("check FAILED -- not pushing")
    if a.push:
        reply = onshape.push_feature_studio(text, onshape.resolve("horn_coupon_features", "horn_coupon_features"))
        print("pushed", {k: reply.get(k) for k in ("sourceMicroversion", "libraryVersion") if k in reply})
    if a.insert:
        # ONCE EVER: done 2026-11-28 (config/cad/onshape.yaml `features.horn_coupon`); a push is
        # enough after that. No `mv`: the push's is the DOCUMENT microversion, which the insert
        # now refuses, so insert_custom_feature reads the studio element's own (two calls).
        r = onshape.insert_custom_feature(onshape.resolve("horn_coupon", "horn_coupon"),
                                          onshape.resolve("horn_coupon_features", "horn_coupon_features"),
                                          "hornCoupon", "Horn coupon", {})
        f = r.get("feature", {}).get("message", {})
        print("inserted", f.get("featureId"), f.get("nodeId"), onshape.feature_states(r))
    print(onshape.budget_line())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
