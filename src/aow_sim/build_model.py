"""Parametric MJCF builder: config/bike_params.yaml -> MuJoCo model.

Two variants from the same parameters:
  full    — the whole bike (chassis freejoint, steering, front wheel, AOW).
  testbed — the omni wheel + drive input shafts on a stand welded to the world,
            mirroring the physical system-ID rig.

Modeling scheme (see docs/plans/mujoco-modeling-decisions.md):
  - 8 roller axles, each with two truncated-cone convex meshes; axle spin is
    coupled to the ring-vs-hub relative angle by joint equality constraints.
  - The toy gearbox is pure kinematics: fixed tendons + tendon equality map the
    two input shafts to hub and ring rotation via a 2x2 mixing matrix.
  - Only {rollers, tire, training wheels} <-> floor make contact:
    floor contype=1 conaffinity=2, dynamic contact geoms contype=2 conaffinity=1
    (so dynamic geoms never collide with each other), everything else 0/0.
"""

from __future__ import annotations

import argparse
import math
import re
import weakref
from pathlib import Path

import mujoco
import numpy as np
import yaml

from . import drivetrain_model, gearbox_friction, geometry
# Re-exported: params loading is MuJoCo-free so the Pi can use it (params.py).
from .params import DEFAULT_PARAMS, _normalize, drive_servo, load_params, wing_hub_mass  # noqa: F401


FLOOR_CONTYPE, FLOOR_CONAFF = 1, 2
_FLOOR_ALPHA = 1.0     # opaque. 0.75 was tried to see the dial through the
                       #   floor; it also disables shadow receipt in MuJoCo,
                       #   and the real fix was putting the dial, grid and pen
                       #   ON the surface rather than seeing through it.
FLOOR_GRID_M = 0.25   # default metres per checker square; override with
                      #   sim.floor_grid_m (record.py exposes --grid)
DYN_CONTYPE, DYN_CONAFF = 2, 1
# The righting module's two BLADES also see EACH OTHER, through a bit nothing
# else carries: their toes meeting is the mechanism's end stop (~130 deg,
# righting.module.blade_file). Everything else about them is DYN: the floor
# yes, the bike's own parts no.
BLADE_BIT = 16
BLADE_CONTYPE, BLADE_CONAFF = DYN_CONTYPE | BLADE_BIT, DYN_CONAFF | BLADE_BIT
# Hockey extras (build_model(..., hockey=True)). The base 2-bit scheme lets
# dynamic geoms touch only the floor; the ball needs to touch floor + stick +
# wheels (a wheel strike is physical, so it can be detected and penalized) while
# the bike's own dynamic geoms still never self-collide. Two more bits do it:
#   ball  contype 4, conaff 1|2|8 = 11  -> sees floor(1), dyn wheels(2), stick(8)
#   stick contype 8, conaff 1|4  =  5   -> sees floor(1), ball(4)
BALL_CONTYPE, BALL_CONAFF = 4, FLOOR_CONTYPE | DYN_CONTYPE | 8   # = 11
STICK_CONTYPE, STICK_CONAFF = 8, FLOOR_CONTYPE | BALL_CONTYPE     # = 5

INTEGRATORS = {
    "euler": mujoco.mjtIntegrator.mjINT_EULER,
    "implicit": mujoco.mjtIntegrator.mjINT_IMPLICIT,
    "implicitfast": mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
    "rk4": mujoco.mjtIntegrator.mjINT_RK4,
}
CONES = {
    "pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL,
    "elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC,
}


def _shoelace(pts) -> float:
    """Signed area of a closed 2-D polygon."""
    x, y = np.asarray(pts, float).T
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def _convex_pieces(pts) -> list[list[int]]:
    """A simple polygon cut into convex pieces along chords between its own
    vertices: each piece is a sorted list of vertex indices. Repeatedly takes
    the first reflex vertex and the inside chord from it that leaves the
    fewest reflex vertices (then the shortest). MuJoCo collides a mesh as its
    convex hull, so a non-convex blade outline has to be split. On V2's six
    points it gives the two hand-picked pieces it replaced (blade 0 1 4 5,
    toe 1 2 3 4), so V2's model is unchanged."""
    P = np.asarray(pts, float)
    sgn = np.sign(_shoelace(P))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def reflex(poly):
        m = len(poly)
        return [k for k in range(m)
                if sgn * cross(P[poly[k - 1]], P[poly[k]], P[poly[(k + 1) % m]]) < -1e-9]

    def inside(poly, i, j):
        """The chord P[i]-P[j] runs inside `poly`: crosses no edge, and its
        midpoint is inside."""
        a, b = P[i], P[j]
        m = len(poly)
        for k in range(m):
            u, v = poly[k], poly[(k + 1) % m]
            if {u, v} & {i, j}:
                continue
            d1, d2 = cross(a, b, P[u]), cross(a, b, P[v])
            d3, d4 = cross(P[u], P[v], a), cross(P[u], P[v], b)
            if d1 * d2 <= 0 and d3 * d4 <= 0:
                return False
        mid, hit = 0.5 * (a + b), False
        for k in range(m):
            u, v = P[poly[k]], P[poly[(k + 1) % m]]
            if (u[1] > mid[1]) != (v[1] > mid[1]) and \
                    mid[0] < u[0] + (mid[1] - u[1]) * (v[0] - u[0]) / (v[1] - u[1]):
                hit = not hit
        return hit
    todo, done = [list(range(len(P)))], []
    while todo:
        poly = todo.pop()
        r = reflex(poly)
        if not r:
            done.append(sorted(poly))
            continue
        k, m, best = r[0], len(poly), None
        for j in range(m):
            if j in (k, (k - 1) % m, (k + 1) % m) or not inside(poly, poly[k], poly[j]):
                continue
            A = [poly[(k + q) % m] for q in range((j - k) % m + 1)]
            B = [poly[(j + q) % m] for q in range((k - j) % m + 1)]
            score = (len(reflex(A)) + len(reflex(B)), float(np.linalg.norm(P[poly[k]] - P[poly[j]])))
            if best is None or score < best[0]:
                best = (score, A, B)
        if best is None:
            raise ValueError("blade outline could not be cut into convex pieces "
                             "(is it a simple polygon?)")
        todo += [best[1], best[2]]
    return sorted(done)


def _prism_mesh(spec: mujoco.MjSpec, name: str, outline, across) -> str:
    """A side-view outline extruded across the bike, as a closed mesh in the
    chassis frame: `outline` [(x, z)] [m], a simple polygon, `across` [y0, y1]
    [m]. Triangulated through `_convex_pieces` (each piece a fan), so it may
    be non-convex; its inertia is MuJoCo's EXACT one for that solid. For
    inertia and looks only -- a mesh COLLIDES as its convex hull."""
    P = np.asarray(outline, float)
    if _shoelace(P) < 0:                   # counter-clockwise in (x, z)
        P = P[::-1]
    n = len(P)
    y0, y1 = sorted(float(v) for v in across)
    vert = [[x, y0, z] for x, z in P] + [[x, y1, z] for x, z in P]
    face = []
    for piece in _convex_pieces(P):
        for a, b in zip(piece[1:-1], piece[2:]):
            face += [[piece[0], a, b], [n + piece[0], n + b, n + a]]   # -y cap, +y cap
    for i in range(n):
        j = (i + 1) % n
        face += [[i, n + j, j], [i, n + i, n + j]]
    mesh = spec.add_mesh(name=name)
    mesh.uservert = np.asarray(vert, float).flatten()
    mesh.userface = np.asarray(face, np.int32).flatten()
    mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT
    return name


def _quat_z_to(v) -> np.ndarray:
    """Quaternion (w,x,y,z) rotating local +Z onto direction v."""
    v = np.asarray(v, dtype=float)
    v = v / np.linalg.norm(v)
    z = np.array([0.0, 0.0, 1.0])
    c = float(z @ v)
    if c > 1 - 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])
    if c < -1 + 1e-12:
        return np.array([0.0, 1.0, 0.0, 0.0])
    axis = np.cross(z, v)
    axis /= np.linalg.norm(axis)
    half = np.arccos(c) / 2
    return np.concatenate([[np.cos(half)], np.sin(half) * axis])


_Y_AXIS_QUAT = _quat_z_to([0, 1, 0])  # for cylinders/wheels whose axis is bike-lateral


def _contact_friction(sim: dict) -> list[float]:
    return [sim["friction_sliding"], sim["friction_torsional"], 0.0001]


# The three things that actually touch the ground, and which have no business
# sharing one contact: compliant rollers, a front tire whose contact carries
# the odometry estimator's whole lateral channel (both rubbery to the touch,
# material unknown; the 10-01 dial reads them alike, 0.36 mm at 26.7 N), and
# rigid printed righting parts that arrive as an impact.
#
# HOW A PART GETS ITS OWN CONTACT. MuJoCo combines a contact pair by rule:
# `solref`/`solimp` by solmix-weighted average, `friction` by elementwise MAX
# (both verified 2026-09-09). Neither lets a soft geom win against a hard one --
# an average is not the softer value. `geom_priority` is the knob that does: when
# two geoms differ in priority, the HIGHER one dictates every contact parameter
# and no combination happens at all. So each part below is given priority 1
# against the floor's 0.
#
# THIS IS CURRENTLY A BIT-EXACT NO-OP, DELIBERATELY. With every part resolving
# to the same global values, dictation and combination agree -- max(x, x) == x
# and avg(x, x) == x -- so the physics is unchanged and `plant_digest` does not
# move. `tests/test_contact_parts.py` pins both halves.
#
# OVERRIDES ARE OPTIONAL AND ABSENT FROM bike_params.yaml ON PURPOSE. Adding a
# `sim.contact_parts` block moves `plant_digest`, which makes every export in
# moves/ provisional -- so the block stays unwritten until someone means it. The
# code path exists now; the physics change is a separate, deliberate act.
#
#     sim:
#       contact_parts:
#         front_tire:  {solref: [0.002, 1.0], friction_sliding: 1.3}
#         righting:    {solref: [0.001, 1.0]}
# rear_tire: the no-diff bike's plain rear tyre (a variant; no-diff-bike.md).
CONTACT_PARTS = ("roller", "front_tire", "righting", "rear_tire")


def _part_contact(sim: dict, part: str) -> dict:
    """Contact kwargs for one ground-touching part.

    Returns the global values unless `sim.contact_parts.<part>` overrides them,
    plus `priority=1` so the part dictates the contact rather than averaging
    into it. `part` must be one of CONTACT_PARTS -- an unknown name is a typo
    that would otherwise silently fall back to the globals and look like it
    worked.
    """
    if part not in CONTACT_PARTS:
        raise KeyError(f"{part!r} is not a contact part; expected one of "
                       f"{CONTACT_PARTS}")
    over = (sim.get("contact_parts") or {}).get(part) or {}
    friction = list(_contact_friction(sim))
    if "friction_sliding" in over:
        friction[0] = over["friction_sliding"]
    if "friction_torsional" in over:
        friction[1] = over["friction_torsional"]
    condim = sim["condim"]
    if "friction_rolling" in over:
        # rolling resistance [m] needs the full cone; the part's priority
        # makes its condim the contact's
        friction[2] = over["friction_rolling"]
        condim = 6
    return {
        "condim": condim,
        "friction": friction,
        "solref": list(over.get("solref", sim["contact_solref"])),
        "priority": 1,
    }


# The print materials' ASA orange (#F57517; ASA, not TPU: user, 11-03): two
# quarters of the front wheel's spoke cover, the rollcage rings, one swing wing. Viewing only: rgba
# is in no digest.
ASA_ORANGE = [0xF5 / 255, 0x75 / 255, 0x17 / 255, 1]
# The pop blue ASA (#008DC3): the spoke cover's other two quarters, the
# other wing.
POP_BLUE = [0x00 / 255, 0x8D / 255, 0xC3 / 255, 1]
# The rear hub (2026-10-10, user: it was pop blue, and read as part of the
# rollers' pattern).
HUB_BLACK = [0.08, 0.08, 0.08, 1]
# The rollers' quarters (user, 2026-10-19): two greys instead of orange and
# blue, so the rear wheel reads as one wheel and the rollers' spin is a hint.
ROLLER_LIGHT = [0.70, 0.71, 0.73, 1]
ROLLER_DARK = [0.38, 0.39, 0.41, 1]
# The front tyre (user, 2026-10-19): black, drawn as the collision mesh
# itself, with a quartered orange/blue "spoke cover" inside it.
TIRE_BLACK = [0.07, 0.07, 0.07, 1]
# The spoke cover's radius as a fraction of the tyre's, and how far it stands
# proud of each flat sidewall so it never z-fights the black. A look, not a
# measurement: the band outside it is what reads as the tyre.
SPOKE_COVER_FRAC = 0.70
SPOKE_COVER_PROUD = 0.0003
# The v2 rollcage's rings (user, 2026-10-19): cad.bike_v2.rollcage's, 15 deep
# along x and 10 thick radially, 270 deg with the opening at the bottom
# (clear of the wheels), the two ends rounded. The CAD's end caps and sheet
# are not fitted (user, 11-03), so nothing is drawn between the rings.
# config/cad/bike_v2_cad.yaml's rollcage depth / wall / opening_deg are the
# source. They are the rings' contact and mass shape, but not params: the
# CAD holds them, as it holds the frame parts' shapes.
ROLLCAGE_DEPTH = 0.015
ROLLCAGE_WALL = 0.010
ROLLCAGE_OPENING_DEG = 90.0
# See-through (user, 2026-10-19), so what is inside still shows.
ROLLCAGE_ALPHA = 0.25
# The hub as DRAWN (user, 2026-10-10): smaller than its inertia cylinder
# (hub.body_radius 38 mm) but just covering every roller's inner corners
# seen from the side -- the small end's inner edge, the farthest in from
# the wheel axis, 33.0 mm here -- by this margin. Smaller (25 mm) left an
# air gap under the rollers that drew the eye.
HUB_DRAWN_MARGIN = 0.0003
# The lug each roller pair's axle sits in, between the pair's big ends:
# its thickness across the wheel, and the boss around the axle.
LUG_HALF_THICK = 0.004
LUG_BOSS_RADIUS = 0.0045


# WHEEL PLAY (`wheel_play:`), in bike_params.yaml since 2026-10-31 (before, only
# the RL configs and each export's record carried it); `params.with_wheel_play`
# swaps it, False strips it. Free play measured by hand (2026-10-26) as TOTAL
# sideways travel at the ground, across the play (the 10-26 values; the
# current ones are bike_params'):
#
#   wheel_play:
#     front_axle: {travel_mm: 2.5}   # the front wheel on its axle: yaw + camber
#     headset:    {travel_mm: 2.5}   # steerer clearance: the fork tilts sideways
#     rear_axle:  {travel_mm: 2.5}   # the omni wheel on its axle: yaw + camber
#     rear_axle_lateral: {travel_mm: 1.0}  # ...and sliding along it (a slide;
#                                    # see SLIDE_PLAY_DEFAULTS for its units)
#     rear_stays: {travel_mm: 2.5}   # the chainstays flexing: the wheel swings
#                                    # sideways and up/down about the stays' root
#
# Each group is a massless body with limited hinges, inserted between a part
# and what it carries, so everything downstream of the servos rides on it
# (the slop is downstream: the drive and steer shafts did not move in the
# pluck tests). travel_mm -> a half-angle through the group's lever arm to
# the ground: the wheel radius for an axle, the headset's height for the
# headset, the contact's distance from the hinge line for the stays. An axle's
# yaw play takes the same half-angle as its camber play, unmeasured (a loose
# axle tilts in its bearing about both axes alike); `travel_mm_<hinge>` sets
# one hinge on its own (rear_stays: `travel_mm_lateral`, `travel_mm_vertical`).
# The stays' root is the midpoint of the two chainstays' front ends, from the
# drive_chainstay_* frame parts (the end away from the axle boss).
# Optional per group: centring_stiffness [N m/rad], damping [N m s/rad],
# wall_timeconst_s (the ends' solref time constant) -- the roller slop's
# structure, at wheel scale.
WHEEL_PLAY_DEFAULTS = {"centring_stiffness": 0.01, "damping": 1e-3,
                       "wall_timeconst_s": 0.002}


def _play_body(parent, name: str, cfg: dict | None, lever: float, axes, pos=(0.0, 0.0, 0.0)):
    """`parent`, or a body under it with one limited hinge per axis in `axes`
    ({suffix: axis}) through `pos`, when `cfg` asks for play. `lever` is the
    arm to the ground, one for all hinges or {suffix: arm}. Returns the body
    the carried part attaches to."""
    if not cfg or not float(cfg.get("travel_mm", 0.0)):
        return parent
    c = {**WHEEL_PLAY_DEFAULTS, **cfg}
    body = parent.add_body(name=name)
    # a hinge needs the body to have inertia of its own; the carried part's
    # dominates, this only keeps the compiler happy
    body.explicitinertial = True
    body.mass = 1e-4
    body.inertia = [1e-9, 1e-9, 1e-9]
    for suffix, axis in axes.items():
        arm = lever[suffix] if isinstance(lever, dict) else lever
        half = 0.5e-3 * float(c.get(f"travel_mm_{suffix}", c["travel_mm"])) / arm
        j = body.add_joint(name=f"{name}_{suffix}", type=mujoco.mjtJoint.mjJNT_HINGE,
                           axis=list(axis), pos=list(pos))
        j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j.range = [-np.degrees(half), np.degrees(half)]   # DEGREES: spec.compiler.degree is on
        j.solref_limit = [float(c["wall_timeconst_s"]), 1.0]
        j.stiffness = [float(c["centring_stiffness"]), 0, 0]
        j.damping = [float(c["damping"]), 0, 0]
    return body


# The omni wheel's sideways float along its own axle (`rear_axle_lateral`),
# in the AOW mechanism itself: ~+-0.5 mm by hand (2026-10-29), and stiffening
# the stays cannot touch it. A slide, so its units are linear:
# travel_mm is the TOTAL travel, centring_stiffness N/m, damping N s/m.
SLIDE_PLAY_DEFAULTS = {"centring_stiffness": 2000.0, "damping": 1.0,
                       "wall_timeconst_s": 0.002}


def _slide_play_body(parent, name: str, cfg: dict | None, axis):
    """`parent`, or a body under it on one limited slide along `axis`, when
    `cfg` asks for play (the slide counterpart of `_play_body`)."""
    if not cfg or not float(cfg.get("travel_mm", 0.0)):
        return parent
    c = {**SLIDE_PLAY_DEFAULTS, **cfg}
    body = parent.add_body(name=name)
    body.explicitinertial = True
    body.mass = 1e-4
    body.inertia = [1e-9, 1e-9, 1e-9]
    half = 0.5e-3 * float(c["travel_mm"])
    j = body.add_joint(name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=list(axis))
    j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j.range = [-half, half]                               # metres: degree only touches hinges
    j.solref_limit = [float(c["wall_timeconst_s"]), 1.0]
    j.stiffness = [float(c["centring_stiffness"]), 0, 0]
    j.damping = [float(c["damping"]), 0, 0]
    return body


def _stays_hinges(p: dict):
    """The chainstays' flex as two hinges through their root, in the rear axle
    frame: (root, {hinge: arm to the ground contact}, {hinge: axis}).
    `vertical` (about y) swings the axle up and down, `lateral` (about the
    in-plane normal to the stay) swings it sideways."""
    ends = []
    for side in ("left", "right"):
        g = p["bike"]["frame_parts"][f"drive_chainstay_{side}"]["geoms"][0]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.asarray(g.get("quat", [1, 0, 0, 0]), float))
        half = 0.5 * (R.reshape(3, 3) @ [g["size"][0], 0.0, 0.0])
        c = np.asarray(g["pos"], float)
        # the end away from the axle boss (the axle is this frame's origin)
        ends.append(max((c + half, c - half), key=np.linalg.norm))
    root = 0.5 * (ends[0] + ends[1])
    d = -root / np.linalg.norm(root)                       # root -> axle
    lateral = np.cross(d, [0.0, 1.0, 0.0])
    lateral /= np.linalg.norm(lateral)
    contact = np.array([0.0, 0.0, -p["omni_wheel"]["outer_radius"]])

    def arm(axis):
        v = contact - root
        return float(np.linalg.norm(v - (v @ axis) * axis))
    axes = {"lateral": tuple(lateral), "vertical": (0.0, 1.0, 0.0)}
    return root, {k: arm(np.asarray(a)) for k, a in axes.items()}, axes


def _add_roller_quarters(spec: mujoco.MjSpec, axle, i: int, side: int,
                         roller: dict, segments: int, pos, quat, radial) -> None:
    """One roller cone drawn as four quarters, light and dark grey alternating,
    exactly as `_add_tire_quarters` draws the front tyre: the cone's own
    vertices over 90 deg plus its axis points, so the paint IS the surface
    (the overlay's stripe capsules stood proud of it), no mass, no contact.
    The collision cone is made transparent by the caller.

    PHASED to the wheel: quarter 0 starts at the wheel's radial direction on
    every roller, and both cones of a pair carry each colour at the same
    angle about the axle, so the rollers -- geared to one ring, so
    physically in step (spread <= 5.3 deg under a torque step, then equal)
    -- also LOOK in step."""
    seg = 4 * -(-segments // 4)
    v = geometry.truncated_cone_vertices(
        roller["big_diameter"] / 2, roller["small_diameter"] / 2,
        roller["length"], seg)
    big, small, caps = v[:seg], v[seg:2 * seg], v[2 * seg:]
    # the radial direction in the cone's own frame -> a turn about its +Z
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.asarray(quat, float))
    loc = R.reshape(3, 3).T @ np.asarray(radial, float)
    phi = np.arctan2(loc[1], loc[0])
    # The pair's two cones point their +Z away from each other, so a sector
    # turns the other way on each: a quarter turn more on one side puts every
    # colour at the same angle about the axle on both (user, 2026-10-10: a
    # checker across the pair read as neighbours 90 deg out of phase).
    if side > 0:
        phi += np.pi / 2
    qz = np.array([np.cos(phi / 2), 0.0, 0.0, np.sin(phi / 2)])
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, np.asarray(quat, float), qz)
    n = seg // 4
    tag = "a" if side < 0 else "b"
    for k in range(4):
        idx = [(k * n + j) % seg for j in range(n + 1)]
        name = f"roller_{i}_{tag}_q{k}"
        mesh = spec.add_mesh(name=name)
        mesh.uservert = np.vstack([big[idx], small[idx], caps]).flatten()
        axle.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name,
                      pos=pos, quat=q, mass=0.0, contype=0, conaffinity=0,
                      rgba=ROLLER_DARK if k % 2 else ROLLER_LIGHT)


def _add_hub_drawing(hub, ow: dict, n: int, cant: float) -> None:
    """The rear hub as it LOOKS: a black disc just over the rollers' inner
    corners (HUB_DRAWN_MARGIN) and, for
    each roller pair, a black lug from it out to the pair's axle -- a block
    plus a boss round the axle, in the gap between the pair's big ends -- so
    the rollers sit on something. On the hub body (the lugs do not turn with
    the rollers). Visual only, no mass, no contact; the inertia cylinders
    `hub_body` and `ring_body` are made transparent by the caller."""
    ro = ow["roller"]
    gap = ro["pair_gap"]
    r_ax = ow["axle_mount_radius"]
    # side view: a cone's inner corners sit at (r_ax - its radius) in, and
    # gap/2 (big end) or gap/2 + length (small end) along the axle
    r_hub = HUB_DRAWN_MARGIN + max(
        np.hypot(r_ax - ro["big_diameter"] / 2, gap / 2),
        np.hypot(r_ax - ro["small_diameter"] / 2, gap / 2 + ro["length"]))
    hub.add_geom(name="hub_drawn", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                 size=[r_hub, ow["hub"]["body_width"] / 2, 0],
                 quat=_Y_AXIS_QUAT, mass=0.0, contype=0, conaffinity=0,
                 rgba=HUB_BLACK)
    half_t = 0.45 * gap                 # clear of both big ends
    r0 = r_hub - 0.002                  # rooted inside the disc
    for i in range(n):
        theta = 2 * np.pi * i / n
        radial = np.array([np.cos(theta), 0.0, np.sin(theta)])
        tangent = np.array([-np.sin(theta), 0.0, np.cos(theta)])
        if cant:
            tangent = tangent * np.cos(cant) - np.array([0.0, 1.0, 0.0]) * np.sin(cant)
        across = np.cross(radial, tangent)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.column_stack([radial, tangent, across]).flatten())
        hub.add_geom(name=f"hub_lug_{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                     pos=0.5 * (r0 + r_ax) * radial, quat=q,
                     size=[0.5 * (r_ax - r0), half_t, LUG_HALF_THICK],
                     mass=0.0, contype=0, conaffinity=0, rgba=HUB_BLACK)
        hub.add_geom(name=f"hub_boss_{i}", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                     pos=r_ax * radial, quat=_quat_z_to(tangent),
                     size=[LUG_BOSS_RADIUS, half_t, 0],
                     mass=0.0, contype=0, conaffinity=0, rgba=HUB_BLACK)


def _add_tire_quarters(spec: mujoco.MjSpec, front, fw: dict, segments: int,
                       name: str = "front_tire") -> None:
    """The front wheel's spoke cover: a disc of SPOKE_COVER_FRAC x the tyre's
    radius, drawn as four quarters, blue and orange alternating like a
    centre-of-gravity mark, so the spin reads in teleop. Outside it the
    collision mesh `front_tire` shows in black, so the tyre's drawn shape IS
    its contact shape. The cover spans the wheel's width plus
    SPOKE_COVER_PROUD each side: the sidewalls are flat out to
    radius - shoulder_radius, which the cover must stay inside.

    Visual only: no contact, no mass. Each quarter is the hull of its arc's
    points on both faces plus the axis points; a sector that narrow is convex,
    so its hull IS the quarter."""
    seg = 4 * -(-segments // 4)             # boundaries on a vertex ring
    r = SPOKE_COVER_FRAC * fw["radius"]
    flat = fw["radius"] - (fw.get("shoulder_radius") or 0.0)
    if r >= flat:
        raise ValueError(f"spoke cover {r*1e3:.1f} mm reaches past the flat "
                         f"sidewall ({flat*1e3:.1f} mm)")
    h = fw["width"] / 2 + SPOKE_COVER_PROUD
    ang = 2 * np.pi * np.arange(seg) / seg
    ring = np.column_stack([r * np.cos(ang), r * np.sin(ang)])
    q = seg // 4
    for k in range(4):
        idx = [(k * q + j) % seg for j in range(q + 1)]
        pts = [np.column_stack([ring[idx], np.full(len(idx), z)]) for z in (-h, h)]
        mesh = spec.add_mesh(name=f"{name}_q{k}")
        mesh.uservert = np.vstack([*pts, [[0, 0, -h], [0, 0, h]]]).flatten()
        front.add_geom(
            name=f"{name}_q{k}",
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=f"{name}_q{k}",
            quat=_Y_AXIS_QUAT,
            mass=0.0,
            contype=0,
            conaffinity=0,
            rgba=ASA_ORANGE if k % 2 else POP_BLUE,
        )


def _add_aow(spec: mujoco.MjSpec, parent, p: dict) -> None:
    """Omni wheel assembly + input shafts + couplings + drive actuators.

    `parent` is the body carrying the rear axle (chassis or testbed stand);
    the rear axle is along +Y through the parent's frame origin.

    With `bike.rear_tire` (the no-diff bike, a variant) the rear is a plain
    tyre instead: `_add_rear_tire`.
    """
    if p["bike"].get("rear_tire"):
        _add_rear_tire(spec, parent, p)
        return
    ow, dt, sim = p["omni_wheel"], p["drivetrain"], p["sim"]
    roller = ow["roller"]

    cone = spec.add_mesh(name="roller_cone")
    cone.uservert = geometry.truncated_cone_vertices(
        roller["big_diameter"] / 2,
        roller["small_diameter"] / 2,
        roller["length"],
        sim["mesh_segments"],
    ).flatten()

    axle = _add_rear_axle(parent, p, ow["outer_radius"])
    hub = axle.add_body(name="aow_hub")
    hub.add_joint(
        name="hub_spin",
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0, 1, 0],
        damping=dt["hub_joint_damping"],
        frictionloss=dt["hub_joint_frictionloss"],
    )
    hub.add_geom(
        name="hub_body",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[ow["hub"]["body_radius"], ow["hub"]["body_width"] / 2, 0],
        quat=_Y_AXIS_QUAT,
        mass=ow["hub"]["mass"],
        contype=0,
        conaffinity=0,
        rgba=[*HUB_BLACK[:3], 0],       # drawn smaller by _add_hub_drawing
    )

    ring = hub.add_body(name="roller_ring")
    ring.add_joint(  # angle is RELATIVE to the hub -> simple roller couplings
        name="ring_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0]
    )
    ring.add_geom(
        name="ring_body",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[ow["ring"]["body_radius"], ow["ring"]["body_width"] / 2, 0],
        quat=_Y_AXIS_QUAT,
        mass=ow["ring"]["mass"],
        contype=0,
        conaffinity=0,
        # transparent: at 30 mm it showed round the smaller drawn hub
        rgba=[0.8, 0.5, 0.1, 0],
    )

    n = ow["n_axles"]
    cant = np.deg2rad(ow["axle_cant_deg"])
    s_center = roller["pair_gap"] / 2 + roller["length"] / 2
    big_inward = roller.get("big_end_inward", True)
    for i in range(n):
        theta = 2 * np.pi * i / n
        radial = np.array([np.cos(theta), 0.0, np.sin(theta)])
        tangent = np.array([-np.sin(theta), 0.0, np.cos(theta)])
        if cant:
            tangent = tangent * np.cos(cant) - np.array([0.0, 1.0, 0.0]) * np.sin(cant)
        axle = hub.add_body(name=f"roller_axle_{i}", pos=ow["axle_mount_radius"] * radial)
        axle.add_joint(
            name=f"roller_spin_{i}",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=tangent,
            damping=dt["roller_joint_damping"],
            frictionloss=dt["roller_joint_frictionloss"],
        )
        for side in (-1, 1):
            # mesh +Z runs big end -> small end; big ends face the axle center
            z_dir = side * tangent if big_inward else -side * tangent
            axle.add_geom(
                name=f"roller_{i}_{'a' if side < 0 else 'b'}",
                type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname="roller_cone",
                pos=side * s_center * tangent,
                quat=_quat_z_to(z_dir),
                mass=roller["pair_mass"] / 2,
                contype=DYN_CONTYPE,
                conaffinity=DYN_CONAFF,
                **_part_contact(sim, "roller"),
                rgba=[*ASA_ORANGE[:3], 0],      # drawn by its quarters
            )
            _add_roller_quarters(spec, axle, i, side, roller, sim["mesh_segments"],
                                 side * s_center * tangent, _quat_z_to(z_dir), radial)

    _add_hub_drawing(hub, ow, n, cant)

    # Roller couplings: axle spin = k_roller * ring relative angle (rigid gearing).
    for i in range(n):
        eq = spec.add_equality()
        eq.type = mujoco.mjtEq.mjEQ_JOINT
        eq.name1, eq.name2 = f"roller_spin_{i}", "ring_spin"
        eq.data[:5] = [0.0, dt["k_roller"], 0.0, 0.0, 0.0]
        eq.solref = [0.005, 1.0]

    _add_drive_inputs(spec, parent, p, ow["width"], ring=True)


def _add_rear_axle(parent, p: dict, r_wheel: float):
    """The rear axle's play bodies (`wheel_play`), innermost last."""
    play = p.get("wheel_play") or {}
    stays = parent
    if (play.get("rear_stays") or {}).get("travel_mm"):
        root, levers, axes = _stays_hinges(p)
        stays = _play_body(parent, "rear_stays_play", play["rear_stays"], levers, axes, pos=root)
    axle = _play_body(stays, "rear_axle_play", play.get("rear_axle"),
                      r_wheel, {"yaw": (0, 0, 1), "camber": (1, 0, 0)})
    return _slide_play_body(axle, "rear_axle_lateral_play", play.get("rear_axle_lateral"),
                            (0, 1, 0))


def _add_rear_tire(spec: mujoco.MjSpec, parent, p: dict) -> None:
    """THE NO-DIFF BIKE'S REAR (docs/plans/no-diff-bike.md, stage A): a plain
    tyre on one axle, `bike.rear_tire`, its profile the front's
    (`geometry.crowned_wheel_vertices`) and its contact its own
    (`sim.contact_parts.rear_tire`).

    THE CHEAP PROTOTYPE KEEPS THE TWO DRIVES. The body is still `aow_hub` on
    `hub_spin` and both input shafts and actuators are built as before, so
    the 4-action layout, the drive controller, odometry and teleop run
    unchanged. The variant sets `drivetrain.mix_hub_a` 1 / `mix_hub_b` 0: the
    tyre turns with input A alone, and B is a dead shaft that turns nothing
    (no ring, no rollers). Hold the differential at 0 (`--zero-diff`) and
    `mix` gives both the same speed, so A carries the common drive. The
    detent's coordinate, ga*a + gb*b with ga = mix_ring_a - mix_hub_a, is then
    0 (the base's mix_ring 1 / 0), so the detent applies no force and its
    observed phase stays constant. The rollers' slop must be off: no rollers."""
    t, dt, sim = p["bike"]["rear_tire"], p["drivetrain"], p["sim"]
    if abs(float(dt["mix_hub_b"])) > 0 or float(dt["mix_hub_a"]) != 1.0:
        raise ValueError("bike.rear_tire: the tyre is on input A alone; set "
                         "drivetrain.mix_hub_a 1 and mix_hub_b 0")
    axle = _add_rear_axle(parent, p, t["radius"])
    hub = axle.add_body(name="aow_hub")
    hub.add_joint(
        name="hub_spin",
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=[0, 1, 0],
        damping=dt["hub_joint_damping"],
        frictionloss=dt["hub_joint_frictionloss"],
    )
    mesh = spec.add_mesh(name="rear_tire")
    verts, t_width, t_side = geometry.tyre_vertices(t, sim["mesh_segments"])
    mesh.uservert = verts.flatten()
    hub.add_geom(
        name="rear_tire",
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname="rear_tire",
        quat=_Y_AXIS_QUAT,
        mass=t["mass"],
        contype=DYN_CONTYPE,
        conaffinity=DYN_CONAFF,
        **_part_contact(sim, "rear_tire"),
        rgba=TIRE_BLACK,
    )
    _add_tire_quarters(spec, hub, {**t, "width": t_width, "shoulder_radius": t["radius"] - t_side},
                       sim["mesh_segments"], name="rear_tire")
    _add_drive_inputs(spec, parent, p, t["width"], ring=False)


def _add_drive_inputs(spec: mujoco.MjSpec, parent, p: dict, wheel_width: float,
                      ring: bool) -> None:
    """The two input shafts, the gearbox's kinematics (hub, and the ring when
    there is one) as tendon equalities, the drive actuators and their sensors."""
    dt = p["drivetrain"]
    # Input shafts = the two ring-gear shafts: coaxial with the rear axle, one
    # per side (XC430s attach here via belts). Lateral offset is a placeholder
    # until the mount/pulley design is final.
    y_off = wheel_width / 2 + dt["input_pulley_offset"]
    for tag, y in (("a", y_off), ("b", -y_off)):
        shaft = parent.add_body(name=f"input_{tag}", pos=[0, y, 0])
        shaft.add_joint(
            name=f"input_{tag}_spin",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[0, 1, 0],
            armature=dt["input_armature"],
        )
        shaft.add_geom(
            name=f"input_{tag}_pulley",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[0.008, 0.004, 0],
            quat=_Y_AXIS_QUAT,
            mass=0.005,
            contype=0,
            conaffinity=0,
            # Hidden (group 3): a placeholder at a placeholder offset that
            # pokes through the drawn chainstay stub; its mass stays.
            group=3,
            rgba=[0.6, 0.6, 0.65, 1],
        )

    # Gearbox kinematics: hub = mha*a + mhb*b ; ring_abs (= hub + ring_rel) = mra*a + mrb*b.
    mixes = {
        "gear_hub": [("hub_spin", 1.0),
                     ("input_a_spin", -dt["mix_hub_a"]),
                     ("input_b_spin", -dt["mix_hub_b"])],
    }
    if ring:
        mixes["gear_ring"] = [("ring_spin", 1.0), ("hub_spin", 1.0),
                              ("input_a_spin", -dt["mix_ring_a"]),
                              ("input_b_spin", -dt["mix_ring_b"])]
    for name, wraps in mixes.items():
        ten = spec.add_tendon(name=name)
        for joint, coef in wraps:
            ten.wrap_joint(joint, coef)
        eq = spec.add_equality()
        eq.type = mujoco.mjtEq.mjEQ_TENDON
        eq.name1 = name
        eq.solref = [0.005, 1.0]

    # Drive actuators: XC430 velocity mode through the belt (speed x belt_ratio,
    # torque / belt_ratio, both seen at the input shaft).
    servo = drive_servo(p)
    belt = dt["belt_ratio"]
    max_speed = servo["no_load_rpm"] * 2 * np.pi / 60 * belt
    max_torque = servo["stall_torque"] / belt
    kv = p["actuators"]["drive_kv"]
    ki = p["actuators"].get("drive_ki", 0.0)
    for tag in ("a", "b"):
        act = spec.add_actuator(name=f"drive_{tag}")
        if ki:
            # Velocity PI. A PI velocity loop IS a P position loop whose
            # setpoint ramps at the commanded speed, and MuJoCo expresses that
            # natively: dyntype=integrator makes act = integral(ctrl) dt, so
            #
            #   force = ki*(act - theta) - kv*w = ki*integral(ctrl - w) dt - kv*w
            #
            # `ctrl` still means commanded input-shaft velocity, so nu is
            # unchanged and no caller has to learn a new command; na goes
            # 0 -> 2, which is why every hand-rolled reset in this repo has to
            # call reset_actuator_state (see its docstring for the cost of
            # forgetting). What this form DROPS relative to real firmware is
            # the kv*w_cmd proportional feedforward -- the conservative
            # direction, since the whole defect being fixed is a sim that is
            # more capable than the hardware. servo-protocol.md section 4
            # measures the feedforward stiffness that would restore it.
            act.dyntype = mujoco.mjtDyn.mjDYN_INTEGRATOR
            act.dynprm[0] = 1.0
            act.gaintype = mujoco.mjtGain.mjGAIN_FIXED
            act.gainprm[0] = ki
            act.biastype = mujoco.mjtBias.mjBIAS_AFFINE
            act.biasprm[:3] = [0.0, -ki, -kv]
        else:
            # ki = 0 is the shipped P-only plant, bit-exact: the PI branch with
            # ki = 0 would drop the kv*ctrl term entirely, not reduce to this.
            act.set_to_velocity(kv=kv)
        act.trntype = mujoco.mjtTrn.mjTRN_JOINT
        act.target = f"input_{tag}_spin"
        act.ctrlrange = [-max_speed, max_speed]
        act.forcerange = [-max_torque, max_torque]

    for tag in ("a", "b"):
        for stype, suffix in (
            (mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
            (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel"),
        ):
            s = spec.add_sensor(name=f"input_{tag}_{suffix}")
            s.type = stype
            s.objtype = mujoco.mjtObj.mjOBJ_JOINT
            s.objname = f"input_{tag}_spin"


def _add_hockey(spec: mujoco.MjSpec, chassis, p: dict, sticks: bool = True) -> None:
    """Add the ball-shot extras (see docs/plans/ball-shot-move.md): a translucent
    'hockey stick' panel on each side of the chassis and a free road-hockey ball.

    Stick — thin ABS-like box from ~center-x to the rear, partially over the rear
    wheel, with ground clearance so leans don't scrape it (roll is limited in the
    RL env rather than checked here). Ball — a world free body placed at rest; its
    start pose is written at env reset, not baked in. Collision classes give
    ball<->{floor,stick,wheels} and stick<->{floor,ball} while leaving the bike's
    own dynamic geoms non-self-colliding (see the *_CONTYPE/_CONAFF constants)."""
    hk, sim = p["hockey"], p["sim"]
    # THE STICK IS BUILT ONLY IF THE CASE SIDES ARE NOT. They are the same part
    # in the real bike -- 4 mm ABS panels down each side -- and the stick was
    # always a stand-in for a case that did not exist yet. Where `case_*` is
    # configured, those panels ARE the striking surface (contype 2, which the
    # ball's conaffinity already sees), and a second translucent slab at a
    # different station would only get in the way of the ball.
    #
    # Falling back keeps bike_params.yaml, moves/ball_rl.npz and
    # tests/test_ball_rl.py working exactly as before, since that file has no
    # `case_*` keys.
    # `sticks=False` (build_model(..., hockey="ball"), teleop's --hockey):
    # the ball alone, to knock about with the bike as it is.
    if sticks and "case_thickness" not in p["righting"]["wings"]:
        st = hk["stick"]
        for side, tag in ((1, "left"), (-1, "right")):
            px, py, pz = st["pos"]
            chassis.add_geom(
                name=f"stick_{tag}",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[st["length"] / 2, st["thickness"] / 2, st["height"] / 2],
                pos=[px, side * py, pz],
                mass=st["mass"],
                contype=STICK_CONTYPE,
                conaffinity=STICK_CONAFF,
                condim=sim["condim"], friction=_contact_friction(sim),
                rgba=[0.8, 0.5, 0.1, 0.35],   # translucent, for sim visibility
            )

    ball = hk["ball"]
    body = spec.worldbody.add_body(name="ball", pos=[ball["start"][0],
                                                     ball["start"][1], ball["radius"]])
    body.add_freejoint()
    body.add_geom(
        name="ball",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[ball["radius"], 0, 0],
        mass=ball["mass"],
        contype=BALL_CONTYPE,
        conaffinity=BALL_CONAFF,
        condim=sim["condim"],
        friction=[ball["friction_sliding"], sim["friction_torsional"], 0.0001],
        rgba=[0.95, 0.45, 0.1, 1],
    )


def _wound_outward(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """`faces` wound so a closed mesh's signed volume is positive."""
    v0, v1, v2 = verts[faces[:, 0]], verts[faces[:, 1]], verts[faces[:, 2]]
    if np.einsum("ij,ij->i", v0, np.cross(v1, v2)).sum() < 0:
        return faces[:, ::-1]
    return faces


def _rollcage_ends(r_out: float, wall: float, opening_deg: float):
    """(a_end, a_face): the ring's tips and where its outer face stops, as
    angles each side of +Z. The round's centre sits half a wall in from the
    tip, so the ring still ends where the CAD's does."""
    rm = r_out - wall / 2
    a_end = np.pi - np.radians(opening_deg) / 2
    return a_end, a_end - (wall / 2) / rm


def _rollcage_ring_mesh(r_out: float, wall: float, depth: float,
                        opening_deg: float, segments: int):
    """A ring about the X axis, x 0..depth, open `opening_deg` at -Z, its
    ends rounded to a half-circle across the wall -- inside the ring's arc,
    so it still ends where the CAD's does. (vertices, faces), closed and
    outward-wound: it is not convex, so it carries its own faces."""
    rm, rh = r_out - wall / 2, wall / 2
    a_end, a_face = _rollcage_ends(r_out, wall, opening_deg)

    def at(ang, rad):
        return np.array([rad * np.sin(ang), rad * np.cos(ang)])   # (y, z)
    # the outline in the ring's plane as (inner, outer) pairs: a round at
    # each end (the pair closing to one point at the tip), the arc between
    rounds = []
    n_cap = max(4, segments // 8)
    for sgn, a_c in ((1, -a_face), (-1, a_face)):
        c = at(a_c, rm)
        e_r = c / rm
        e_t = sgn * np.array([e_r[1], -e_r[0]])     # along the ring, inward
        cap = []
        for j in range(n_cap + 1):
            f = 0.5 * np.pi * j / n_cap
            w = rh * np.sin(f)
            back = -rh * np.cos(f) * e_t
            cap.append((c - w * e_r + back, c + w * e_r + back))
        rounds.append(cap)
    n_arc = max(8, int(segments * 2 * a_face / (2 * np.pi)))
    arc = [(at(a, rm - rh), at(a, rm + rh))
           for a in np.linspace(-a_face, a_face, n_arc + 1)[1:-1]]
    outline = rounds[0] + arc + rounds[1][::-1]
    verts = []
    for pin, pout in outline:
        for y, z, x in ((*pin, 0.0), (*pout, 0.0), (*pout, depth), (*pin, depth)):
            verts.append([x, y, z])
    verts = np.array(verts)
    faces = []
    for k in range(len(outline) - 1):
        a, b = 4 * k, 4 * (k + 1)
        for e in range(4):
            i0, i1 = a + e, a + (e + 1) % 4
            j0, j1 = b + e, b + (e + 1) % 4
            faces += [[i0, i1, j1], [i0, j1, j0]]
    return verts, _wound_outward(verts, np.array(faces))


def _mesh_centroid(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """The volume centroid of a closed, outward-wound triangle mesh."""
    a, b, c = (verts[faces[:, k]] for k in range(3))
    vol = np.einsum("ij,ij->i", a, np.cross(b, c))     # 6x each tetrahedron's
    return (vol[:, None] * (a + b + c)).sum(0) / (4.0 * vol.sum())


def _add_rollcage(spec: mujoco.MjSpec, chassis, r: dict, wb: float,
                  segments: int, sim: dict) -> None:
    """The rollcage as fitted: two 270 deg rings at the bike's ends, the rear
    ring's outboard face on the rear axle's plane, the front one's on the
    front axle's (cad.bike_v2.rollcage builds the rear ring and turns it
    about mid-wheelbase).

    Each ring is two geoms. Its CONTACT, the drawn ring: MuJoCo collides a
    mesh as its convex hull, here the ring closed by a chord across its
    opening, 49 mm under the axis -- clear of the floor while the wheels
    carry the bike, the only time it faces it. Its MASS, half of `mass`, an
    invisible copy of the same ring moved so its centroid lands on the CAD's
    (`centroid`): the CAD's ring includes the bar and tongue that reach in to
    the rail, which the drawn one leaves out, and puts it ~9 mm lower than
    the drawn ring's own. The copy keeps a ring's inertia about it."""
    v, f = _rollcage_ring_mesh(r["radius"], ROLLCAGE_WALL, ROLLCAGE_DEPTH,
                               ROLLCAGE_OPENING_DEG, segments)
    mesh = spec.add_mesh(name="rollcage_ring")
    mesh.uservert = v.flatten()
    mesh.userface = f.flatten()
    mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_EXACT
    own = _mesh_centroid(v, f)
    m_ring = float(sum(r["mass"].values())) / 2
    for name, x0, at in (("rollcage_rear", 0.0, r["centroid"][0]),
                         ("rollcage_front", wb - ROLLCAGE_DEPTH, r["centroid"][1])):
        chassis.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH,
                         meshname="rollcage_ring", pos=[x0, 0.0, r["height"]],
                         mass=0.0,
                         contype=DYN_CONTYPE, conaffinity=DYN_CONAFF,
                         **_part_contact(sim, "righting"),
                         rgba=[*ASA_ORANGE[:3], ROLLCAGE_ALPHA])
        chassis.add_geom(name=name + "_mass", type=mujoco.mjtGeom.mjGEOM_MESH,
                         meshname="rollcage_ring", pos=np.asarray(at) - own,
                         mass=m_ring, contype=0, conaffinity=0,
                         rgba=[*ASA_ORANGE[:3], 0])


def _ring_points(y: float, r: float, centre, n: int = 24) -> np.ndarray:
    """n points on a circle of radius r about an axis along chassis y, at
    lateral position y, centred (x, z) = centre."""
    a = 2 * np.pi * np.arange(n) / n
    return np.stack([centre[0] + r * np.cos(a), np.full(n, y),
                     centre[1] + r * np.sin(a)], axis=1)


# How the chainstay's end is DRAWN (user, 2026-11-04): a dia 26.587 mm
# cylinder out of the rear hub to 34.2 mm from the centreline, then a cone to
# a flat at dia 15 at 40.2 -- the CAD's taper continued (it passes dia 19 at
# 38.2). In the hub's black. [distance out, radius] m, after the hub's face.
CHAINSTAY_STUB = ((0.0342, 0.0265870 / 2), (0.0402, 0.0075))


def _add_chainstays(spec: mujoco.MjSpec, chassis, cs: dict, hub_width: float,
                    sim: dict, contact: bool) -> None:
    """The chainstays' outer ends (bike.chainstay_contact). DRAWN in every
    build: per side a stub coaxial with the rear axle from the hub's face,
    CHAINSTAY_STUB. And per side one hidden mesh, the profile
    swept along the arm, which MuJoCo collides as its convex hull -- the
    stadium-shaped arm with its tapered rim, exactly, as one smooth body --
    COLLIDING only with `contact` (off in a rigid module's build, as its
    wings are, so the two builds keep the same geoms). Both massless (the
    mass is frame_parts')."""
    prof = [(float(y), float(r)) for y, r in cs["profile"]]
    ang = math.radians(float(cs["arm_angle_deg"]))
    y0 = float(hub_width) / 2 - 0.0005          # rooted just inside the hub
    end = (float(cs["arm_length"]) * math.cos(ang), float(cs["arm_length"]) * math.sin(ang))
    grey = [0.62, 0.66, 0.72, 1]
    for sgn, tag in ((1, "left"), (-1, "right")):
        stub = [(y0, CHAINSTAY_STUB[0][1])] + list(CHAINSTAY_STUB)
        mesh = spec.add_mesh(name=f"chainstay_stub_{tag}")
        mesh.uservert = np.concatenate(
            [_ring_points(sgn * y, r, (0.0, 0.0), 48) for y, r in stub]).flatten()
        chassis.add_geom(name=f"chainstay_stub_{tag}", type=mujoco.mjtGeom.mjGEOM_MESH,
                         meshname=mesh.name, mass=0.0, contype=0, conaffinity=0,
                         rgba=HUB_BLACK)
        mesh = spec.add_mesh(name=f"chainstay_contact_{tag}")
        mesh.uservert = np.concatenate(
            [_ring_points(sgn * y, r, c) for y, r in prof for c in ((0.0, 0.0), end)]
        ).flatten()
        chassis.add_geom(name=f"chainstay_contact_{tag}", type=mujoco.mjtGeom.mjGEOM_MESH,
                         meshname=mesh.name, mass=0.0,
                         contype=DYN_CONTYPE if contact else 0,
                         conaffinity=DYN_CONAFF if contact else 0,
                         **_part_contact(sim, "righting"), group=3,
                         rgba=[*grey[:3], 0.0])


def _add_hub_frame_contact(spec: mujoco.MjSpec, hf: dict, sim: dict,
                           contact: bool) -> None:
    """The rear hub's frame rims (omni_wheel.hub.frame_contact): per side a
    printed ring, a torus of radius `torus_radius` and tube `tube_radius`
    at `offset` either side of the wheel's mid-plane, between the hub and
    the rollers. Lying, the bike reaches the floor with it (user, 11-07: the
    left side seems to touch it first as it rises off its cage). On the hub
    body, so it turns with the wheel. Against the floor a torus touches
    where its convex hull does, so each side is one hidden mesh, the hull
    of the torus's points, COLLIDING only with `contact` (as the
    chainstays). Massless: the hub's measured mass already holds it."""
    R, r = float(hf["torus_radius"]), float(hf["tube_radius"])
    off = float(hf["offset"])
    hub = spec.body("aow_hub")
    phi = 2 * np.pi * np.arange(12) / 12            # round the tube
    for sgn, tag in ((1, "left"), (-1, "right")):
        pts = np.concatenate([
            _ring_points(sgn * off + r * math.sin(f), R + r * math.cos(f), (0.0, 0.0), 64)
            for f in phi])
        mesh = spec.add_mesh(name=f"hub_frame_contact_{tag}")
        mesh.uservert = pts.flatten()
        hub.add_geom(name=f"hub_frame_contact_{tag}", type=mujoco.mjtGeom.mjGEOM_MESH,
                     meshname=mesh.name, mass=0.0,
                     contype=DYN_CONTYPE if contact else 0,
                     conaffinity=DYN_CONAFF if contact else 0,
                     **_part_contact(sim, "righting"), group=3,
                     rgba=[*HUB_BLACK[:3], 0.0])


def _add_righting(spec: mujoco.MjSpec, chassis, p: dict, arm: bool = True,
                  bumper: bool = True, rollcage: bool = False) -> None:
    """Self-righting study extras (build_model(..., righting=True)); see
    docs/plans/self-righting.md and the `righting` block in bike_params.yaml.

    Two side rails that decide what the bike comes to rest on, and one arm on
    an extra XC330 that swings through +-180 deg so a single servo can push
    from either side. Both are optional: omit the sub-block to leave it out.

    `arm=False` keeps the rails and drops the arm, which is how the wing
    variant gets the bumper geometry without the arm's mass — the two
    mechanisms are alternatives and are never built into the same model.

    Note the CALLER is responsible for making the chassis lumps collidable —
    that is done in build_spec while the lumps are being added, because a fall
    that sinks through the servos rests on nothing."""
    rg, sim = p["righting"], p["sim"]

    if rollcage:
        _add_rollcage(spec, chassis, rg["rollcage"], p["bike"]["wheelbase"],
                      sim["mesh_segments"], sim)
    elif "roof" in rg:
        # A capsule along +X: round in the ROLL plane, so an inverted bike
        # rolls off it instead of balancing on it, with hemispherical ends
        # giving the fore/aft doming for free. The flat-topped AHRS is what
        # currently defines the top of the bike and what touches at 180 deg;
        # this has to sit proud of it to take over that job.
        r = rg["roof"]
        chassis.add_geom(
            name="roof",
            type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            size=[r["radius"], 0, 0],
            fromto=[r["x_start"], 0.0, r["height"],
                    r["x_end"], 0.0, r["height"]],
            mass=r["mass"],
            contype=DYN_CONTYPE,
            conaffinity=DYN_CONAFF,
            condim=sim["condim"],
            friction=_contact_friction(sim),
            rgba=[0.35, 0.6, 0.85, 0.55],
        )

    if bumper and "bumper" in rg:
        b = rg["bumper"]
        for side, tag in ((1, "left"), (-1, "right")):
            chassis.add_geom(
                name=f"bumper_{tag}",
                type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                size=[b["radius"], 0, 0],
                fromto=[b["x_start"], side * b["half_span"], b["height"],
                        b["x_end"], side * b["half_span"], b["height"]],
                mass=b["mass"],
                contype=DYN_CONTYPE,
                conaffinity=DYN_CONAFF,
                condim=sim["condim"], friction=_contact_friction(sim),
                rgba=[0.9, 0.75, 0.2, 1],
            )

    if not arm or "arm" not in rg:
        return
    a = rg["arm"]
    pivot = np.asarray(a["pivot"], dtype=float)
    # The servo body itself rides on the chassis; only its mass matters here.
    chassis.add_geom(
        name="servo_righting",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=np.array(p["servos"]["xc330_t181"]["box_size"]) / 2,
        pos=pivot,
        mass=a["servo_mass"],
        contype=0,
        conaffinity=0,
        rgba=[0.1, 0.1, 0.1, 1],
    )
    arm = chassis.add_body(name="righting_arm", pos=pivot)
    arm.add_joint(  # fore/aft axis: the arm swings in the roll plane
        name="righting_joint", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0]
    )
    # Stowed at 0 = straight up, so the arm is out of the way of the ground and
    # of the hockey stick panels; +-1 rad reaches down to either side.
    arm.add_geom(
        name="righting_arm",
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        size=[a["radius"], 0, 0],
        fromto=[0, 0, 0, 0, 0, a["length"]],
        mass=a["mass"] * 0.5,
        contype=DYN_CONTYPE,
        conaffinity=DYN_CONAFF,
        condim=sim["condim"],
        friction=_contact_friction(sim),
        rgba=[0.85, 0.2, 0.2, 1],
    )
    arm.add_geom(
        name="righting_foot",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[a["foot_radius"], 0, 0],
        pos=[0, 0, a["length"]],
        mass=a["mass"] * 0.5,
        contype=DYN_CONTYPE,
        conaffinity=DYN_CONAFF,
        condim=sim["condim"],
        friction=_contact_friction(sim),
        rgba=[0.85, 0.2, 0.2, 1],
    )
    # Torque at the ARM = servo stall x the reduction; the study reports it
    # back divided by the same ratio, so a sweep can be read against the
    # servo's datasheet number whatever the gearing.
    tau = p["servos"]["xc330_t181"]["stall_torque"] * a["gear_ratio"]
    act = spec.add_actuator(name="righting")
    # GEAR_RATIO SQUARED, not linear. `servo_kp`/`servo_kv` are defined AT THE
    # SERVO SHAFT; a reduction of N multiplies TORQUE by N (which is what
    # `tau` above does) and referred STIFFNESS by N^2, because the shaft turns
    # N times per arm turn AND each newton-metre is worth N. The drive
    # actuator has always said so ("divide a servo-output measurement by
    # belt_ratio^2"); these three mechanisms applied N once until 2026-09-16.
    act.set_to_position(kp=a["servo_kp"] * a["gear_ratio"] ** 2,
                        kv=a["servo_kv"] * a["gear_ratio"] ** 2)
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "righting_joint"
    act.forcerange = [-tau, tau]

    for stype, suffix in (
        (mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
        (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel"),
    ):
        s = spec.add_sensor(name=f"righting_{suffix}")
        s.type = stype
        s.objtype = mujoco.mjtObj.mjOBJ_JOINT
        s.objname = "righting_joint"


# Smallest printable pitch radius for the geared wings' pinion. A constant of
# that RETIRED concept (the built righting is the four-bar swing linkage), so
# it lives here rather than in bike_params.yaml, where it sat as a `GUESS`
# parameter of no real design until 2026-10-02.
MIN_PINION_RADIUS = 0.006


def wing_fit(p: dict) -> dict:
    """Gear-train geometry for the wing pair, and what it costs to fit.

    Topology: the two WING GEARS MESH EACH OTHER DIRECTLY, and the XC330 drives
    only one of them through a pinion. Two consequences, and both are the point
    of doing it this way:

      * The mesh IS the reversal. Two meshed gears counter-rotate, so the
        mirror-symmetric deployment falls out of the gear train itself and the
        separate idler the sketch worried about disappears.
      * The reduction no longer touches the stance. The discs are on pivots
        2*half_span apart and are equal, so each one is exactly

            r_disc = half_span                    (INDEPENDENT of the ratio)

        and the ratio only sets the pinion that drives one of them:

            r_pinion = r_disc / gear_ratio

    That is a real decoupling. With a central pinion meshing both wings,
    r_disc grew with the ratio, so buying torque widened the bike; here the
    reduction is free of the envelope and only has to stay manufacturable.

    Two hard limits remain:

      pinion  3D-printed teeth have a minimum workable pitch radius; below it
              the reduction is not manufacturable at this disc size.
      floor   the disc is centred on the pivot, so it cannot be larger than
              the pivot's height above the floor without grounding out. With
              a direct mesh this is a constraint on the PIVOT SPACING, not on
              the ratio -- it no longer moves when the reduction does.

    Everything here is derived, so a swept `gear_ratio` re-reports it for free.
    """
    w = p["righting"]["wings"]
    half_span, ratio = w["pivot"][1], w["gear_ratio"]
    r_disc = half_span                      # direct wing-to-wing mesh
    r_pinion = r_disc / ratio
    ride_h = p["omni_wheel"]["outer_radius"] + w["pivot"][2]
    # Only the pinion still puts a ceiling on the ratio; the floor limit is now
    # a property of the pivot alone, so it is pass/fail rather than a ceiling.
    by_pinion = r_disc / MIN_PINION_RADIUS
    # The crank has to carry the leg CLEAR OF THE DRIVEN DISC: the leg lands on
    # the floor, not on the gear it is bolted to. With a direct mesh the disc
    # is half_span, so this is a constraint on the ENVELOPE --
    #     bike_width >= 2 * (half_span + r_disc) = 4 * half_span
    # -- and, unlike before, it does not move with the reduction.
    crank_reach = w["crank_length"] * np.sin(np.deg2rad(w["crank_deg"]))
    return {"disc_radius": r_disc, "pinion_radius": r_pinion,
            "pivot_height": ride_h,
            "crank_reach": crank_reach,
            "min_bike_width": 2.0 * (half_span + r_disc),
            "leg_stands_on_gear": crank_reach < r_disc,
            "grounds_out": r_disc > ride_h,
            "pinion_too_small": r_pinion < MIN_PINION_RADIUS,
            "max_ratio": by_pinion,
            "max_ratio_by": "pinion"}


LINKAGE_CFG = Path(__file__).resolve().parents[2] / "config" / "linkage" / "wing_linkage_locking.yaml"


def derive_linkage_roof(p: dict, cfg: dict) -> dict:
    """Re-derive the roof ridge from the LINKAGE's stow envelope.

    `params.derive_righting()` sizes the roof from the GEARED wing's envelope:
    radius = the stow half-span, axis at the wing TIP height, so the tips sit
    tangent to the circle and the crest ends up a full radius proud of them.
    That last part is what makes an inverted bike roll off instead of perching.

    The linkage's stowed wing is a different shape entirely -- a full-length
    panel running ground_clearance..(bike_height - half_span) -- and
    it was inheriting the geared roof unchanged. Its panel tops then landed
    LEVEL with the crest, so inverted the bike stood on two panel edges plus
    the ridge: a stable three-point stance. Measured, that lost 1 of 8 falls
    outright, resting at 180 deg on `roof, wing_left, wing_right`.

    Same rule, applied to the right envelope: axis at the panel top, radius the
    stow half-span. The crest then clears the panel by a radius again.
    """
    b = cfg["bike"]
    r_rear_mm = p["omni_wheel"]["outer_radius"] * 1000.0
    half_span_mm = b["bike_width"] / 2.0
    # Identical rule to params.derive_righting() for the geared pair: radius is
    # the stow half-span, axis a radius below the crest. `bike_height` is the
    # CREST in both files, so the panel tops out at the axis and sits tangent.
    return {
        "radius": half_span_mm / 1000.0,
        "height": (b["bike_height"] - half_span_mm - r_rear_mm) / 1000.0,
    }


def _add_case_sides(chassis, p: dict, plate_pos, plate_half, sim: dict) -> None:
    """The two FIXED plates per side that, with the stowed wing, close the wall.

    `plate_pos` / `plate_half` are the stowed wing plate's centre and
    half-extents in CHASSIS coordinates -- the case is defined off the wing
    rather than from its own numbers, so the three pieces cannot drift out of
    plane with each other.

    Skipped entirely when the `case_*` keys are absent, which is what keeps
    bike_params.yaml building unchanged.
    """
    w = p["righting"]["wings"]
    if "case_thickness" not in w:
        return
    th = w["case_thickness"]
    clear = w["case_clearance"] - p["omni_wheel"]["outer_radius"]   # -> axle frame
    rear_x = w["case_rear_x"]
    gap = w.get("case_gap", 0.0)
    m_each = w.get("case_mass", 0.015) / 2.0
    px, py, pz = plate_pos
    hx, _, hz = plate_half
    wing_lo, wing_front = pz - hz, px - hx

    for side in (1, -1):
        y = side * abs(py)
        # SKIRT: everything below the stowed wing, running the FULL length of
        # the case -- from `case_rear_x` forward to the wing's trailing edge --
        # not just the wing's own station. Below the wing there is nothing to
        # clear, so there is no reason to stop where the wing starts.
        skirt_front = px + hx
        if wing_lo > clear and skirt_front > rear_x:
            chassis.add_geom(
                name=f"case_skirt_{'left' if side > 0 else 'right'}",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[(skirt_front - rear_x) / 2, th / 2,
                      (wing_lo - gap - clear) / 2],
                pos=[(skirt_front + rear_x) / 2, y, (wing_lo - gap + clear) / 2],
                mass=m_each, contype=DYN_CONTYPE, conaffinity=DYN_CONAFF,
                **_part_contact(sim, "righting"),
                # Translucent: these panels sit directly between the camera and
                # the rear wheel in the `wheel` view, and the wheel is the whole
                # reason that view exists.
                rgba=[0.30, 0.32, 0.38, 0.30])
        # UPPER: the wing's silhouette continued rearward.
        if wing_front > rear_x:
            chassis.add_geom(
                name=f"case_upper_{'left' if side > 0 else 'right'}",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[(wing_front - gap - rear_x) / 2, th / 2, hz],
                pos=[(wing_front - gap + rear_x) / 2, y, pz],
                mass=m_each, contype=DYN_CONTYPE, conaffinity=DYN_CONAFF,
                **_part_contact(sim, "righting"),
                # Translucent: these panels sit directly between the camera and
                # the rear wheel in the `wheel` view, and the wheel is the whole
                # reason that view exists.
                rgba=[0.30, 0.32, 0.38, 0.30])


def _add_wing_linkage(spec: mujoco.MjSpec, chassis, p: dict, cfg: dict) -> None:
    """The four-bar wing mechanism (docs/plans/wing-linkage-design-and-optimization.md).

    An alternative to the gear train in `_add_wings`. Same job -- one servo,
    two mirrored-ish wings -- but the ratio VARIES through the stroke instead
    of being fixed, which is what lets the deployed pose sit at the crank's
    input-side dead point and hold the bike with no servo current.

    CLOSED LOOP, so it cannot be a pure tree. Each side is
        crank (one body, BOTH arms, hinged at the servo)
          -> coupler (hinged at that arm's tip, free end carries a site)
        wing (hinged at its own pivot on the chassis, carries a site)
    and an mjEQ_CONNECT between the two sites closes the four-bar. The crank is
    a SINGLE body with two arms because that is what it physically is: both
    arms keyed to one shaft, `angle_between_first_links` apart.

    FRAMES. The linkage config is millimetres measured from the FLOOR and the
    centreline; everything here is metres from the REAR AXLE. `wheel_radius`
    is the only conversion, and getting it wrong puts the whole mechanism a
    wheel-radius off the ground rather than failing loudly.
    """
    b, m_, st = cfg["bike"], cfg["mechanism"], cfg["stroke"]
    sim = p["sim"]
    w_ref = p["righting"]["wings"]          # mass/radius/servo reused from there
    r_rear = p["omni_wheel"]["outer_radius"]
    px = w_ref["pivot"][0]                  # fore/aft station, from the geared study

    def to_bike(y_mm, z_mm):
        """(y, z) mm above the floor -> (y, z) m relative to the rear axle."""
        return np.array([y_mm / 1000.0, z_mm / 1000.0 - r_rear])

    servo = to_bike(0.0, b["wheel_radius"] + m_["servo_offset"])
    pivot_z = to_bike(0.0, b["wheel_radius"])[1]
    half_span = b["bike_width"] / 2000.0
    pivot_y = m_["wing_pivot_offset"] / 1000.0
    stow_out = half_span - pivot_y
    wing_lo = to_bike(0.0, b["ground_clearance"])[1]
    # `bike_height` is the roof CREST, so the stowed panel tops out a roof
    # radius below it -- at the roof axis, where its tips sit tangent to the
    # rolling surface. Must match analysis/mechanism/wing_linkage.py::Linkage exactly:
    # this read `bike_height` directly for a while, which built a MuJoCo wing
    # a half-span longer than the one the 2D study was optimising.
    wing_hi = to_bike(0.0, b["bike_height"] - b["bike_width"] / 2.0)[1]

    crank = chassis.add_body(name="wing_crank", pos=[px, servo[0], servo[1]])
    crank.add_joint(name="wing_crank_joint", type=mujoco.mjtJoint.mjJNT_HINGE,
                    axis=[1, 0, 0])
    tips, attach0 = {}, {}
    for side, tag in ((-1, "right"), (1, "left")):
        ang = m_["first_link_angle_deg"] + (m_["angle_between_first_links"]
                                            if tag == "left" else 0.0)
        L = m_["wing_first_link_length"][tag] / 1000.0
        tip = L * np.array([np.cos(np.deg2rad(ang)), np.sin(np.deg2rad(ang))])
        tips[tag] = tip
        crank.add_geom(
            name=f"wing_crank_{tag}",
            type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.004, 0, 0],
            fromto=[0, 0, 0, 0, tip[0], tip[1]],
            mass=w_ref["mass"] * 0.15, contype=0, conaffinity=0,
            rgba=[0.5, 0.2, 0.6, 1])
        off = np.asarray(m_["wing_attach_offset"], float) / 1000.0
        attach0[tag] = (np.array([side * pivot_y, pivot_z])
                        + np.array([side * off[0], off[1]]))

    for side, tag in ((-1, "right"), (1, "left")):
        # Coupler: hinged at its crank tip, reaching to the attach point. Its
        # length is whatever closes the loop at STOW, exactly as the 2D study
        # derives it -- so the model and the study cannot disagree about it.
        tip_world = servo + tips[tag]
        vec = attach0[tag] - tip_world
        coup = crank.add_body(
            name=f"wing_coupler_{tag}", pos=[0.0, tips[tag][0], tips[tag][1]])
        coup.add_joint(name=f"wing_coupler_{tag}_joint",
                       type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0])
        coup.add_geom(
            name=f"wing_coupler_{tag}",
            type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.0035, 0, 0],
            fromto=[0, 0, 0, 0, vec[0], vec[1]],
            mass=w_ref["mass"] * 0.2, contype=0, conaffinity=0,
            rgba=[0.2, 0.6, 0.3, 1])
        coup.add_site(name=f"wing_coupler_{tag}_end",
                      pos=[0.0, vec[0], vec[1]], size=[0.003, 0, 0])

        wing = chassis.add_body(name=f"wing_{tag}",
                                pos=[px, side * pivot_y, pivot_z])
        wing.add_joint(name=f"wing_{tag}_joint",
                       type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0])
        # The wing is a flat PLATE alongside the bike: the bike lies ON it and
        # the mechanism levers it out, so the whole face is the contact.
        #
        # It was a capsule, which is a LINE contact — the bike could pitch
        # freely about it because nothing resisted rotation along the bike's
        # own axis. A plate with real fore/aft extent is what actually stops
        # that, and it is also what gets built. `panel_length_x` and
        # `panel_offset_x` are optional: without them the plate falls back to
        # the capsule's diameter, so existing configs build as before.
        lo = np.array([side * stow_out, wing_lo - pivot_z])
        hi = np.array([side * stow_out, wing_hi - pivot_z])
        th = w_ref.get("panel_thickness", 2 * w_ref["radius"])
        plate_x = w_ref.get("panel_length_x", 2 * w_ref["radius"])
        wing.add_geom(
            name=f"wing_{tag}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[plate_x / 2, th / 2, float(hi[1] - lo[1]) / 2],
            pos=[w_ref.get("panel_offset_x", 0.0),
                 float(lo[0]) - side * th / 2,
                 float(lo[1] + hi[1]) / 2],
            mass=w_ref["mass"], contype=DYN_CONTYPE, conaffinity=DYN_CONAFF,
            **_part_contact(sim, "righting"),
            rgba=[0.85, 0.2, 0.2, 1] if side < 0 else [0.2, 0.4, 0.8, 1])
        if side > 0:      # once, off the left plate; the right is its mirror
            # px is the linkage STATION; panel_offset_x is relative to it.
            # The wing geom carries the offset because it lives in the wing
            # body, but the case plates hang off the CHASSIS and need the
            # absolute station -- getting this wrong put the skirt 145 mm
            # behind the wing and silently dropped the upper panel.
            _add_case_sides(chassis, p,
                            (px + w_ref.get("panel_offset_x", 0.0),
                             side * pivot_y + float(lo[0]) - side * th / 2,
                             float(lo[1] + hi[1]) / 2),
                            (plate_x / 2, th / 2, float(hi[1] - lo[1]) / 2), sim)
        att_local = attach0[tag] - np.array([side * pivot_y, pivot_z])
        wing.add_site(name=f"wing_{tag}_attach",
                      pos=[0.0, att_local[0], att_local[1]], size=[0.003, 0, 0])

        eq = spec.add_equality()
        eq.type = mujoco.mjtEq.mjEQ_CONNECT
        eq.objtype = mujoco.mjtObj.mjOBJ_SITE
        eq.name1 = f"wing_coupler_{tag}_end"
        eq.name2 = f"wing_{tag}_attach"
        # STIFF. A loose loop closure shows up as the coupler visibly detaching
        # from the wing and as torque that goes somewhere other than the load;
        # the default let the joint drift ~0.5 mm in a smoke test.
        eq.solref = [0.002, 1.0]
        eq.solimp = [0.99, 0.9999, 1e-4, 0.5, 2.0]

    # One actuator, on the shared crank shaft.
    xc330 = p["servos"]["xc330_t181"]
    act = spec.add_actuator(name="wings")
    # NO ratio term, and that is not an oversight: the actuator IS the crank,
    # so N = 1 and N^2 = 1. `servo_kp` is at the servo shaft and the crank is
    # the servo shaft. The geared `arm`/`wings` builders square their N; this
    # one has none to square.
    act.set_to_position(kp=w_ref["servo_kp"], kv=w_ref["servo_kv"])
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "wing_crank_joint"
    act.forcerange = [-xc330["stall_torque"], xc330["stall_torque"]]
    for stype, suffix in ((mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
                          (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel")):
        sen = spec.add_sensor(name=f"wings_{suffix}")
        sen.type = stype
        sen.objtype = mujoco.mjtObj.mjOBJ_JOINT
        sen.objname = "wing_crank_joint"


def _add_wings(spec: mujoco.MjSpec, chassis, p: dict) -> None:
    """The wing-pair righting mechanism (build_model(..., wings=True)); the
    alternative to `_add_righting`'s single arm. See docs/plans/self-righting.md
    and the `righting.wings` block in bike_params.yaml.

    A mirrored wing per side, both driven by ONE servo through a gear train
    (meshed gears at the two pivots with a reversal on one side). The gear
    train is deliberately NOT modelled; all it contributes to the dynamics is

      inversion — a joint equality theta_left = mirror * theta_right, which IS
                  the reversal gear, and
      reduction — `gear_ratio`, folded into the actuator's forcerange and gains
                  exactly as the arm and the steering do.

    So the mechanism is one actuator on `wing_right_joint` and a constraint,
    and the servo's own datasheet torque is recovered by dividing the reported
    actuator force by the same ratio.

    Geometry. Each wing is a rigid dogleg: a short crank off the pivot, then
    the long leg to a foot. The two wings are MIRROR IMAGES through the XZ
    plane, which takes both halves — the geoms are mirrored in y here AND the
    joint angles carry opposite signs via the equality. Hinge axis is body +X
    and positive rotates toward -Y (the bike's right), the same convention the
    arm uses, so the right wing deploys at +d and the left at -d and the pair
    swings outboard and down together.

    `crank_deg` is measured from body +Z and cranks OUTBOARD, so the stowed leg
    lies alongside the bike rather than converging on the centreline. That is a
    packaging requirement the simulation cannot enforce and will not complain
    about — see the collision note below — because an inboard crank puts the
    stowed leg straight through the drive servos.

    The gear discs are drawn but weightless and non-colliding: they exist so a
    reduction can be judged on FIT, since the XC330 pinion has a minimum
    printable size and the disc it drives grows with the ratio. See
    `wing_fit` for the constraints that come out of that.

    Joint ranges are the mechanism's hard stops: [0, +deploy] on the right,
    [-deploy, 0] on the left, so the pair cannot be commanded backwards into
    the chassis. `deploy_deg` is set well past floor contact on purpose — if a
    stop rather than the floor takes the load, the actuator force reads low and
    a torque sweep would silently report the stroke as cheap.

    KNOWN MODELLING LIMIT: the wings carry the same DYN_CONTYPE/DYN_CONAFF as
    every other dynamic geom, so they collide with the floor and never with the
    bike's own geoms. Stowed-wing interference with the chassis is a geometric
    check, not something this simulation will catch.

    As with `_add_righting`, the CALLER makes the chassis lumps collidable."""
    w, sim = p["righting"]["wings"], p["sim"]
    px, py, pz = w["pivot"]
    crank = np.deg2rad(w["crank_deg"])
    deploy, stow = w["deploy_deg"], w["stow_deg"]

    # Servo + gear train ride on the chassis; only their mass matters here.
    # ON THE CENTRELINE, and lifted clear of where the two wing discs mesh:
    # they touch at y = 0, so a servo sitting at the pivot height would be
    # inside the mesh. Raising it by the disc radius puts its shaft above the
    # meshing point, where a pinion can reach one disc. The actual routing
    # (which disc it drives, and the fore/aft offset that lets the pinion clear
    # the other one) is a design detail -- what the model needs right is the
    # MASS on the centreline and at a plausible height, not the tooth geometry.
    fit = wing_fit(p)
    servo_z = pz + fit["disc_radius"]
    chassis.add_geom(
        name="servo_wings",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=np.array(p["servos"]["xc330_t181"]["box_size"]) / 2,
        pos=[px, 0.0, servo_z],
        mass=w["servo_mass"] + w["gearbox_mass"],
        contype=0,
        conaffinity=0,
        rgba=[0.1, 0.1, 0.1, 1],
    )
    # The driving pinion, at the servo. Drawn only, like the discs -- see
    # `wing_fit` for why its size is what limits the reduction. It drives ONE
    # disc; the other is carried by the direct wing-to-wing mesh, which is also
    # what reverses it.
    chassis.add_geom(
        name="wing_pinion",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[fit["pinion_radius"], w["gear_width"] / 2, 0],
        quat=_quat_z_to([1, 0, 0]),
        pos=[px, 0.0, servo_z],
        mass=0.0,
        contype=0,
        conaffinity=0,
        rgba=[0.4, 0.4, 0.45, 0.5],
    )

    # Split the per-wing mass: the foot is the heavy end, the two capsules
    # share the rest in proportion to their length.
    span = w["crank_length"] + w["length"]
    m_foot = w["mass"] * 0.4
    m_span = w["mass"] * 0.6

    for side, tag in ((1, "left"), (-1, "right")):
        # Outboard is +side * Y: +Y for the left wing, -Y for the right. The
        # crank leans the stowed leg AWAY from the centreline so it parks
        # alongside the bike instead of through the drive servos.
        elbow = np.array([0.0,
                          side * np.sin(crank) * w["crank_length"],
                          np.cos(crank) * w["crank_length"]])
        foot = elbow + np.array([0.0, 0.0, w["length"]])
        wing = chassis.add_body(name=f"wing_{tag}", pos=[px, side * py, pz])
        lo, hi = sorted((stow, -side * deploy))
        wing.add_joint(
            name=f"wing_{tag}_joint",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[1, 0, 0],
            # DEGREES: spec.compiler.degree defaults to 1, so a joint range is
            # read in degrees and converted at compile time. Passing radians
            # here does not error — it silently builds a +-2.4 deg stop.
            range=[lo, hi],
            limited=mujoco.mjtLimited.mjLIMITED_TRUE,
        )
        for name, a, b, mass in (
            (f"wing_{tag}_crank", np.zeros(3), elbow, m_span * w["crank_length"] / span),
            (f"wing_{tag}_leg", elbow, foot, m_span * w["length"] / span),
        ):
            wing.add_geom(
                name=name,
                type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                size=[w["radius"], 0, 0],
                fromto=np.concatenate([a, b]),
                mass=mass,
                contype=DYN_CONTYPE,
                conaffinity=DYN_CONAFF,
                **_part_contact(sim, "righting"),
                rgba=[0.85, 0.2, 0.2, 1],
            )
        # The foot. A bare SPHERE is a point contact, and a point contact is
        # what makes the torque trace spiky: the whole ground reaction acts at
        # one fixed radius from the pivot, so the moment arm is whatever the
        # geometry happens to give at that instant. Peak/mean over a stroke is
        # ~3.4, which means the servo is sized almost entirely by transients
        # and barely at all by the work it does.
        #
        # `rocker_deg` > 0 replaces it with a SKID: an arc of spheres sweeping
        # back from the tip about the wing pivot, at a radius growing linearly
        # from foot_radius to rocker_radius. The ground contact then MIGRATES
        # along the skid as the wing turns, the way a rocking chair rolls
        # instead of pivoting on a point, and the moment arm changes smoothly
        # rather than in steps. It is also the shape that is easy to actually
        # make -- a curved edge on a printed wing, not a separate part.
        rock = w.get("rocker_deg", 0.0)
        if rock <= 0.0:
            wing.add_geom(
                name=f"wing_{tag}_foot",
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[w["foot_radius"], 0, 0],
                pos=foot,
                mass=m_foot,
                contype=DYN_CONTYPE,
                conaffinity=DYN_CONAFF,
                **_part_contact(sim, "righting"),
                rgba=[0.85, 0.2, 0.2, 1],
            )
        else:
            n = int(w.get("rocker_segments", 6))
            r_tip = float(w["foot_radius"])
            r_heel = float(w.get("rocker_radius", r_tip))
            reach = float(np.linalg.norm(foot))          # pivot -> tip
            phi0 = np.arctan2(foot[1], foot[2])          # tip bearing, in-plane
            for i in range(n):
                fr = i / max(n - 1, 1)
                a = phi0 - side * np.deg2rad(rock) * fr  # sweep BACK from the tip
                rad = reach - (r_heel - r_tip) * fr      # skid rises toward the heel
                wing.add_geom(
                    name=f"wing_{tag}_foot" if i == 0 else f"wing_{tag}_skid{i}",
                    type=mujoco.mjtGeom.mjGEOM_SPHERE,
                    size=[r_tip + (r_heel - r_tip) * fr, 0, 0],
                    pos=[0.0, rad * np.sin(a), rad * np.cos(a)],
                    mass=m_foot / n,
                    contype=DYN_CONTYPE,
                    conaffinity=DYN_CONAFF,
                    **_part_contact(sim, "righting"),
                    rgba=[0.85, 0.2, 0.2, 1],
                )
        # The driven gear, fixed to the wing and centred on its pivot. Drawn
        # only: weightless (the mass is already in `mass`/`gearbox_mass`) and
        # non-colliding, because what it is here for is judging whether the
        # thing FITS -- against the floor, against its opposite number, and
        # against the chassis -- not what it weighs.
        wing.add_geom(
            name=f"wing_{tag}_gear",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[fit["disc_radius"], w["gear_width"] / 2, 0],
            quat=_quat_z_to([1, 0, 0]),        # disc axis = the hinge axis
            mass=0.0,
            contype=0,
            conaffinity=0,
            rgba=[0.9, 0.3, 0.3, 0.35],
        )

    # THE REVERSAL GEAR: theta_left = mirror * theta_right. Same joint-equality
    # pattern as the roller couplings above, and the only thing that makes one
    # servo drive two wings.
    eq = spec.add_equality()
    eq.type = mujoco.mjtEq.mjEQ_JOINT
    eq.name1, eq.name2 = "wing_left_joint", "wing_right_joint"
    eq.data[:5] = [0.0, w["mirror"], 0.0, 0.0, 0.0]
    eq.solref = [0.005, 1.0]

    # One actuator for the pair, on the driven (right) wing. Torque at the
    # MECHANISM = servo stall x the reduction; the study divides by the same
    # ratio so a swept number reads against the XC330 datasheet directly.
    tau = p["servos"]["xc330_t181"]["stall_torque"] * w["gear_ratio"]
    act = spec.add_actuator(name="wings")
    # Squared: see the note on the arm's actuator.
    act.set_to_position(kp=w["servo_kp"] * w["gear_ratio"] ** 2,
                        kv=w["servo_kv"] * w["gear_ratio"] ** 2)
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "wing_right_joint"
    act.forcerange = [-tau, tau]
    # No ctrlrange: the stroke is 135 deg at the wing, which is 405 deg at the
    # servo through the 3:1 — this needs EXTENDED POSITION (multi-turn) mode on
    # the real XC330, same as the steering actuator.

    for stype, suffix in (
        (mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
        (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel"),
    ):
        s = spec.add_sensor(name=f"wings_{suffix}")
        s.type = stype
        s.objtype = mujoco.mjtObj.mjOBJ_JOINT
        s.objname = "wing_right_joint"


# `_smaller`, not the bare `swing_linkage.yaml`, because that is the design
# the CAD path builds -- `cad.swing_linkage.CONFIG` -- and CAD is downstream of
# the decision. The two disagreed: teleop and analysis/mechanism/swing_linkage.py drove
# one geometry while the part being made was another. Which config actually won
# on 2026-09-02/03 is NOT recorded anywhere: the plan doc says that work lives
# "only in docs/status.md", and status.md no longer carries it.
SWING_LINKAGE_CFG = (Path(__file__).resolve().parents[2]
                     / "config" / "linkage" / "swing_linkage_smaller.yaml")


class SwingLinkageSolver:
    """Where every link of the co-rotating four-bar sits, at any crank angle.

    CLOSED FORM -- two circle-circle intersections per side, no solver and no
    iteration. Exists because there are two callers that must not disagree:

      * `_add_swing_linkage`, which needs the REST pose to lay the bodies out;
      * `hw/telemetry.apply_pose`, which needs EVERY pose, because the mirror
        renders the bike without stepping it.

    The second is the one that forced this out of a nested function. A closed
    kinematic loop in MuJoCo is held by `mjEQ_CONNECT`, and an equality is only
    satisfied by the constraint solver during a dynamics step -- `mj_forward`
    computes constraint forces, not constraint-satisfying positions. So the
    mirror, which deliberately never steps, cannot be handed a crank angle and
    left to work the rest out: writing the crank alone and calling `mj_forward`
    leaves the couplers and wings wherever they were and the mechanism visibly
    comes apart. Every joint in the loop has to be written, and this is what
    knows where they go.

    Verified against the model it builds: writing `pose(t)` into `qpos` and
    calling `mj_forward` leaves both `mjEQ_CONNECT` site pairs coincident to
    better than 1e-9 m at 21 travels across the full +-136.6 deg stroke. That
    is the check that matters -- the arithmetic here agreeing with itself
    proves nothing, agreeing with the constraint the compiler emitted does.

    ANGLES ARE FRAME-FREE. The config is millimetres from the floor and the
    centreline; the model is metres from the rear axle. That conversion is a
    translation, and a translation does not move an angle, so this works in the
    config's own units for positions and returns joint angles that are correct
    in the model without any conversion at all.

    Sibling of `analysis/mechanism/swing_linkage.py`'s `SwingLinkage`, which answers
    design questions (reach, transmission, clearance) about the same geometry
    and is deliberately not imported: `analysis/` is not on the path, and a
    study that changes when someone asks it a new question is the wrong
    dependency for a model builder. The arithmetic that overlaps is the
    circle-circle solve and the branch invariant, which is a dozen lines.
    """

    def __init__(self, cfg: dict, r_rear: float = 0.0):
        b, m_ = cfg["bike"], cfg["mechanism"]

        def to_bike(y_mm, z_mm):
            return np.array([y_mm / 1000.0, z_mm / 1000.0 - r_rear])

        self.servo = to_bike(0.0, b["wheel_radius"] + m_["servo_offset"])
        self.pivot_y = m_["wing_pivot_x"] / 1000.0
        self.pivot_z = to_bike(0.0, b["wheel_radius"] + m_["wing_pivot_z"])[1]
        self.crank = m_["crank_length"] / 1000.0
        self.coupler = m_["coupler_length"] / 1000.0
        self.rocker = m_["rocker_length"] / 1000.0
        self.between = m_["angle_between_cranks"]
        self.travel_max = np.deg2rad(float(
            (cfg.get("stroke") or {}).get("crank_travel_deg", 0.0)))
        # The assembly branch, taken once at rest. A four-bar cannot change
        # which way its coupler-rocker elbow bends without coming apart, so
        # this is what picks the reachable root out of the circle-circle pair
        # at every other travel -- and unlike "nearest to the last answer" it
        # makes `pose` a function of the angle alone, so it can be called in
        # any order from any frame.
        self._rest = {}
        for side in (-1, 1):
            j0 = self._joint_raw(side, 0.0, want=None)
            if j0 is None:
                # A loop that will not close AT REST is a broken config, not a
                # stroke that ran out -- say so here rather than letting a None
                # fall through into the arithmetic below, where it surfaces as
                # a TypeError with the link lengths nowhere in sight.
                raise ValueError(
                    f"swing linkage does not close at rest on side {side}: "
                    f"crank {self.crank*1e3:.1f} coupler {self.coupler*1e3:.1f} "
                    f"rocker {self.rocker*1e3:.1f} mm cannot reach the pivot")
            self._rest[side] = (j0, _elbow_sign(j0, self.crank_tip(side, 0.0),
                                                self.pivot(side)))

    def pivot(self, side: int) -> np.ndarray:
        return np.array([side * self.pivot_y, self.pivot_z])

    def arm_dir(self, side: int, travel: float = 0.0) -> np.ndarray:
        """Unit vector along one crank arm. Both arms are on ONE body
        `angle_between_cranks` apart, so a single `travel` moves both."""
        a = np.deg2rad(90.0 - side * self.between / 2.0) + travel
        return np.array([np.cos(a), np.sin(a)])

    def crank_tip(self, side: int, travel: float = 0.0) -> np.ndarray:
        return self.servo + self.crank * self.arm_dir(side, travel)

    def rest_joint(self, side: int) -> np.ndarray:
        """The rocker joint at rest -- where the coupler meets the wing."""
        return self._rest[side][0]

    def _joint_raw(self, side: int, travel: float, want):
        p, c = self.pivot(side), self.crank_tip(side, travel)
        d = c - p
        L = float(np.linalg.norm(d))
        if L == 0 or L > self.rocker + self.coupler \
                or L < abs(self.rocker - self.coupler):
            return None                      # the loop cannot close: assembly limit
        a_ = (self.rocker ** 2 - self.coupler ** 2 + L ** 2) / (2 * L)
        h2 = self.rocker ** 2 - a_ ** 2
        if h2 < 0.0:
            return None
        h_ = np.sqrt(h2)
        base = p + a_ * d / L
        perp = np.array([-d[1], d[0]]) / L
        cands = [base + h_ * perp, base - h_ * perp]
        if want is None:
            # Seeding at rest: the OUTBOARD branch. The inboard one folds the
            # rocker through the chassis, and a four-bar assembled on the wrong
            # branch cannot be driven onto the right one -- it is a different
            # machine, not a different pose.
            return max(cands, key=lambda q: abs(q[0]))
        ok = [q for q in cands if _elbow_sign(q, c, p) == want]
        return ok[0] if len(ok) == 1 else None

    def joint(self, side: int, travel: float):
        return self._joint_raw(side, travel, self._rest[side][1])

    def pose(self, travel: float) -> dict | None:
        """Joint name -> angle [rad] for the whole mechanism. None past the
        assembly limit, which is an answer rather than an error.

        Every angle is RELATIVE TO REST, because that is how the bodies were
        laid out: the builder draws each link in its rest direction, so a joint
        at zero is the rest pose by construction.
        """
        out = {"swing_crank_joint": float(travel)}
        for side, tag in ((-1, "right"), (1, "left")):
            j = self.joint(side, travel)
            if j is None:
                return None
            j0, p = self.rest_joint(side), self.pivot(side)
            out[f"swing_wing_{tag}_joint"] = _wrap_pi(
                _bearing(j - p) - _bearing(j0 - p))
            # The coupler hangs off the CRANK body, so its own joint carries
            # only what the crank has not already turned -- subtracting the
            # travel is not a correction, it is the frame it is measured in.
            out[f"swing_coupler_{tag}_joint"] = _wrap_pi(
                _bearing(j - self.crank_tip(side, travel))
                - _bearing(j0 - self.crank_tip(side, 0.0)) - travel)
        return out


def _elbow_sign(j, c, p) -> float:
    """Which way the coupler-rocker elbow bends, as +-1. THE assembly
    invariant: it still separates the two roots at a toggle, where the
    crank-coupler elbow has gone straight and cannot decide anything."""
    v, w = j - p, c - j
    return float(np.sign(v[0] * w[1] - v[1] * w[0]))


def _bearing(v) -> float:
    return float(np.arctan2(v[1], v[0]))


def _wrap_pi(a: float) -> float:
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def _add_swing_linkage(spec: mujoco.MjSpec, chassis, p: dict, cfg: dict,
                       tip_mass: float = 0.0, module: dict | None = None,
                       rigid: bool = False) -> None:
    """Co-rotating FOUR-BAR wing pair (build_model(..., swing_linkage=True)).

    `module` is bike_params' `righting.module` (resolved): THE BIKE'S OWN
    righting module, V2. With it the wings are its BLADES (two convex mesh
    pieces each, blade and toe, from `blade_outline`, whose toes stop the
    stroke against each other) and every mass is the module's CAD estimate,
    at its station. Without it, a study config: the flat box panel and the
    `righting.wings` masses, as V1 was always built.

    The driveable counterpart to analysis/mechanism/swing_linkage.py, which until now was
    a planar study with no model behind it -- the optimised geometries could be
    looked at but not driven, trained on, or collided.

    Same closed-loop construction as `_add_wing_linkage`, and the difference is
    the one that defines this mechanism:

        _add_wing_linkage   two crank arms `angle_between_first_links` apart,
                            with per-side link lengths, driving a MIRRORED pair
                            -- both wings deploy outward together.
        this                two crank arms `angle_between_cranks` apart on the
                            same shaft with ONE set of link lengths shared by
                            both sides, so the pair CO-ROTATES: one wing swings
                            down and out while the other comes up and in.

    Sharing the lengths is what makes the rest pose symmetric BY CONSTRUCTION
    rather than by tuning. A co-rotating pair rests in the middle of its range,
    and an asymmetric rest pose is a standing roll bias the balance controller
    trims out forever -- so the shared lengths make that unrepresentable.

    CLOSED LOOP, so it cannot be a pure tree, exactly as the mirrored linkage:
        crank (one body, BOTH arms, hinged at the servo)
          -> coupler (hinged at that arm's tip, free end carries a site)
        wing (hinged at its own pivot on the chassis, carries a site)
    and an mjEQ_CONNECT between the two sites closes each four-bar.

    RIGID (`build_model(..., righting_rigid=True)`): the same bodies, masses,
    geoms and contacts, laid out at crank 0 -- the stow pose -- with NO joints,
    no loop closures, no `swing` actuator and no crank sensors. A body with no
    joint is welded to its parent, so the module's mass and inertia ride on
    the chassis exactly where the jointed build puts them at stow, but there
    is nothing to solve: on the M4 the jointed module costs ~1.27x per
    `mj_step` (5 DOF and 6 equality rows). The wings do NOT touch the floor
    (no contact, no floor sensors; see the loop below).
    For training a policy that does not drive the module; whichever module
    `righting.module` describes is the one made rigid, so there is no second
    copy of it to keep in step. What it gives up: the wings cannot hang or
    shake on their linkage, and their servo draws nothing.

    FRAMES. The config is millimetres from the FLOOR and the centreline, as the
    2D study uses; everything here is metres from the REAR AXLE. `wheel_radius`
    is the only conversion and getting it wrong puts the whole mechanism a
    wheel radius off the ground rather than failing loudly.
    """
    b, m_, st = cfg["bike"], cfg["mechanism"], cfg["stroke"]
    sim = p["sim"]
    # A study four-bar reuses the wing pair's mass and servo; the module has its own.
    w_ref = p["righting"].get("wings") if module is None else None
    r_rear = p["omni_wheel"]["outer_radius"]
    px = (float(module["station_x"]) if module is not None
          else w_ref["pivot"][0])            # fore/aft station
    # Masses: the module's own when building it, else the study's split of
    # `righting.wings.mass` (crank 15 % per arm, coupler 20 %, panel 100 %).
    m_arm = (module["crank"]["mass"] / 2.0 if module is not None
             else w_ref["mass"] * 0.15)
    m_coupler = (module["coupler"]["mass"] if module is not None
                 else w_ref["mass"] * 0.2)

    def to_bike(y_mm, z_mm):
        return np.array([y_mm / 1000.0, z_mm / 1000.0 - r_rear])

    # ONE description of this geometry, shared with the station -- see
    # SwingLinkageSolver, which the mirror also drives to render the mechanism
    # at angles this builder never sees.
    sl = SwingLinkageSolver(cfg, r_rear)
    servo, crank_len = sl.servo, sl.crank
    pivot_z = sl.pivot_z
    rest = np.deg2rad(m_["wing_angle_from_rocker"])
    norm_off = m_["wing_norm_offset"] / 1000.0
    z_max = m_["wing_z_max"] / 1000.0

    # Panel bottom sits at ground clearance, DERIVED rather than configured --
    # the same convention the 2D study uses, so the two cannot disagree about
    # where the panel starts.
    ground_clear = to_bike(0.0, b["ground_clearance"])[1]

    def rest_joint(side):
        return sl.pivot(side), sl.rest_joint(side)

    # `wing_angle_mode: vertical_rest` DERIVES the panel bearing so the panels
    # stand vertical at rest, exactly as `wing_z_min` below is derived so the
    # panel bottom sits at ground clearance. Reproduced here rather than read
    # from the file for the same reason: analysis/mechanism/swing_linkage.py resolves it
    # too, and a hand-written config that has not been through that study's
    # `--save` carries the UNRESOLVED `wing_angle_from_rocker` -- so a builder
    # that only read the number would model a splayed mechanism while the study
    # modelled a vertical one, from one file, silently.
    mode = m_.get("wing_angle_mode", "fixed")
    if mode in ("vertical_rest", "flat_deploy"):
        # `flat_deploy` pins the panel FLAT at the deployed toggle instead of
        # upright at rest. The study resolves both into the same key, and a
        # saved config carries the number -- this is the fallback for a
        # hand-written config that has not been through `--save`, and for
        # `vertical_rest` it is exact. For `flat_deploy` the toggle solve lives
        # in the study; a config using it must be saved from there.
        if mode == "vertical_rest":
            pv, j0 = rest_joint(-1)
            r0 = j0 - pv
            rest = np.arctan2(r0[1], r0[0]) - np.pi / 2.0
    elif mode != "fixed":
        raise ValueError(f"wing_angle_mode: expected 'fixed', 'vertical_rest' "
                         f"or 'flat_deploy', got {mode!r}")

    if module is not None:
        # The module's FIXED parts -- cases, bulkhead, bridge, the steel wing
        # rod and the XC330 -- as one inertia box on the chassis at their
        # centroid (module frame: out, up from the rod, fore). No contact:
        # the chassis lumps and the roof already make the shell.
        # One geom per part (righting.module.fixed), `righting_fixed_<part>`;
        # a cylinder lies along the bike (the wing rod).
        for key, fx in module["fixed"].items():
            at = np.asarray(fx["at"], float) / 1000.0
            cyl = fx.get("type", "box") == "cylinder"
            chassis.add_geom(
                name=f"righting_fixed_{key}",
                type=mujoco.mjtGeom.mjGEOM_CYLINDER if cyl else mujoco.mjtGeom.mjGEOM_BOX,
                size=([fx["size"][0], fx["size"][1] / 2, 0] if cyl
                      else np.asarray(fx["size"], float) / 2.0),
                quat=[0.70711, 0.0, 0.70711, 0.0] if cyl else [1.0, 0.0, 0.0, 0.0],
                pos=[px + at[2], -at[0], sl.pivot_z + at[1]],
                mass=fx["mass"], contype=0, conaffinity=0,
                rgba=[0.55, 0.55, 0.58, 1] if cyl else [0.3, 0.45, 0.75, 1])
        # Its XC330's case, on its own: the crank's servo, behind the rod.
        if "servo_case" in module:
            sc = module["servo_case"]
            at = np.asarray(sc["at"], float) / 1000.0
            chassis.add_geom(
                name="servo_righting", type=mujoco.mjtGeom.mjGEOM_BOX,
                size=np.asarray(sc["size"], float) / 2.0,
                pos=[px + at[2], -at[0], sl.pivot_z + at[1]],
                mass=p["servos"][module.get("servo", "xc330_t181")]["mass"],
                contype=0, conaffinity=0, rgba=[0.1, 0.1, 0.1, 1])
        # Lead ballast under it; 0 g is not fitted, and adds no geom.
        bl = module.get("ballast")
        if bl is not None and bl["mass"] > 0.0:
            at = np.asarray(bl["at"], float) / 1000.0
            chassis.add_geom(
                name="righting_ballast", type=mujoco.mjtGeom.mjGEOM_BOX,
                size=np.asarray(bl["size"], float) / 2.0,
                pos=[px + at[2], -at[0], sl.pivot_z + at[1]],
                mass=bl["mass"], contype=0, conaffinity=0,
                rgba=[0.45, 0.45, 0.5, 1])
    crank = chassis.add_body(name="swing_crank", pos=[px, servo[0], servo[1]])
    # The servo's gearbox friction at its no-load static value, for loops that
    # step without the servo model; CurrentBasedPositionServo makes it
    # load-proportional (gearbox_friction.py).
    if not rigid:
        crank_j = crank.add_joint(
            name="swing_crank_joint", type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[1, 0, 0],
            frictionloss=float(p["servos"]["xc330_t181"]["friction_static_nm"]))
        if module is not None:
            crank_j.armature = float(module["crank_armature"])  # the XC330 rotor, GUESS
        crank_j.solref_friction = gearbox_friction.solref(spec.option.timestep)
        crank_j.solimp_friction = gearbox_friction.SOLIMP
    tips = {}
    for side, tag in ((-1, "right"), (1, "left")):
        tip = crank_len * sl.arm_dir(side, 0.0)
        tips[tag] = tip
        crank.add_geom(
            name=f"swing_crank_{tag}",
            type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.004, 0, 0],
            fromto=[0, 0, 0, 0, tip[0], tip[1]],
            mass=m_arm, contype=0, conaffinity=0,
            rgba=[0.5, 0.2, 0.6, 1])

    for side, tag in ((-1, "right"), (1, "left")):
        pivot, joint0 = rest_joint(side)
        c = servo + tips[tag]

        coup = crank.add_body(name=f"swing_coupler_{tag}",
                              pos=[0.0, tips[tag][0], tips[tag][1]])
        # DAMPED. The loop's passive joints need dissipation or the mechanism
        # rings: with the crank held at a commanded angle the plate was seen
        # wandering 56 -> 222 mm while the crank itself sat within 0.07 deg of
        # its target. mjEQ_CONNECT is a 3-DOF point weld and every hinge here is
        # about +X, so one constraint row is redundant and the solver has slack
        # to chatter in; damping is what makes the pose settle instead. It is
        # also physically real -- these are bearings, not ideal pins.
        if not rigid:
            coup.add_joint(name=f"swing_coupler_{tag}_joint",
                           type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0],
                           damping=[0.002, 0, 0])
        vec = joint0 - c
        coup.add_geom(
            name=f"swing_coupler_{tag}",
            type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.0035, 0, 0],
            fromto=[0, 0, 0, 0, vec[0], vec[1]],
            mass=m_coupler, contype=0, conaffinity=0,
            rgba=[0.2, 0.6, 0.3, 1])
        coup.add_site(name=f"swing_coupler_{tag}_end",
                      pos=[0.0, vec[0], vec[1]], size=[0.003, 0, 0])

        wing = chassis.add_body(name=f"swing_wing_{tag}",
                                pos=[px, side * sl.pivot_y, pivot_z])
        if not rigid:
            wing.add_joint(name=f"swing_wing_{tag}_joint",
                           type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0],
                           damping=[0.002, 0, 0])
        # The rocker IS the wing: the panel is rigid with it, hung at
        # `wing_angle_from_rocker` off its bearing and offset normal to it.
        r = joint0 - pivot
        rdir = r / float(np.linalg.norm(r))
        wa = np.arctan2(rdir[1], rdir[0]) + side * rest
        w_hat = np.array([np.cos(wa), np.sin(wa)])
        n_hat = np.array([w_hat[1], -w_hat[0]])
        origin = (joint0 - pivot) + side * norm_off * n_hat
        z_min = float((ground_clear - pivot_z - origin[1]) / w_hat[1])
        lo_p, hi_p = origin + z_min * w_hat, origin + z_max * w_hat
        # The print theme (orange and pop blue ASA): right wing orange, left blue.
        rgba = ASA_ORANGE if side < 0 else POP_BLUE
        if module is None:
            mid = 0.5 * (lo_p + hi_p)
            length = float(np.linalg.norm(hi_p - lo_p))
            wing.add_geom(
                name=f"swing_wing_{tag}",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                size=[w_ref.get("panel_length_x", 0.030), 0.003, length / 2],
                pos=[0.0, mid[0], mid[1]],
                quat=_quat_z_to([0.0, float(w_hat[0]), float(w_hat[1])]),
                mass=w_ref["mass"], contype=DYN_CONTYPE, conaffinity=DYN_CONAFF,
                **_part_contact(sim, "righting"), rgba=rgba)
        else:
            # THE BLADE, from its front section (righting.module.blade_file):
            # the right wing's outline, stowed, mm out from the centreline and
            # up from the floor, extruded over its fore/aft span. Placed in
            # this body's frame relative to its pivot -- the wing rod, which
            # every outline point turns about -- so at crank 0 it sits exactly
            # where the file draws it. In CONVEX pieces (`_convex_pieces`):
            # MuJoCo collides a mesh as its convex hull, and the outline is
            # not convex. The piece holding outline point 1 (top, inner) is
            # the blade, `swing_wing_<side>`; the one holding point 3 (the toe
            # tip) is `_toe`; any others `_p<n>`. V2 gives exactly two, blade
            # 1 2 5 6 and toe 2 3 4 5.
            ol = np.asarray(module["blade_outline"], float)
            floor_z = to_bike(0.0, 0.0)[1]

            def local(pt):
                # `out` is away from the centreline: side = -1 is the right
                # wing, on -y
                return np.array([side * pt[0] / 1000.0,
                                 floor_z + pt[1] / 1000.0 - pivot_z])
            y0, y1 = (v / 1000.0 for v in module["blade_y"])
            cut = _convex_pieces(ol)
            blade_i = next(i for i, q in enumerate(cut) if 0 in q)
            toe_i = next((i for i, q in enumerate(cut) if 2 in q and i != blade_i), None)
            order = [blade_i] + ([toe_i] if toe_i is not None else []) + \
                [i for i in range(len(cut)) if i not in (blade_i, toe_i)]
            pieces = tuple(("" if i == blade_i else "_toe" if i == toe_i else f"_p{n}", cut[i])
                           for n, i in enumerate(order))
            areas = [abs(_shoelace(ol[idx])) for _, idx in pieces]
            for (suffix, idx), a in zip(pieces, areas):
                q = [local(ol[i]) for i in idx]
                mesh = spec.add_mesh(name=f"swing_wing_{tag}{suffix}_mesh")
                mesh.uservert = np.array([[x, yz[0], yz[1]] for x in (y0, y1)
                                          for yz in q]).flatten()
                wing.add_geom(
                    name=f"swing_wing_{tag}{suffix}",
                    type=mujoco.mjtGeom.mjGEOM_MESH,
                    meshname=f"swing_wing_{tag}{suffix}_mesh",
                    mass=module["blade"]["mass"] * a / sum(areas),
                    contype=BLADE_CONTYPE, conaffinity=BLADE_CONAFF,
                    **_part_contact(sim, "righting"), rgba=rgba)
            # The rest of the wing body -- rocker, knuckle, the steel rocker
            # pin, the stub and the wing's screws (params.wing_hub_mass) -- as
            # one point mass at their centroid (module frame: out, up from
            # the rod, fore).
            hub = np.asarray(module["wing_hub"]["at"], float) / 1000.0
            wing.add_geom(
                name=f"swing_wing_{tag}_hub",
                type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.006, 0, 0],
                pos=[hub[2], side * hub[0], hub[1]],
                mass=wing_hub_mass(module), contype=0, conaffinity=0,
                rgba=[0.5, 0.5, 0.5, 1])
            # The tip-mass study's "far end": the blade point farthest from
            # the rod.
            lo_p = hi_p = max((local(pt) + 0.0 for pt in ol),
                              key=lambda q: float(np.linalg.norm(q)))
        if tip_mass:
            # A point mass at the panel's far end from the pivot, for the
            # balance-by-inertia study (rl_general_nodiff.yaml). NO CONTACT:
            # the panel's own geom already covers the tip, and a wing that
            # reaches the floor is what `wing_touch_fails` is there to catch.
            tip = max((lo_p, hi_p), key=lambda q: float(np.linalg.norm(q)))
            wing.add_geom(
                name=f"swing_wing_{tag}_tip_mass",
                type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.008, 0, 0],
                pos=[0.0 if module is None else
                     0.5 * sum(module["blade_y"]) / 1000.0,
                     float(tip[0]), float(tip[1])], mass=float(tip_mass),
                contype=0, conaffinity=0, rgba=[0.15, 0.15, 0.15, 1])
        if rigid:
            # NO CONTACT when welded (user, 2026-10-14): a rigid module is for
            # policies that never use it, and a stowed blade reaches the floor
            # only in a fall -- first at ~53 deg roll, past which no policy
            # recovers, and the env ends the episode at 60. Colliding, a V3
            # blade could PROP a fallen bike at ~56 deg, under that cutoff
            # (seen at rest after uncontrolled falls, 2026-10-14). The C
            # solver did not care (12.4 vs 12.6 us per mj_step); MJX checks
            # every candidate pair every step, and the blades were 12 % of it.
            # Nothing to sense either, so no floor sensor and no closure.
            for g in wing.geoms:
                g.contype = 0
                g.conaffinity = 0
            continue
        # Does this wing touch anything on the WORLD body (the floors)?
        # MuJoCo's own contact sensor, 1.0 when it does, read by
        # general_env's `wing_touch_fails` every substep at no Python cost.
        sen = spec.add_sensor(name=f"swing_wing_{tag}_floor")
        sen.type = mujoco.mjtSensor.mjSENS_CONTACT
        sen.objtype = mujoco.mjtObj.mjOBJ_BODY
        sen.objname = f"swing_wing_{tag}"
        sen.reftype = mujoco.mjtObj.mjOBJ_BODY
        sen.refname = "world"
        sen.intprm[0] = 1                    # data: "found"
        sen.intprm[2] = 1                    # one match is enough
        att = joint0 - pivot
        wing.add_site(name=f"swing_wing_{tag}_attach",
                      pos=[0.0, att[0], att[1]], size=[0.003, 0, 0])

        eq = spec.add_equality()
        eq.type = mujoco.mjtEq.mjEQ_CONNECT
        eq.objtype = mujoco.mjtObj.mjOBJ_SITE
        eq.name1 = f"swing_coupler_{tag}_end"
        eq.name2 = f"swing_wing_{tag}_attach"
        # STIFF, same reasoning as the mirrored linkage: a loose closure shows
        # up as the coupler visibly detaching and as torque going somewhere
        # other than the load.
        eq.solref = [0.002, 1.0]
        eq.solimp = [0.99, 0.9999, 1e-4, 0.5, 2.0]

    if rigid:
        return      # no crank to drive or sense
    xc330 = p["servos"][cfg.get("servo", "xc330_t181")] if isinstance(
        cfg.get("servo", "xc330_t181"), str) else p["servos"]["xc330_t181"]
    act = spec.add_actuator(name="swing")
    # N = 1: the actuator IS the crank. Same as the mirrored linkage above.
    # The module's own gains; a study four-bar -- or a params file from
    # before 2026-10-21, when the module had none -- borrows the wing pair's.
    g = (module if module is not None and "servo_kp" in module
         else p["righting"]["wings"])
    act.set_to_position(kp=g["servo_kp"], kv=g["servo_kv"])
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "swing_crank_joint"
    # THE CONFIG'S OWN TORQUE LIMIT, not the servo's stall torque. Every
    # swing-linkage config carries the figure the mechanism was optimised
    # around -- `limits.torque_nm` in the newer ones, `stroke.goal_current_nm`
    # in the older -- and both were ignored, so the actuator got the full
    # 0.8 Nm datasheet stall against a design sized for 0.55 (or 0.44). Through
    # a four-bar whose transmission peaks near toggle, that surplus is enough
    # to throw the bike off the ground on a step command.
    #
    # A Dynamixel's goal_current is exactly this: a cap on the torque the
    # position loop may use, which makes the wing RISE rather than snap. Fall
    # back to stall torque only when a config names no limit at all.
    tau_cap = (cfg.get("limits") or {}).get("torque_nm")
    if tau_cap is None:
        tau_cap = (cfg.get("stroke") or {}).get("goal_current_nm")
    tau_cap = float(tau_cap) if tau_cap else float(xc330["stall_torque"])
    act.forcerange = [-tau_cap, tau_cap]
    trav = np.deg2rad(float(st["crank_travel_deg"]))
    # SIGNED range, unlike the mirrored linkage's one-way travel: -t deploys
    # one side and +t the other, and clamping it to [0, t] would silently make
    # the mechanism one-sided.
    act.ctrlrange = [-trav, trav]
    act.ctrllimited = True
    for stype, suffix in ((mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
                          (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel")):
        sen = spec.add_sensor(name=f"swing_{suffix}")
        sen.type = stype
        sen.objtype = mujoco.mjtObj.mjOBJ_JOINT
        sen.objname = "swing_crank_joint"
    # The linkage's bearing loads, for the load term of its friction
    # (righting_servo.LinkageLoad): what each body's parent applies to it, at
    # its hinge -- the chassis on the crank (its two journals together), the
    # crank on each coupler (its crankpin), the chassis on each wing (its
    # rod). The coupler's other pin is the same force: a two-force member.
    # Native FORCE sensors, from the cfrc_int the AHRS accelerometer already
    # forces, as the headset's (no Python cost). Invisible (group 5).
    for body in ("swing_crank", "swing_coupler_left", "swing_coupler_right",
                 "swing_wing_left", "swing_wing_right"):
        spec.body(body).add_site(name=f"{body}_hinge", pos=[0.0, 0.0, 0.0],
                                 group=5, rgba=[0, 0, 0, 0])
        sen = spec.add_sensor(name=f"{body}_load")
        sen.type = mujoco.mjtSensor.mjSENS_FORCE
        sen.objtype = mujoco.mjtObj.mjOBJ_SITE
        sen.objname = f"{body}_hinge"


SWING_CFG = Path(__file__).resolve().parents[2] / "config" / "linkage" / "swing_wings.yaml"


def _add_swing_wings(spec: mujoco.MjSpec, chassis, p: dict, cfg: dict) -> None:
    """Co-rotating wing pair (build_model(..., swing=True)); the THIRD righting
    mechanism, after `arm` and the mirrored `wings`. See config/linkage/swing_wings.yaml
    for why the coupling sign is the whole difference.

    ONE SIGN separates this from `_add_wings`: the joint equality is
    theta_left = +1 * theta_right rather than -1. A direct gear mesh reverses,
    which is what makes the stock pair mirrored and side-agnostic; an idler or
    a belt does not, which makes this pair co-rotate and lets it put one wing
    down while the other tucks up. Everything else here follows from that:

      * THE RANGE IS TWO-SIDED. `_add_wings` gives each joint a one-sided range
        (left [-deploy, 0], right [0, deploy]) because the mirrored stroke only
        ever goes one way. Co-rotation needs +-deploy on BOTH, and getting this
        wrong is silent: the two one-sided ranges intersect only at zero, so a
        co-rotating pair built with them simply cannot move.
      * THE REST POSE IS A SYMMETRIC V, at +-`rest_deg` from vertical, so the
        centre position carries no lateral CoM offset. A co-rotating pair that
        rested off-centre would be a standing roll bias the balance controller
        trims out forever.
      * THERE IS JOINT DAMPING. `_add_wings` has none, which is fine for a
        quasi-static torque reading but not here, where the whole point of the
        lower reduction is tip SPEED. Without b = tau_stall/w_noload referred
        through the ratio, a position actuator drives the wing arbitrarily fast
        and every strike number is fiction.
    """
    servo = p["servos"][cfg["servo"]]
    px, py, pz = cfg["pivot"]
    rest = np.deg2rad(float(cfg["rest_deg"]))
    L = float(cfg["length"])
    ratio = float(cfg["gear_ratio"])
    deploy = float(cfg["deploy_deg"])
    plate, sim = cfg["plate"], p["sim"]

    tau = servo["stall_torque"] * ratio
    w_wing = servo["no_load_rpm"] * 2 * np.pi / 60.0 / ratio

    for side, tag in ((1, "left"), (-1, "right")):
        wing = spec_body = chassis.add_body(
            name=f"swing_{tag}", pos=[px, side * py, pz])
        wing.add_joint(
            name=f"swing_{tag}_joint",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[1, 0, 0],
            range=[-deploy, deploy],      # DEGREES: spec.compiler.degree is on
            limited=mujoco.mjtLimited.mjLIMITED_TRUE,
            damping=[tau / w_wing, 0, 0],
        )
        # Leg direction at rest: splayed OUTBOARD by `rest_deg` from +Z. The
        # plate's long axis runs along it and its broad face leads the swing,
        # which is the face that meets the ball.
        d = np.array([0.0, side * np.sin(rest), np.cos(rest)])
        wing.add_geom(
            name=f"swing_{tag}_plate",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[plate["x_length"] / 2, plate["thickness"] / 2, L / 2],
            pos=(L / 2) * d,
            # Rotate local +Z onto the leg direction; the plate is then thin
            # along the swing tangent and broad across it.
            quat=_quat_z_to(d),
            mass=float(cfg["mass"]),
            contype=DYN_CONTYPE,
            conaffinity=DYN_CONAFF,
            **_part_contact(sim, "righting"),
            rgba=[0.9, 0.55, 0.1, 1],
        )

    # THE COUPLING, and the one line that defines this mechanism.
    eq = spec.add_equality()
    eq.type = mujoco.mjtEq.mjEQ_JOINT
    eq.name1, eq.name2 = "swing_left_joint", "swing_right_joint"
    eq.data[:5] = [0.0, 1.0, 0.0, 0.0, 0.0]     # +1 = co-rotate; -1 would mirror
    eq.solref = [0.005, 1.0]

    # DEFEAT THE PARENT-CHILD CONTACT FILTER. MuJoCo excludes contacts between
    # a body and its parent, and both wings hang off the chassis -- so without
    # explicit pairs the rising wing sweeps clean through the frame, the drive
    # servos and the battery, and the stroke looks fine while being physically
    # impossible. That is exactly how the first version of this mechanism ran
    # at 45 deg past its real limit. The pairs make the model REFUSE the pose
    # rather than leaving `deploy_deg` as a number someone has to trust.
    for tag in ("left", "right"):
        for other in ("chassis_box", "servo_drive_left", "servo_drive_right"):
            if not any(g.name == other for g in chassis.geoms):
                continue
            pair = spec.add_pair()
            pair.geomname1 = f"swing_{tag}_plate"
            pair.geomname2 = other
            pair.condim = sim["condim"]

    act = spec.add_actuator(name="swing")
    # Squared: see the note on the arm's actuator in `righting_fit`.
    act.set_to_position(kp=cfg["servo_kp"] * ratio ** 2,
                        kv=cfg["servo_kv"] * ratio ** 2)
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "swing_right_joint"
    act.forcerange = [-tau, tau]
    act.ctrlrange = [-np.deg2rad(deploy), np.deg2rad(deploy)]
    act.ctrllimited = True

    for stype, suffix in ((mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
                          (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel")):
        s = spec.add_sensor(name=f"swing_{suffix}")
        s.type = stype
        s.objtype = mujoco.mjtObj.mjOBJ_JOINT
        s.objname = "swing_right_joint"


def swing_poses(cfg: dict, r_rear: float) -> dict:
    """The three teleop positions and where each puts the two feet [mm above
    the floor]. Lives here so the model and the numbers cannot drift apart."""
    rest = np.deg2rad(float(cfg["rest_deg"]))
    L, pz, py = float(cfg["length"]), float(cfg["pivot"][2]), float(cfg["pivot"][1])
    out = {}
    for name, th in (("right", np.deg2rad(cfg["deploy_deg"])),
                     ("centre", 0.0),
                     ("left", -np.deg2rad(cfg["deploy_deg"]))):
        near = pz + r_rear + L * np.cos(rest + abs(th))
        far = pz + r_rear + L * np.cos(rest - abs(th))
        out[name] = {"theta_deg": float(np.degrees(th)),
                     "down_foot_z": min(near, far) if th else near,
                     "up_foot_z": max(near, far) if th else far,
                     "down_foot_y": py + L * np.sin(rest + abs(th))}
    return out


FLYWHEEL_AXIS = {"roll": [1.0, 0.0, 0.0], "yaw": [0.0, 0.0, 1.0]}


def _add_flywheel(spec: mujoco.MjSpec, chassis, p: dict, cfg: dict) -> None:
    """A reaction wheel on the chassis (build_model(..., flywheel=True)).

    Config comes from the caller's `flywheel_cfg` (the one study that builds
    this, analysis/mechanism/flywheel.py, reads config/archive/flywheel.yaml), NOT
    `bike_params.yaml`, because
    that file is hashed into `params_digest` and this study has not been
    decided. Same pattern as the wing linkage.

    TWO THINGS HERE ARE EASY TO GET WRONG AND BOTH CHANGE THE ANSWER.

    1. INERTIA IS SET EXPLICITLY, not derived from the geom. MuJoCo's solid
       cylinder gives I = m r^2 / 2; a rim-weighted wheel is I = m r^2. That
       factor of two is not cosmetic — the radius is capped by the 80 mm body
       and momentum goes as m r^2, so rim-weighting is the only free doubling
       on the table. Drawing the geom at the true radius and *also* getting
       the rim inertia needs `explicitinertial`.

    2. THE SPEED LIMIT IS JOINT DAMPING, not a clamp. A DC motor delivers
       tau = tau_stall * (1 - w / w_noload), which is exactly a torque source
       in parallel with damping b = tau_stall / w_noload. Modelled that way,
       the momentum budget H = I w_noload enforces ITSELF: the wheel simply
       cannot be driven past its no-load speed, and the saturation that
       defines a reaction wheel's usefulness emerges from the physics instead
       of from a hand-written limit that a policy could be tuned against.

       Referred through a step-up ratio N (flywheel revs per servo rev):
           tau_fw = tau_servo / N,   w_fw = w_servo * N,
           b_fw   = tau_fw / w_fw = tau_servo / (N^2 * w_servo).
    """
    servo = p["servos"][cfg["servo"]]
    axis = str(cfg["axis"]).lower()
    if axis not in FLYWHEEL_AXIS:
        raise ValueError(f"flywheel axis {axis!r}; expected one of {sorted(FLYWHEEL_AXIS)}")

    n = float(cfg["gear_ratio"])
    m, r = float(cfg["mass"]), float(cfg["radius"])
    inertia_spin = m * r * r * float(cfg["rim_fraction"])
    # Transverse inertia of a ring/disc is half the polar value; the wheel is
    # rigid about those axes anyway, so only the spin term does any work.
    inertia_trans = inertia_spin / 2

    tau_servo = servo["stall_torque"]
    w_servo = servo["no_load_rpm"] * 2 * np.pi / 60.0
    tau_fw = tau_servo / n
    w_fw = w_servo * n
    damping = tau_fw / w_fw

    # The mount and gear train are chassis mass, not wheel mass — they do not
    # spin, so lumping them into the wheel would inflate the momentum budget.
    chassis.add_geom(
        name="flywheel_bracket",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.015, 0.015, 0.006],
        pos=cfg["pos"],
        mass=float(cfg["bracket_mass"]),
        contype=0,
        conaffinity=0,
        rgba=[0.35, 0.35, 0.4, 1],
    )

    wheel = chassis.add_body(name="flywheel", pos=cfg["pos"])
    wheel.add_joint(
        name="flywheel_joint",
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=FLYWHEEL_AXIS[axis],
        damping=damping,
    )
    wheel.add_geom(
        name="flywheel_disc",
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[r, 0.004, 0],
        quat=_quat_z_to(FLYWHEEL_AXIS[axis]),
        mass=m,
        contype=0,          # a reaction wheel that touches anything is a bug
        conaffinity=0,
        rgba=[0.85, 0.65, 0.15, 0.85],
    )
    wheel.explicitinertial = True
    wheel.mass = m
    wheel.ipos = [0.0, 0.0, 0.0]
    wheel.inertia = ([inertia_trans, inertia_trans, inertia_spin] if axis == "yaw"
                     else [inertia_spin, inertia_trans, inertia_trans])

    act = spec.add_actuator(name="flywheel")
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "flywheel_joint"
    act.gainprm[0] = 1.0
    act.ctrlrange = [-tau_fw, tau_fw]
    act.ctrllimited = True
    act.forcerange = [-tau_fw, tau_fw]
    act.forcelimited = True

    s = spec.add_sensor(name="flywheel_vel")
    s.type = mujoco.mjtSensor.mjSENS_JOINTVEL
    s.objtype = mujoco.mjtObj.mjOBJ_JOINT
    s.objname = "flywheel_joint"
    s = spec.add_sensor(name="flywheel_pos")
    s.type = mujoco.mjtSensor.mjSENS_JOINTPOS
    s.objtype = mujoco.mjtObj.mjOBJ_JOINT
    s.objname = "flywheel_joint"


def flywheel_budget(p: dict, cfg: dict) -> dict:
    """The four numbers that decide whether a reaction wheel is worth building,
    without running any physics. Kept next to `_add_flywheel` so the model and
    the arithmetic cannot drift apart."""
    servo = p["servos"][cfg["servo"]]
    n = float(cfg["gear_ratio"])
    inertia = float(cfg["mass"]) * float(cfg["radius"]) ** 2 * float(cfg["rim_fraction"])
    w_fw = servo["no_load_rpm"] * 2 * np.pi / 60.0 * n
    tau_fw = servo["stall_torque"] / n
    return {
        "inertia": inertia,
        "tau_max": tau_fw,
        "w_max": w_fw,
        "momentum": inertia * w_fw,       # the whole of the authority
        "spin_up_s": inertia * w_fw / tau_fw,
        "added_mass": float(cfg["mass"]) + float(cfg["bracket_mass"]),
    }


def _add_world(spec: mujoco.MjSpec, p: dict) -> None:
    sim = p["sim"]
    # Checkered floor. Not decoration: against a plain plane the bike has no
    # visual reference at all, so translation is invisible in any tracked
    # camera -- it reads as a bike wobbling on the spot while the world stays
    # put. `run_drive._overlay` draws a grid for the same reason, but that one
    # is +-3 m of scene geoms tied to the teleop dial; a texture is unbounded,
    # costs no geom budget, and shows up in every recording.
    tex = spec.add_texture(
        name="floor_grid",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        width=300, height=300,
        rgb1=[0.78, 0.78, 0.80], rgb2=[0.86, 0.86, 0.88],
    )
    mat = spec.add_material(name="floor_grid")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor_grid"
    # texuniform + texrepeat in WORLD units: one square per FLOOR_GRID_M, so
    # the squares stay the same physical size whatever floor_size is and can
    # be read as a distance scale.
    mat.texuniform = True
    pitch = sim.get("floor_grid_m") or FLOOR_GRID_M
    mat.texrepeat = [1.0 / pitch, 1.0 / pitch]
    # Matte. The material default (specular 0.5) puts a specular highlight on
    # the floor from the DIRECTIONAL sun, and on a flat plane that is a broad
    # smear rather than a small glint -- it washed the checker out across the
    # middle of every plan view, which defeats the point of having a grid.
    # Measured centre-minus-corner brightness: +15.0 at specular 0.5, -3.4 at
    # 0 (i.e. uniform). A floor is not a shiny surface anyway.
    mat.specular = 0.0
    mat.shininess = 0.0
    # FLOOR TILT IS BAKED AT SPEC TIME, because it cannot be set later:
    # mj_kinematics only walks bodies 1..nbody, so a world-body geom's
    # `geom_quat` is read at compile and writing it (or `data.geom_xmat`) on a
    # live model changes nothing at all -- silently, with the bike sliding
    # exactly as it did on the level floor.
    #
    # Which is why SEVERAL floors are compiled rather than one being rotated.
    # `sim.floor_tilt_steps` is a list of tilt angles in degrees; each becomes
    # its own plane, and only the first is collidable and visible. What CAN be
    # changed at runtime is `geom_contype`/`geom_conaffinity` (collision
    # filtering reads them every step) and `geom_rgba` -- so teleop phases one
    # floor in and the rest out without a rebuild. `run_drive.activate_floor`
    # is the switch.
    #
    # Tilting the FLOOR rather than gravity is the version that keeps world Z
    # vertical, which is what `extract_state`'s roll is measured against
    # (balance.py:77) -- so the standing roll offset a real AHRS sees on a
    # slope appears here too. Tilting gravity instead leaves world Z equal to
    # the floor normal, the policy loses its gravity reference, and it coasts
    # downhill uncorrected: measured 5-30x more drift than the truth.
    #
    # The cost: every height in this file is measured from a LEVEL floor and is
    # wrong on a tilted one away from the origin, by tan(tilt) per metre. All
    # the planes pass through the origin, so they coincide THERE and nowhere
    # else -- which is why switching floors is paired with a respawn.
    #
    # Absent by default -> exactly one level floor, byte-identical to before.
    # `floor_tilt_deg` is the single-floor spelling and stays supported: it is
    # what analysis/policy/pen_slope.py sets, and when this grew into a LIST for the
    # teleop dial, dropping it would have left that script silently building
    # LEVEL floors and drawing figures that looked fine and meant nothing.
    steps = sim.get("floor_tilt_steps")
    if not steps:
        steps = [float(sim.get("floor_tilt_deg", 0.0) or 0.0)]
    steps = list(steps)
    bearing = float(sim.get("floor_tilt_bearing_deg", 0.0) or 0.0)
    for idx, tilt in enumerate(steps):
        tilt = float(tilt)
        quat = [1.0, 0.0, 0.0, 0.0]
        if abs(tilt) > 1e-12:
            th, br = np.deg2rad(tilt), np.deg2rad(bearing)
            axis = np.array([-np.sin(br), np.cos(br), 0.0])   # z x normal
            quat = [np.cos(th / 2), *(np.sin(th / 2) * axis)]
        live = idx == 0
        spec.worldbody.add_geom(
            # The first keeps the bare name `floor`: it is what every other
            # module looks up (record.py's camera framing, the contact_parts
            # priority split, analysis/contact/floor_sweep.py), and those must not have
            # to know how many floors exist.
            name="floor" if live else f"floor_tilt{idx}",
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            material="floor_grid",
            quat=quat,
            size=[sim["floor_size"], sim["floor_size"], 0.1],
            # EVERY floor is compiled COLLIDABLE, even the ones that start
            # inert. The compiler PRUNES a geom with contype=0 AND
            # conaffinity=0 from the collision structures for good, so one
            # compiled inert can never be switched on later -- it silently
            # never generates a contact and the bike drops through it. They
            # are compiled live and switched off below instead, which is
            # reversible. Measured: compiled-inert plane -> ncon 0 forever;
            # compiled-live then zeroed -> toggles both ways.
            contype=FLOOR_CONTYPE,
            conaffinity=FLOOR_CONAFF,
            condim=sim["condim"],
            friction=_contact_friction(sim),
            # Translucent ONLY when several floors are compiled, i.e. the
            # teleop dial: the command dial sits just above the surface and
            # goes under it on a slope, and 75% lets it read through. A
            # single-floor model -- every recording, every analysis figure --
            # keeps a fully opaque floor, so none of those change.
            rgba=[0.85, 0.85, 0.85,
                  (_FLOOR_ALPHA if len(steps) > 1 else 1.0) if live else 0.0],
        )
    # DIRECTIONAL, not positional. A point light at the origin lights the bike
    # only while it stays near the origin -- drive a few metres and it falls
    # off into flat grey, which shows up in any recording with real
    # translation (the drive scripts, and the righting demo especially, which
    # ends ~8 m out). Directional light has no falloff, so the bike is lit the
    # same wherever it is. Added by `_add_sun`, once the body it rides on
    # exists.


# The sun's world position at qpos0, and its direction.
_SUN_POS, _SUN_DIR = np.array([0.5, 0.3, 2.0]), [-0.2, -0.1, -1.0]
# Half-width of the shadow map around the sun when it TRACKS the bike: the
# bike and its near surroundings, at full sharpness (8192 texels over 6 m is
# 0.7 mm). See tune_lighting.
SHADOW_HALF_M = 3.0


def _add_sun(body, origin) -> None:
    """The directional sun. Its `pos` sets no lighting -- a directional light
    has none -- but MuJoCo CENTRES THE SHADOW MAP ON IT (a square of half-size
    shadowclip * stat.extent). On the world body that pinned the shadows to
    the origin: sharp there and gone a few metres out, or, sized to cover a
    whole floor, blocky everywhere (30 m: 7 mm texels, user, 2026-10-10). On
    the CHASSIS with mode trackcom it follows the bike at a fixed world
    offset, direction fixed in the world, so a small sharp map goes wherever
    the bike does. Rendered at x = 0 and 10 m: sharp at both. Viewing only:
    no physics reads a light. `origin` is the body's world position at
    qpos0, so the sun starts where it always was."""
    sun = body.add_light(name="sun", pos=list(_SUN_POS - np.asarray(origin)),
                         dir=_SUN_DIR)
    sun.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
    if body.name != "world":
        sun.mode = mujoco.mjtCamLight.mjCAMLIGHT_TRACKCOM


def _apply_options(spec: mujoco.MjSpec, p: dict) -> None:
    sim = p["sim"]
    spec.option.timestep = sim["timestep"]
    spec.option.integrator = INTEGRATORS[sim["integrator"]]
    spec.option.cone = CONES[sim["cone"]]
    spec.option.impratio = sim["impratio"]
    # SPARSE, where MuJoCo's auto picks dense below 60 dofs. The same constraint
    # problem stored without its zeros: one step agrees with dense to ~1e-13,
    # and mj_step takes 28 us against 48 with the crank live and a blade down
    # (M4, 2026-12-07; docs/plans/wings-in-the-policy.md, "Training speed").
    # A solver setting, not the plant, so it is here and not in bike_params.
    # gpu/env.py puts it back to auto: MJWarp's sparse path is different code.
    spec.option.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
    # Contact stiffness, on the main default so every geom inherits it. This
    # ran on MuJoCo's stock [0.02, 1] until it was measured: at a 20 ms
    # contact time constant the rollers sank 2.1-2.8 mm into the floor under a
    # hold command -- a fifth of the 11 mm roller radius, and near-identical
    # across five different policies, which is the signature of the contact
    # model rather than the controller setting the behaviour. Penetration goes
    # with the square of the time constant, so 5 ms is ~16x stiffer.
    # NOTE the equality solrefs elsewhere in this file are also 0.005 but are
    # a different constraint class (gear couplings), and never governed this.
    spec.default.geom.solref = list(sim["contact_solref"])
    # Set to the value MuJoCo was already defaulting to, so this is a physics
    # no-op -- but it stops being an invisible inherited choice, and `dmin`
    # confounds both bench tests (see the note in bike_params.yaml).
    spec.default.geom.solimp = list(sim["contact_solimp"])


def build_spec(
    params: dict | None = None,
    variant: str = "full",
    training_wheels: bool = False,
    hockey: bool = False,
    payload: bool = True,
    righting: bool = False,
    wings: bool = False,
    linkage: bool = False,
    linkage_cfg: str | Path | None = None,
    flywheel: bool = False,
    flywheel_cfg: str | Path | None = None,
    swing: bool = False,
    swing_cfg: str | Path | None = None,
    swing_linkage: bool | None = None,
    swing_linkage_cfg: str | Path | None = None,
    rig: dict | None = None,
    swing_tip_mass: float = 0.0,
    righting_rigid: bool = False,
) -> mujoco.MjSpec:
    """`rig`: a RESOLVED floor-rig config (see `floor_rig.resolve`). The whole
    bike is built exactly as usual, freejoint included, and the rig's
    yaw/tilt/roll/pitch chain is appended after everything else with its last
    body welded to the chassis -- so every existing qpos, ctrl and sensor
    index is unchanged.

    `righting_rigid`: the four-bar (the righting module, or a study one)
    built with no joints, welded at its stow pose -- mass, inertia and
    contacts without the dynamics. See `_add_swing_linkage`."""
    p = params or load_params()
    spec = mujoco.MjSpec()
    spec.modelname = f"aow_bike_{variant}"
    _apply_options(spec, p)
    _add_world(spec, p)

    if variant == "testbed":
        _add_sun(spec.worldbody, [0, 0, 0])     # the bike stays on its stand
        stand = spec.worldbody.add_body(
            name="stand",
            pos=[0, 0, p["omni_wheel"]["outer_radius"] + p["testbed"]["stand_clearance"]],
        )
        stand.add_geom(  # static, no joint -> welded to the world
            name="stand_post",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[0.01, 0.05, 0.005],
            pos=[0, 0, 0.06],
            mass=0.2,
            contype=0,
            conaffinity=0,
            rgba=[0.5, 0.55, 0.6, 1],
        )
        _add_aow(spec, stand, p)
        drivetrain_model.edit_spec(spec, p)
        return spec
    if variant != "full":
        raise ValueError(f"unknown variant {variant!r}; expected 'full' or 'testbed'")

    # THE BIKE'S RIGHTING MODULE IS THE DEFAULT (2026-10-09): `swing_linkage`
    # None builds bike_params' `righting.module` -- V2, the diamond with its
    # blades -- unless another mechanism was asked for, each of which is an
    # ALTERNATIVE to it (four wings, double-counted mass). False is the
    # wingless bike every export before then trained on; True with a
    # `swing_linkage_cfg` is a study four-bar (V1: swing_linkage_smaller.yaml)
    # with its flat panels; True without one is the module again.
    if swing_linkage is None:
        swing_linkage = (not (righting or wings or linkage or swing)
                         and "module" in (p.get("righting") or {}))
    module = (p["righting"]["module"]
              if swing_linkage and swing_linkage_cfg is None else None)

    bike, ow = p["bike"], p["omni_wheel"]
    r_rear, r_front = ow["outer_radius"], bike["front_wheel"]["radius"]

    # Chassis frame: origin at the rear axle center, +X toward the front wheel.
    chassis = spec.worldbody.add_body(name="chassis", pos=[0, 0, r_rear])
    chassis.add_freejoint()
    _add_sun(chassis, [0, 0, r_rear])
    # The chassis lumps are inertia primitives, not contact shapes — normally
    # nothing above the wheels can touch anything, which is exactly right for a
    # bike that stays upright. A FALLEN bike lands on them, so the righting
    # study turns them into the outer shell they physically are. The v2 bike
    # has a real outer shell -- the rollcage, with the blades and wheels --
    # and every lump sits inside it, so there they stay inertia only.
    rollcage = module is not None and "rollcage" in p["righting"]
    shell = ((DYN_CONTYPE, DYN_CONAFF)
             if (righting or wings or swing or swing_linkage) and not rollcage
             else (0, 0))
    ch = bike["chassis"]
    # The residual's own box -- or, when it is spread over the frame parts,
    # a massless invisible one, kept as the old studies' contact envelope
    # (the swing wings' contact pairs name it).
    chassis.add_geom(
        name="chassis_box",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=np.array(ch["box_size"]) / 2,
        pos=ch["com_pos"],
        mass=0.0 if ch.get("spread") else ch["mass"],
        contype=shell[0],
        conaffinity=shell[1],
        condim=p["sim"]["condim"],
        friction=_contact_friction(p["sim"]),
        rgba=[0.2, 0.4, 0.7, 0.0 if ch.get("spread") else 0.08],
    )
    # Every rigid part on the frame (bike.frame_parts): its mass split over
    # its geoms by `share`. Geom name = the entry's name, `_<i>` after it
    # when there are several; a servo entry takes its mass from `servos:`.
    def part_rgba(name):
        if name.startswith("servo"):
            return [0.1, 0.1, 0.1, 1]
        if "belt" in name:
            return [0.15, 0.15, 0.15, 1]
        return [0.62, 0.66, 0.72, 1] if name.startswith("drive") else [0.75, 0.75, 0.78, 1]
    masses = {k: p["servos"][v["servo"]]["mass"] if "servo" in v else v["mass"]
              for k, v in bike["frame_parts"].items()}
    # chassis.spread: the residual rides on the frame parts in proportion to
    # their mass, instead of as a box of its own (see bike.chassis).
    # A part marked `residual: false` (the cables) takes no share.
    shares = sum(v for k, v in masses.items()
                 if bike["frame_parts"][k].get("residual", True))
    spread = 1.0 + (ch["mass"] / shares if ch.get("spread") else 0.0)
    for name, part in bike["frame_parts"].items():
        geoms = part["geoms"]
        k_res = spread if part.get("residual", True) else 1.0
        for i, g in enumerate(geoms):
            share = g.get("share", 1.0 / len(geoms))
            gname = name if len(geoms) == 1 else f"{name}_{i}"
            kind = g.get("type", "box")
            extra = {}
            if kind == "prism":
                extra = {"type": mujoco.mjtGeom.mjGEOM_MESH,
                         "meshname": _prism_mesh(spec, f"{gname}_mesh", g["outline"], g["across"])}
            elif kind == "cylinder":
                extra = {"type": mujoco.mjtGeom.mjGEOM_CYLINDER, "size": [g["size"][0], g["size"][1] / 2, 0]}
            else:
                extra = {"type": mujoco.mjtGeom.mjGEOM_BOX, "size": np.array(g["size"]) / 2}
            if kind != "prism":
                extra.update(pos=g["pos"], quat=g.get("quat", [1.0, 0.0, 0.0, 0.0]))
            chassis.add_geom(
                name=gname, mass=masses[name] * share * k_res,
                contype=shell[0], conaffinity=shell[1],
                condim=p["sim"]["condim"], friction=_contact_friction(p["sim"]),
                rgba=part_rgba(name), **extra)
    lumps = [("ahrs", bike["ahrs"])]
    # Untethered running gear. On by default: the bike we are actually
    # building carries it, and a policy trained without it is optimistic
    # about a bike that does not exist. payload=False recovers the tethered
    # bike for comparison. See docs/plans/untethered-setup.md.
    if payload:
        lumps += [(f"payload_{k}", v) for k, v in bike["payload"].items()]
    rgba = {"ahrs": [0.7, 0.1, 0.1, 1], "payload_battery": [0.9, 0.5, 0.1, 1],
            "payload_pi": [0.2, 0.7, 0.3, 1], "payload_u2d2": [0.15, 0.3, 0.6, 1],
            "payload_power_board": [0.8, 0.75, 0.2, 1]}
    for name, part in lumps:
        chassis.add_geom(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=np.array(part["box_size"]) / 2,
            pos=part["pos"],
            quat=part.get("quat", [1.0, 0.0, 0.0, 0.0]),
            mass=part["mass"],
            contype=shell[0],
            conaffinity=shell[1],
            condim=p["sim"]["condim"],
            friction=_contact_friction(p["sim"]),
            rgba=rgba.get(name, [0.75, 0.75, 0.78, 1]),
        )
    # The IMU's sensors: at the housing's centre, on the CHASSIS axes -- the
    # frame the bike's mount calibration delivers (bike.ahrs, sim_ahrs).
    chassis.add_site(name="ahrs_site", pos=bike["ahrs"]["pos"])

    if training_wheels:
        tw = p["training_wheels"]
        for side, tag in ((1, "left"), (-1, "right")):
            chassis.add_geom(
                name=f"training_wheel_{tag}",
                type=mujoco.mjtGeom.mjGEOM_SPHERE,
                size=[tw["radius"], 0, 0],
                pos=[tw["pos_x"], side * tw["half_span"], tw["radius"] + tw["clearance"] - r_rear],
                mass=0.001,
                contype=DYN_CONTYPE,
                conaffinity=DYN_CONAFF,
                condim=3,
                friction=[0.05, 0.0, 0.0],  # near-frictionless casters
                rgba=[0.9, 0.9, 0.2, 1],
            )

    # Steering: axis tilted back by rake, front axle offset forward of the axis.
    rake = np.deg2rad(bike["rake_deg"])
    steer_axis = np.array([-np.sin(rake), 0.0, np.cos(rake)])  # up-back
    offset_dir = np.array([np.cos(rake), 0.0, np.sin(rake)])  # perp, axis -> axle
    steer = chassis.add_body(
        name="steer", pos=[bike["wheelbase"], 0, r_front - r_rear]  # origin at front axle
    )
    # steer_clip decides whether the back-EMF droop kv lives on the actuator,
    # INSIDE its force clip (`total`), or on the joint, OUTSIDE it (`duty`, the
    # firmware's mode-4 law). See the note at actuators.steer_clip.
    steer_clip = p["actuators"].get("steer_clip", "total")
    if steer_clip not in ("duty", "total"):
        raise ValueError(f"actuators.steer_clip: 'duty' or 'total', "
                         f"got {steer_clip!r}")
    steer_kv = p["actuators"]["steer_kv"]
    steer.add_joint(
        name="steer_joint",
        type=mujoco.mjtJoint.mjJNT_HINGE,
        axis=steer_axis,
        pos=-bike["fork_offset"] * offset_dir,  # axis line passes behind the axle
        damping=[steer_kv if steer_clip == "duty" else 0.0, 0, 0],
        # The servo's reflected rotor inertia (actuators.steer_armature,
        # measured 2026-10-17). Absent -> 0, the plant before it.
        armature=float(p["actuators"].get("steer_armature", 0.0)),
        # The XC330's gearbox friction at its no-load static value, referred
        # through the steering gear. gearbox_friction.attach_steer makes it
        # load-proportional in loops that call its pre_step; the rest keep this.
        # MuJoCo's default friction softness here, deliberately: see
        # gearbox_friction.SOLIMP.
        frictionloss=float(p["servos"][steer_servo_name(p)]["friction_static_nm"])
        * float(bike["steering"]["gear_ratio"]),
    )
    # The headset's reaction, for the headset friction's load term
    # (gearbox_friction.attach_steer): a FORCE sensor reads what the chassis
    # applies to the steer body, in this site's frame -- z along the steer
    # axis (the thrust face), x/y across it (the bushing). The wheel's and
    # fork's weight and inertia and the bike's pitch are all in it. Native,
    # from the cfrc_int the AHRS accelerometer already forces: no measurable
    # cost (interleaved, 2026-09-30). Invisible (group 5, alpha 0).
    q_axis = np.zeros(4)
    mujoco.mju_quatZ2Vec(q_axis, steer_axis)
    steer.add_site(name="headset_site", pos=-bike["fork_offset"] * offset_dir,
                   quat=q_axis, group=5, rgba=[0, 0, 0, 0])
    fork_top = -bike["fork_offset"] * offset_dir + 0.10 * steer_axis
    steer.add_geom(
        name="fork",
        type=mujoco.mjtGeom.mjGEOM_CAPSULE,
        size=[0.005, 0, 0],
        fromto=np.concatenate([[0, 0, 0], fork_top]),
        mass=bike["fork_mass"],
        contype=0,
        conaffinity=0,
        rgba=[0.6, 0.6, 0.65, 1],
    )

    fw = bike["front_wheel"]
    tire = spec.add_mesh(name="front_tire")
    verts, fw_width, fw_side = geometry.tyre_vertices(fw, p["sim"]["mesh_segments"])
    tire.uservert = verts.flatten()
    play = p.get("wheel_play") or {}
    # the headset's lever: its pivot (the fork top) above the ground contact
    head = _play_body(steer, "headset_play", play.get("headset"),
                      float(fork_top[2]) + r_front, {"tilt": offset_dir}, pos=fork_top)
    hub_f = _play_body(head, "front_axle_play", play.get("front_axle"), r_front,
                       {"yaw": (0, 0, 1), "camber": (1, 0, 0)})
    front = hub_f.add_body(name="front_wheel")
    spin = front.add_joint(name="front_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0])
    # The front axle's dry friction [N m], `bike.front_wheel.axle_friction_nm`
    # (optional; in bike_params since 2026-10-31, measured): the axle nut since
    # 2026-10-28 makes the wheel "roll a bit tight".
    if fw.get("axle_friction_nm"):
        spin.frictionloss = float(fw["axle_friction_nm"])
    front.add_geom(
        name="front_tire",
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname="front_tire",
        quat=_Y_AXIS_QUAT,
        mass=fw["mass"],
        contype=DYN_CONTYPE,
        conaffinity=DYN_CONAFF,
        **_part_contact(p["sim"], "front_tire"),
        rgba=TIRE_BLACK,                # the spoke cover drawn on it below
    )
    # the cover sizes itself to the tyre as built (a `profile` derives both)
    _add_tire_quarters(spec, front, {**fw, "width": fw_width,
                                     "shoulder_radius": fw["radius"] - fw_side},
                       p["sim"]["mesh_segments"])

    _add_aow(spec, chassis, p)

    # Steering actuator: XC330 (or `bike.steering.servo`) in extended position
    # mode through the steering gear.
    xc330 = p["servos"][steer_servo_name(p)]
    ratio = bike["steering"]["gear_ratio"]
    act = spec.add_actuator(name="steer")
    # Under `duty` the actuator is kp ONLY, so forcerange clips kp*err alone --
    # the duty -- and the joint's damping subtracts kv*w after it. Exactly
    # tau = clip(kp*err, +-stall) - kv*w, with no per-step Python.
    act.set_to_position(kp=p["actuators"]["steer_kp"],
                        kv=0.0 if steer_clip == "duty" else steer_kv)
    act.trntype = mujoco.mjtTrn.mjTRN_JOINT
    act.target = "steer_joint"
    act.forcerange = [-xc330["stall_torque"] * ratio, xc330["stall_torque"] * ratio]
    # no ctrlrange: continuous 360°+ steering, joint is unlimited
    # Command delay, native: the actuator keeps its own ctrl history and acts
    # on the value from `delay` seconds ago (zero-order, interp 0). nsample
    # must cover the delay in physics steps.
    delay = float(p["actuators"].get("steer_command_delay_s", 0.0))
    if delay > 0.0:
        act.delay = delay
        act.nsample = int(np.ceil(delay / p["sim"]["timestep"])) + 1
        act.interp = 0

    for stype, name in (
        (mujoco.mjtSensor.mjSENS_GYRO, "ahrs_gyro"),
        (mujoco.mjtSensor.mjSENS_ACCELEROMETER, "ahrs_accel"),
        (mujoco.mjtSensor.mjSENS_FRAMEQUAT, "ahrs_quat"),
    ):
        s = spec.add_sensor(name=name)
        s.type = stype
        s.objtype = mujoco.mjtObj.mjOBJ_SITE
        s.objname = "ahrs_site"
    for stype, suffix in (
        (mujoco.mjtSensor.mjSENS_JOINTPOS, "pos"),
        (mujoco.mjtSensor.mjSENS_JOINTVEL, "vel"),
    ):
        s = spec.add_sensor(name=f"steer_{suffix}")
        s.type = stype
        s.objtype = mujoco.mjtObj.mjOBJ_JOINT
        s.objname = "steer_joint"
    s = spec.add_sensor(name="headset_force")
    s.type = mujoco.mjtSensor.mjSENS_FORCE
    s.objtype = mujoco.mjtObj.mjOBJ_SITE
    s.objname = "headset_site"

    if hockey:
        # True: the ball move's sticks and ball; "ball": the ball alone.
        _add_hockey(spec, chassis, p, sticks=hockey != "ball")
    # The linkage is an ALTERNATIVE to the geared pair, not an addition: it
    # brings its own wings, so building both would put four wings on the bike
    # and double-count the mass.
    #
    # Its roof must be re-derived FIRST, because `_add_righting` builds the
    # roof geom from `p` and whatever is in `p` at that moment is what gets
    # built. Deriving it afterwards silently did nothing -- the model kept the
    # geared roof and kept losing the same fall.
    lk_cfg = None
    if linkage:
        # `linkage_cfg` lets a caller build a DIFFERENT four-bar without
        # touching the module default, so an exploratory geometry never
        # becomes the one the rest of the repo silently builds.
        lk_cfg = yaml.safe_load(Path(linkage_cfg or LINKAGE_CFG).read_text())
        p = {**p, "righting": {**p["righting"],
                               "roof": {**p["righting"]["roof"],
                                        **derive_linkage_roof(p, lk_cfg)}}}
    # `wings` implies the righting shell, and swaps the single arm for the wing
    # pair — the bumper rails are shared, the two mechanisms never coexist.
    if righting or wings or linkage or swing or swing_linkage:
        # The module keeps the roof and has no bumpers (user, 2026-10-09).
        _add_righting(spec, chassis, p,
                      arm=not (wings or linkage or swing or swing_linkage),
                      bumper=module is None, rollcage=rollcage)
    if wings:
        _add_wings(spec, chassis, p)
    if linkage:
        _add_wing_linkage(spec, chassis, p, lk_cfg)
    # Last, so the flywheel's actuator lands after every existing one and no
    # saved policy's action indices shift under it.
    if flywheel:
        if flywheel_cfg is None:
            raise ValueError("flywheel=True needs flywheel_cfg (a one-off study's "
                             "config; config/archive/flywheel.yaml is the one there is)")
        _add_flywheel(spec, chassis, p, yaml.safe_load(Path(flywheel_cfg).read_text()))
    # The co-rotating pair is an ALTERNATIVE to `wings`/`linkage`, never an
    # addition -- building both would put four wings on the bike and
    # double-count the mass, the same trap the linkage note above describes.
    # The co-rotating FOUR-BAR. Alternative to every other mechanism here, for
    # the same reason they are alternatives to each other: two of them would put
    # four wings on the bike and double-count the mass.
    if swing_linkage:
        if wings or linkage or swing:
            raise ValueError("swing_linkage is an ALTERNATIVE to "
                             "wings/linkage/swing -- pick one mechanism")
        _add_swing_linkage(
            spec, chassis, p,
            module["linkage"] if module is not None else yaml.safe_load(
                Path(swing_linkage_cfg or SWING_LINKAGE_CFG).read_text()),
            tip_mass=swing_tip_mass, module=module, rigid=righting_rigid)
        # The chainstays: drawn always, a contact only where the module
        # moves (a rigid module never reaches the floor; drive training).
        if "chainstay_contact" in p["bike"]:
            _add_chainstays(spec, chassis, p["bike"]["chainstay_contact"],
                            p["omni_wheel"]["hub"]["body_width"], p["sim"],
                            contact=not righting_rigid)
        # The hub frame's rims: the same rule.
        if "frame_contact" in p["omni_wheel"]["hub"]:
            _add_hub_frame_contact(spec, p["omni_wheel"]["hub"]["frame_contact"],
                                   p["sim"], contact=not righting_rigid)
    elif swing_tip_mass:
        raise ValueError("swing_tip_mass is a swing_linkage option")
    elif righting_rigid:
        raise ValueError("righting_rigid welds the four-bar righting module, "
                         "and this build has none")
    if swing:
        if wings or linkage:
            raise ValueError("swing wings are an ALTERNATIVE to wings/linkage, "
                             "not an addition -- pick one mechanism")
        _add_swing_wings(spec, chassis, p,
                         yaml.safe_load(Path(swing_cfg or SWING_CFG).read_text()))
    # LAST, after every mechanism: the opt-in detailed drivetrain appends its
    # two torque actuators, and nothing may land after them or a saved
    # policy's action indices would shift. A no-op without the overlay.
    drivetrain_model.edit_spec(spec, p)
    # The floor rig goes after even that: its joints, actuators and sensors
    # all land at the END, so the bike's own indices never move.
    if rig is not None:
        from . import floor_rig
        floor_rig.add_chain(spec, p, rig)

    return spec


def tune_lighting(model: mujoco.MjModel) -> None:
    """Viewing-only lighting tweaks, shared by the recorder and the viewer.

    Not part of `build_spec` because these live on `model.vis`, which is render
    state rather than model structure — but they must be applied identically in
    both places or a teleop session and its recording look like different
    simulators.

    Weighted toward AMBIENT: the headlight is a point light AT THE CAMERA, so a
    plan view lights the floor directly beneath brightest and smears out the
    floor checker in the middle of frame. Ambient is uniform and has no such
    hotspot. Measured on a top view, blown floor pixels 3.0% -> 0.2% moving
    from 0.28/0.22 to these values, and a tracked 3/4 view gets slightly
    BRIGHTER (mean 132.7 -> 138.3) rather than darker. Some diffuse is kept:
    at 0.06 the bike loses its shading and reads as a flat decal.
    """
    model.vis.headlight.ambient[:] = 0.36
    model.vis.headlight.diffuse[:] = 0.10
    model.vis.headlight.specular[:] = 0.0

    # SHADOW COVERAGE. For a directional light the shadow map is a square of
    # half-size `shadowclip * stat.extent` centred on the model origin -- at
    # the stock shadowclip of 1.0 and this model's extent of 2.4 m that is a
    # +-2.4 m box, and the bike simply stops casting a shadow once it drives
    # out of it. Measured shadow strength at the default: 0.74 at x=0, 0.05 at
    # x=-4, 0.01 at x=-12, i.e. gone.
    #
    # Size it from the FLOOR instead, so it always covers wherever the bike can
    # actually be, and raise the shadow texture to pay for the bigger area --
    # spreading the same texels over a wider square is what makes a large
    # shadowclip look washed out. At clip 6 / size 8192 the strength is
    # 0.70/0.69/0.68/0.54 across x = 0..-12, against 0.74 for the stock setup
    # at the origin only.
    #
    # Unless the sun TRACKS the bike (`_add_sun`, every full build since
    # 2026-10-10): then the map moves with it and only has to cover the bike's
    # surroundings, SHADOW_HALF_M, which keeps it sharp however big the drawn
    # floor is (teleop draws 30 m).
    tracks = any(model.light_mode[i] != mujoco.mjtCamLight.mjCAMLIGHT_FIXED
                 for i in range(model.nlight) if model.light(i).name == "sun")
    half = (SHADOW_HALF_M if tracks
            else float(model.geom_size[model.geom("floor").id][0]) or 3.0)
    model.vis.map.shadowclip = max(1.0, half / max(model.stat.extent, 1e-6))
    model.vis.quality.shadowsize = max(int(model.vis.quality.shadowsize), 8192)


# What the "bare" look keeps drawn: the floors; the wheels -- the front tyre
# and its spoke cover, the rollers' drawn quarters (their collision meshes are
# already alpha 0), the rear hub and its roller lugs; the rollcage's rings;
# the swing wings; and --hockey's ball. (The chainstays' drawn stubs are
# hidden here for now, user 2026-11-04; --look full shows them.)
# Every other bike geom is a mass shape or a drawing and is hidden.
_BARE_KEEP = re.compile(r"^(floor.*|(front|rear)_tire(_q\d+)?|roller_\d+_\w_q\d+|"
                        r"hub_drawn|hub_(lug|boss)_\d+|rollcage_(rear|front)|"
                        r"swing_wing_(left|right)(_toe)?|ball)$")


def show_colliders(model: mujoco.MjModel) -> list[str]:
    """Draw exactly what can touch the floor: every bike geom that collides
    (contype or conaffinity set), opaque, in group 0, and hide the rest.

    Viewing only, like `strip_visuals`: rgba and group on the compiled model,
    which no physics reads (collision is contype/conaffinity) and no digest
    hashes. The collision-only shapes -- the chainstays, the hub rims, the
    rollcage rings' hulls -- are drawn with alpha 0 in group 3 otherwise, so
    `--look full` cannot show them. Colours: the righting parts (wings,
    rings, chainstays, rims) orange, everything else grey. Returns the names
    drawn."""
    drawn = []
    righting = re.compile(r"^(swing_wing|rollcage|chainstay_contact|hub_frame_contact)")
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == 0:
            continue
        name = model.geom(g).name
        if model.geom_contype[g] or model.geom_conaffinity[g]:
            model.geom_rgba[g] = ([0.95, 0.55, 0.1, 0.85] if righting.match(name)
                                  else [0.55, 0.55, 0.6, 0.85])
            model.geom_group[g] = 0
            drawn.append(name)
        else:
            model.geom_rgba[g][3] = 0.0
    for i in range(model.nsite):
        model.site_rgba[i][3] = 0.0
    return drawn


def strip_visuals(model: mujoco.MjModel) -> list[str]:
    """Hide every bike geom but the ground-contact surfaces (`_BARE_KEEP`).

    Viewing only, like `tune_lighting`: it zeroes `geom_rgba` alpha on the
    compiled model, which no physics reads and no digest hashes, so the bike
    drives exactly as it does fully drawn. The floors keep their own alpha
    (`activate_floor` owns it). Sites go too: the AHRS and linkage-pin
    markers draw as grey dots. Returns the names hidden."""
    hidden = []
    for g in range(model.ngeom):
        name = model.geom(g).name
        if model.geom_bodyid[g] == 0 or _BARE_KEEP.match(name):
            continue
        if model.geom_rgba[g][3] > 0.0:
            model.geom_rgba[g][3] = 0.0
            hidden.append(name)
    for i in range(model.nsite):
        if model.site_rgba[i][3] > 0.0:
            model.site_rgba[i][3] = 0.0
            hidden.append(model.site(i).name)
    return hidden


def reset_actuator_state(model: mujoco.MjModel, data: mujoco.MjData,
                         act=None) -> None:
    """Restore actuator activations alongside a hand-rolled qpos/qvel reset.

    At `actuators.drive_ki` > 0 the drive actuators carry an integrator, so
    `model.na` is 2 rather than 0 and `data.act` is as much of the state as
    `qvel` is. Every reset in this repo writes qpos/qvel by hand instead of
    calling `mj_resetData`, so without this call the integrator LEAKS across
    episode and rollout boundaries: each episode inherits whatever the previous
    one wound up to, as an unbounded hidden input nothing accounts for.

    Measured cost of the leak (drive_kv 0.016016, drive_ki 0.6): the LQR gain
    schedule's worst fit R^2 falls 0.9727 -> 0.7543. Restoring `act` recovers
    0.9412 of that. The rest is the genuine hidden-state problem described in
    docs/plans/aow-contact-approximations.md section 6b, which this does not
    fix and cannot.

    `act` is the activation to restore; None means zero, which is the right
    equilibrium for any reset that starts the input shafts at rest. Callers
    that reset to a ROLLING equilibrium must pass that equilibrium's own `act`
    -- the standing integral there is what holds the speed against droop.

    A no-op at ki = 0, where na = 0 and the drives are memoryless.

    ALSO THE COMMAND DELAY LINE AND THE SOLVER WARM START (2026-10-14), the
    other two things `mj_resetData` clears and a hand-rolled reset did not.
    The steer's native delay (`steer_command_delay_s`, 4 ms = 10 samples)
    kept the previous episode's last TARGETS, so each episode's first 4 ms
    drove the steer toward where the last one ended: up to 1.7 deg of steer
    and 0.7 deg of roll in the first 0.1 s (a stale target >= ~30 deg),
    against the eval's 0.5 deg start. A reused env was therefore not
    repeatable -- the same seeded episode differed by up to 0.68 m of qpos
    over 2 s depending on the episode before it. The line is rebuilt as a
    fresh MjData lays it out (zero targets, timestamps ending now); with the
    warm start zeroed too, a reused env reproduces a fresh one EXACTLY
    (measured, tests/test_reset_repeatable.py). The warm start alone was
    ~1e-7 m: solver-tolerance noise, cleared because exact beats close.
    """
    for i in np.flatnonzero(model.actuator_history[:, 0]):
        n = int(model.actuator_history[i, 0])
        mujoco.mj_initCtrlHistory(
            model, data, int(i),
            data.time + model.opt.timestep * np.arange(-n, 0.0), np.zeros(n))
    data.qacc_warmstart[:] = 0.0
    if not model.na:
        return
    data.act[:] = 0.0 if act is None else act


# Each compiled model's build arguments (everything but params), so a caller
# holding only a model can build the same bike on other params -- the LQR
# designs on the IDEAL-drive twin of whatever model it is handed
# (control/linearize.design_plant). Weak keys: no model outlives its users.
_BUILD_ARGS: "weakref.WeakKeyDictionary" = weakref.WeakKeyDictionary()


def build_args(model: mujoco.MjModel) -> dict:
    """The keyword arguments `model` was built with (not params). KeyError
    for a model build_model did not make."""
    try:
        return dict(_BUILD_ARGS[model])
    except KeyError:
        raise KeyError("this model was not made by build_model, so its build "
                       "arguments are unknown") from None


def steer_servo_name(p: dict) -> str:
    """The steer's servo block: `bike.steering.servo`, a variant's choice
    (the no-diff bike's XL330), else the built bike's XC330-T181."""
    return str(p["bike"]["steering"].get("servo", "xc330_t181"))


def build_model(
    params: dict | None = None, variant: str = "full", training_wheels: bool = False,
    hockey: bool = False, payload: bool = True, righting: bool = False,
    wings: bool = False, linkage: bool = False,
    linkage_cfg: str | Path | None = None,
    flywheel: bool = False, flywheel_cfg: str | Path | None = None,
    swing: bool = False, swing_cfg: str | Path | None = None,
    swing_linkage: bool | None = None, swing_linkage_cfg: str | Path | None = None,
    rig: dict | None = None, swing_tip_mass: float = 0.0,
    righting_rigid: bool = False,
) -> mujoco.MjModel:
    model = build_spec(params, variant, training_wheels, hockey, payload,
                      righting, wings, linkage, linkage_cfg,
                      flywheel, flywheel_cfg, swing, swing_cfg,
                      swing_linkage, swing_linkage_cfg, rig,
                      swing_tip_mass, righting_rigid).compile()
    _BUILD_ARGS[model] = dict(
        variant=variant, training_wheels=training_wheels, hockey=hockey,
        payload=payload, righting=righting, wings=wings, linkage=linkage,
        linkage_cfg=linkage_cfg, flywheel=flywheel, flywheel_cfg=flywheel_cfg,
        swing=swing, swing_cfg=swing_cfg, swing_linkage=swing_linkage,
        swing_linkage_cfg=swing_linkage_cfg, rig=rig,
        swing_tip_mass=swing_tip_mass, righting_rigid=righting_rigid)
    # Exactly one floor is solid and visible to start with. They are all
    # COMPILED collidable (see the note at the floor block: compiling one
    # inert prunes it permanently), so this is the reversible switch-off
    # and `run_drive.activate_floor` can pick a different one at any time.
    _floor_ids = [g for g in range(model.ngeom)
                  if model.geom(g).name.startswith('floor_tilt')]
    for g in _floor_ids:
        model.geom_contype[g] = 0
        model.geom_conaffinity[g] = 0
        model.geom_rgba[g][3] = 0.0
    return model


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--variant", choices=["full", "testbed"], default="full")
    ap.add_argument("--params", default=None, help="path to bike_params.yaml")
    ap.add_argument("--training-wheels", action="store_true")
    ap.add_argument("--hockey", action="store_true",
                    help="add the ball-shot stick panels + road-hockey ball")
    ap.add_argument("--no-payload", action="store_true",
                    help="omit the untethered running gear (battery + electronics)")
    ap.add_argument("--righting", action="store_true",
                    help="collidable chassis shell + the self-righting bumpers/arm")
    ap.add_argument("--wings", action="store_true",
                    help="the mirrored wing pair instead of the single righting "
                         "arm (implies --righting)")
    ap.add_argument("-o", "--output", default=None, help="write MJCF XML here")
    args = ap.parse_args()
    spec = build_spec(load_params(args.params), args.variant, args.training_wheels,
                      args.hockey, not args.no_payload, args.righting, args.wings)
    spec.compile()  # validate
    xml = spec.to_xml()
    if args.output:
        Path(args.output).write_text(xml)
        print(f"wrote {args.output}")
    else:
        print(xml)


if __name__ == "__main__":
    main()
