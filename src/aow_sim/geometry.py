"""Procedural mesh generation for contact geometry.

All meshes are vertex clouds; MuJoCo computes the convex hull, which is exact
for these shapes (truncated cone, crowned disc) up to tessellation.
"""

from __future__ import annotations

import numpy as np


def truncated_cone_vertices(
    big_radius: float, small_radius: float, length: float, segments: int = 32
) -> np.ndarray:
    """Truncated cone along local +Z, centered at its midpoint.

    Big end at z = -length/2, small end at z = +length/2. Returns (N, 3) vertices.
    """
    if not (big_radius >= small_radius > 0 and length > 0):
        raise ValueError("expected big_radius >= small_radius > 0 and length > 0")
    theta = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    ring = np.stack([np.cos(theta), np.sin(theta)], axis=1)
    big = np.column_stack([big_radius * ring, np.full(segments, -length / 2)])
    small = np.column_stack([small_radius * ring, np.full(segments, length / 2)])
    caps = np.array([[0.0, 0.0, -length / 2], [0.0, 0.0, length / 2]])
    return np.vstack([big, small, caps])


def crowned_wheel_vertices(
    radius: float,
    width: float,
    crown_radius: float,
    segments: int = 32,
    profile_points: int = 9,
    shoulder_radius: float | None = None,
    tread_points: int = 33,
) -> np.ndarray:
    """Solid of revolution about local Z: a disc with a circular-arc crowned rim.

    Cross-section radius at axial offset z: r(z) = radius - crown_radius
    + sqrt(crown_radius^2 - z^2). Requires width/2 <= crown_radius. The convex
    hull closes the flat sides via the two axis points. Returns (N, 3) vertices.

    With `shoulder_radius`, a COMPOUND profile: the tread is an arc of
    `crown_radius` through `radius` at z = 0, and either side of it a
    `shoulder_radius` arc, tangent to it, that comes round to vertical at
    z = +-width/2. `crown_radius` may be inf: a flat tread of width
    width - 2 x shoulder_radius. Requires shoulder_radius <= width/2 <
    crown_radius. Both arcs are sampled by ANGLE -- equal steps in z bunch
    vertices where the arc is flat and leave the steep end one facet -- and
    the tread with `tread_points`, because its facets ARE the contact: on a
    shallow crown a coarse polygon is a row of little flats, and the contact
    point jumps from one to the next.
    """
    half = width / 2
    if shoulder_radius is None:
        if half > crown_radius:
            raise ValueError("width/2 must be <= crown_radius for a circular-arc crown")
        z = np.linspace(-half, half, profile_points)
        r = radius - crown_radius + np.sqrt(crown_radius**2 - z**2)
    else:
        rs, rc = shoulder_radius, crown_radius
        if not 0 < rs <= half < rc:
            raise ValueError("need 0 < shoulder_radius <= width/2 < crown_radius")
        if np.isinf(rc):
            alpha = 0.0
            tz = np.linspace(-(half - rs), half - rs, tread_points)
            tr = np.full(tread_points, radius)
            zc, rc0 = half - rs, radius - rs        # shoulder centre
        else:
            # Shoulder centre sits on the crown's radius at alpha, Rc - Rs
            # from the crown centre; vertical at the sidewall puts it at
            # z = width/2 - Rs.
            alpha = np.arcsin((half - rs) / (rc - rs))
            a = np.linspace(-alpha, alpha, tread_points)
            tz, tr = rc * np.sin(a), radius - rc + rc * np.cos(a)
            zc = (rc - rs) * np.sin(alpha)
            rc0 = radius - rc + (rc - rs) * np.cos(alpha)
        a = np.linspace(alpha, np.pi / 2, profile_points)[1:]
        sz, sr = zc + rs * np.sin(a), rc0 + rs * np.cos(a)
        z = np.concatenate([-sz[::-1], tz, sz])
        r = np.concatenate([sr[::-1], tr, sr])
    theta = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    rings = [
        np.column_stack([ri * np.cos(theta), ri * np.sin(theta), np.full(segments, zi)])
        for zi, ri in zip(z, r)
    ]
    caps = np.array([[0.0, 0.0, -half], [0.0, 0.0, half]])
    return np.vstack(rings + [caps])


def curvature_profile(
    radius: float, knots, step_deg: float = 1.0
) -> tuple[np.ndarray, np.ndarray]:
    """A tyre's cross-section from its RADIUS OF CURVATURE AS A FUNCTION OF
    CAMBER: the most direct handle on how it rolls, because on a level floor
    the contact sits where the surface's tilt equals the camber, and a
    degree more camber moves it rho(camber) x 1 deg (in radians) across the
    tyre. A 80 mm crown moves it 1.4 mm per degree, a 7 mm shoulder 0.12.

    `knots`: [[camber deg, rho m], ...], camber rising from 0 (the crown) to
    at most 90 (the sidewall, vertical); rho is linear between knots and held
    past the last. Two knots at one camber make a step (the old crown +
    shoulder splice is [[0, Rc], [a, Rc], [a, Rs], [90, Rs]] with
    a = asin((w/2 - Rs) / (Rc - Rs))); without steps the curvature is
    continuous. rho = inf is not allowed (a flat is a large rho).

    The surface at tilt g, integrated from the crown:
        z(g) = int_0^g rho cos,   r(g) = radius - int_0^g rho sin
    so the WIDTH IS DERIVED (2 z(90 deg)), not given. Sampled every
    `step_deg` of tilt, mirrored about the mid-plane: (z, r) from -w/2 to
    +w/2, each point a contact for one camber."""
    k = np.asarray(knots, dtype=float)
    if k.ndim != 2 or k.shape[1] != 2 or len(k) < 1:
        raise ValueError("knots: [[camber deg, rho m], ...]")
    if k[0, 0] != 0 or np.any(np.diff(k[:, 0]) < 0) or k[-1, 0] > 90:
        raise ValueError("knots: camber from 0, non-decreasing, at most 90 deg")
    if np.any(~np.isfinite(k[:, 1])) or np.any(k[:, 1] <= 0):
        raise ValueError("knots: rho finite and > 0")
    # fine grid that lands on every knot, so a step stays a step
    g = np.unique(np.concatenate([np.arange(0.0, 90.0, step_deg), [90.0], k[:, 0]]))
    # per sub-interval, rho at its midpoint: a step knot (same camber twice)
    # switches rho exactly there
    mid = 0.5 * (g[1:] + g[:-1])
    rho = np.interp(mid, k[:, 0], k[:, 1], right=k[-1, 1])
    a, b = np.deg2rad(g[:-1]), np.deg2rad(g[1:])
    dz = rho * (np.sin(b) - np.sin(a))          # exact for constant rho
    dr = rho * (np.cos(a) - np.cos(b))
    z = np.concatenate([[0.0], np.cumsum(dz)])
    r = radius - np.concatenate([[0.0], np.cumsum(dr)])
    if r[-1] <= 0:
        raise ValueError("profile curls past the axle: rho too large for the radius")
    return np.concatenate([-z[:0:-1], z]), np.concatenate([r[:0:-1], r])


def revolved_vertices(z: np.ndarray, r: np.ndarray, segments: int = 32) -> np.ndarray:
    """A solid of revolution about local Z from its cross-section (z, r):
    one ring of `segments` per profile point, plus the two axis points that
    close the flat sidewalls in the hull. (N, 3) vertices."""
    theta = np.linspace(0, 2 * np.pi, segments, endpoint=False)
    rings = [np.column_stack([ri * np.cos(theta), ri * np.sin(theta), np.full(segments, zi)])
             for zi, ri in zip(z, r)]
    half = float(np.max(np.abs(z)))
    return np.vstack(rings + [np.array([[0.0, 0.0, -half], [0.0, 0.0, half]])])


def tyre_vertices(t: dict, segments: int) -> tuple[np.ndarray, float, float]:
    """A tyre block (`bike.front_wheel`, `bike.rear_tire`) as (vertices,
    width, sidewall radius): from its `profile` knots when it has them
    (`curvature_profile`; `width`, `crown_radius` and `shoulder_radius` are
    then unused), else the crown + shoulder of `crowned_wheel_vertices`."""
    if t.get("profile") is not None:
        z, r = curvature_profile(t["radius"], t["profile"])
        return revolved_vertices(z, r, segments), 2 * float(z.max()), float(r[-1])
    v = crowned_wheel_vertices(t["radius"], t["width"], t["crown_radius"], segments,
                               shoulder_radius=t.get("shoulder_radius"))
    return v, t["width"], t["radius"] - (t.get("shoulder_radius") or 0.0)


def roller_radius_at(s: np.ndarray, roller: dict) -> np.ndarray:
    """Roller surface radius at axial offset |s| from the axle midpoint.

    The two cones span |s| in [pair_gap/2, pair_gap/2 + length]; radius tapers
    linearly from big to small (big_end_inward=True) or the reverse. NaN outside.
    """
    s = np.abs(np.asarray(s, dtype=float))
    s0 = roller["pair_gap"] / 2
    s1 = s0 + roller["length"]
    frac = (s - s0) / roller["length"]
    r_in, r_out = roller["big_diameter"] / 2, roller["small_diameter"] / 2
    if not roller.get("big_end_inward", True):
        r_in, r_out = r_out, r_in
    r = r_in + (r_out - r_in) * frac
    return np.where((s >= s0) & (s <= s1), r, np.nan)


def envelope_radius(s: np.ndarray, axle_mount_radius: float, roller: dict) -> np.ndarray:
    """Approximate wheel-envelope radius at roller axial offset s.

    Distance from the wheel axis to the roller surface point radially outward at
    station s: sqrt(mount_radius^2 + s^2) + roller_radius(s). Slight overestimate
    (ignores the tilt of the radial direction relative to the cone cross-section);
    good enough to validate measured cone dimensions against the measured
    envelope, not a contact computation.
    """
    s = np.asarray(s, dtype=float)
    return np.sqrt(axle_mount_radius**2 + s**2) + roller_radius_at(s, roller)


def envelope_deviation(outer_radius: float, axle_mount_radius: float, roller: dict) -> float:
    """Max |envelope - outer_radius| over the roller span (meters)."""
    s0 = roller["pair_gap"] / 2
    s1 = s0 + roller["length"]
    s = np.linspace(s0, s1, 50)
    env = envelope_radius(s, axle_mount_radius, roller)
    return float(np.max(np.abs(env - outer_radius)))
