"""The plant for the design studies: a bike, a speed, and as little controller
as the question needs (docs/plans/no-diff-bike.md, "The point: the sim
designs the bike").

Shared by `passive.py` (level 0) and `pid_band.py` (level 1). Nothing here
trains, reads a policy, or writes to the repo.

A BIKE is a params file plus in-memory overrides (`LEVERS`), written as
`path[:key=value,...]`, e.g.

    config/variants/no_diff.yaml
    config/variants/no_diff.yaml:wheelbase=0.24,rake=25,rear_r=40

SIGNS. Roll > 0 is a lean to the RIGHT (about +x, forward); steer > 0 turns
the front wheel LEFT (about the head axis, up). So steering INTO a lean is
steer x roll < 0, and every "into the lean" number below is reported with
that sign folded in: positive means into the lean.

THE BIKE IS NOT CENTRED. The built bike's CoM sits 0.5 mm left of the wheel
plane and the no-diff variant's 1.0 mm (the servo layout), so a release with
no kick still falls left within a second. That is why level 0 reports the
lean's GROWTH RATE, fitted on the fall, rather than a fall time, which would
mostly measure the offset.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from aow_sim.build_model import build_model, load_params
from aow_sim.control.linearize import _both_wheels_down

REPO = Path(__file__).resolve().parents[2]

# The levers stage C sweeps, as `key=value` after the path. Units as written
# here; everything is in memory, the params file is never touched.
LEVERS = {
    "wheelbase": "m, bike.wheelbase (chassis CoM held, as run_drive --wheelbase)",
    "com_x": "mm, the whole bike's CoM moved forward (+) or back, in the MODEL only: the chassis "
             "body's centre of mass shifts by com_x x (total mass / chassis mass); masses and "
             "the chassis's inertia about its own CoM unchanged. Separates the CoM from the "
             "wheelbase, which moves only the front end",
    "rake": "deg, bike.rake_deg (trail = r_front x tan(rake), fork offset 0)",
    "front_r": "mm, bike.front_wheel.radius",
    "front_w": "mm, bike.front_wheel.width",
    "front_crown": "mm, bike.front_wheel.crown_radius (inf = flat)",
    "front_shoulder": "mm, bike.front_wheel.shoulder_radius (0 = none: the crown's arc runs to the sidewall)",
    "front_profile": "camber@rho knots, deg@mm, '/'-separated, e.g. 0@80/4@80/4@7: "
                     "bike.front_wheel.profile (geometry.curvature_profile; the width is derived). "
                     "One camber may be ?, solved so the tyre keeps its `width` (front_w, if given "
                     "first): 0@80/?@7 tapers 80 -> 7 mm over whatever camber makes 24 mm",
    "rear_profile": "as front_profile, for bike.rear_tire.profile",
    "rear_r": "mm, bike.rear_tire.radius (and omni_wheel.outer_radius, which the drive reads)",
    "rear_w": "mm, bike.rear_tire.width",
    "rear_crown": "mm, bike.rear_tire.crown_radius (inf = flat)",
    "ballast_g": "g, righting.module.ballast.mass (0 = none, the reference)",
    "ballast_up": "mm, the ballast above the wing rod (its `at`[1]; the rod is ~41 mm up)",
    "ballast_fore": "mm, the ballast ahead of the rod station (its `at`[2]; the rod is 120.5 mm ahead of the rear axle)",
}


def _apply(params: dict, k: str, v: float) -> dict:
    b = dict(params["bike"])
    if k == "wheelbase":
        b["wheelbase"] = v
    elif k == "rake":
        b["rake_deg"] = v
    elif k in ("front_profile", "rear_profile"):
        part = "front_wheel" if k.startswith("front") else "rear_tire"
        b[part] = {**b[part], "profile": solve_profile(b[part], v)}
    elif k == "front_shoulder":
        b["front_wheel"] = {**b["front_wheel"], "shoulder_radius": v / 1000.0 if v else None}
    elif k in ("front_r", "front_w", "front_crown", "rear_r", "rear_w", "rear_crown"):
        part = "front_wheel" if k.startswith("front") else "rear_tire"
        field = {"r": "radius", "w": "width", "crown": "crown_radius"}[k.split("_", 1)[1]]
        b[part] = {**b[part], field: v / 1000.0}
        if k == "rear_r":
            params = {**params, "omni_wheel": {**params["omni_wheel"], "outer_radius": v / 1000.0}}
    else:
        r = params["righting"]
        mod = dict(r["module"])
        bl = dict(mod["ballast"])
        if k == "ballast_g":
            bl["mass"] = v / 1000.0
        else:
            at = list(bl["at"])
            at[1 if k == "ballast_up" else 2] = v
            bl["at"] = at
        mod["ballast"] = bl
        params = {**params, "righting": {**r, "module": mod}}
    return {**params, "bike": b}


@dataclass
class Bike:
    label: str
    params: dict
    com_x: float = 0.0      # m, `com_x` (applied to the built model, not the params)

    @property
    def trail_mm(self) -> float:
        b = self.params["bike"]
        return 1000 * b["front_wheel"]["radius"] * np.tan(np.deg2rad(b["rake_deg"]))

    def model(self, free_steer: bool = False, limp_drive: bool = False) -> mujoco.MjModel:
        """A fresh model. `free_steer`: the steer servo torque-off, i.e. its
        position loop zeroed AND the joint's damping (the powered servo's
        back-EMF droop, `actuators.steer_clip`) removed, leaving the
        gearbox's friction. Torque off and no command are the same thing on
        the servo (user, 12-10), so nothing drags beyond that friction.
        `limp_drive`: the drives' position loops zeroed, their joint
        friction kept."""
        m = build_model(self.params)
        if self.com_x:
            c = m.body("chassis").id
            m.body_ipos[c, 0] += self.com_x * m.body_subtreemass[0] / m.body_mass[c]
        if free_steer:
            m.dof_damping[m.joint("steer_joint").dofadr[0]] = 0.0
        names = (["steer"] if free_steer else []) + (
            ["drive_a", "drive_b"] if limp_drive else [])
        for n in names:
            a = m.actuator(n).id
            m.actuator_gainprm[a, 0] = 0.0
            m.actuator_biasprm[a, :3] = 0.0
        return m


def parse_profile(text: str) -> list:
    """`0@80/4@80/4@7` -> [[0, 0.080], [4, 0.080], [4, 0.007]]: camber deg @
    radius of curvature mm, the knots of `geometry.curvature_profile`. A
    camber of `?` comes back None, for `solve_profile`."""
    out = []
    for kn in text.split("/"):
        g, _, rho = kn.partition("@")
        out.append([None if g.strip() == "?" else float(g), float(rho) / 1000.0])
    return out


def solve_profile(tyre: dict, knots: list) -> list:
    """Fill the one `?` camber so the profile's derived width is the tyre's
    `width` (bisection between its neighbours' cambers). Knots without a `?`
    pass through."""
    from aow_sim.geometry import curvature_profile
    free = [i for i, (g, _) in enumerate(knots) if g is None]
    if not free:
        return knots
    if len(free) > 1:
        raise SystemExit("profile: at most one ? camber")
    i = free[0]
    lo = knots[i - 1][0] if i > 0 else 0.0
    hi = knots[i + 1][0] if i + 1 < len(knots) else 90.0

    def width(g):
        k = [list(x) for x in knots]
        k[i][0] = g
        try:
            z, _ = curvature_profile(tyre["radius"], k)
        except ValueError:          # curls past the axle: wider than any tyre
            return np.inf
        return 2 * z.max()

    target = tyre["width"]
    a, b = width(lo), width(hi)
    if not min(a, b) <= target <= max(a, b):
        raise SystemExit(f"profile: no camber for ? in [{lo:g}, {hi:g}] deg gives "
                         f"{1e3 * target:.1f} mm (from {1e3 * a:.1f} to {1e3 * b:.1f})")
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if (width(mid) - target) * (a - target) > 0:
            lo, a = mid, width(mid)
        else:
            hi = mid
    out = [list(x) for x in knots]
    out[i][0] = round(0.5 * (lo + hi), 4)
    return out


def load_bike(spec: str) -> Bike:
    """`path[:key=value,...]` -> Bike, path relative to the repo, keys from
    LEVERS."""
    path, _, over = spec.partition(":")
    params = load_params(REPO / path)
    com_x = 0.0
    for item in filter(None, over.split(",")):
        k, _, v = item.partition("=")
        if k not in LEVERS:
            raise SystemExit(f"{spec}: unknown override {k!r} "
                             f"(have {', '.join(LEVERS)})")
        if k == "com_x":
            com_x = float(v) / 1000.0
            continue
        params = _apply(params, k, parse_profile(v) if k.endswith("_profile") else float(v))
    label = Path(path).stem + (f" ({over})" if over else "")
    return Bike(label, params, com_x)


def rolling(bike: Bike, model: mujoco.MjModel, v: float,
            duration: float = 0.5) -> mujoco.MjData:
    """Upright, straight, rolling at v (+x) with both wheels down; the drives'
    ctrl holds the hub rate. Like `linearize.settle_rolling`, but only ROLL
    and YAW are held while it settles: pitch, height and speed are free, so a
    bike with unequal wheels sits at its own pitch (settle_rolling forces the
    chassis level, and then one wheel hangs in the air)."""
    m = model
    r_rear = bike.params["omni_wheel"]["outer_radius"]
    r_front = bike.params["bike"]["front_wheel"]["radius"]
    hub = v / r_rear
    d = mujoco.MjData(m)
    for n in ("drive_a", "drive_b"):
        d.ctrl[m.actuator(n).id] = hub
    d.qvel[0] = v
    for j, rate in (("hub_spin", hub), ("input_a_spin", hub),
                    ("input_b_spin", hub), ("front_spin", v / r_front)):
        d.qvel[m.joint(j).dofadr[0]] = rate

    def hold():
        w, x, y, z = d.qpos[3:7]
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        d.qpos[3:7] = (np.cos(pitch / 2), 0.0, np.sin(pitch / 2), 0.0)
        d.qpos[1] = 0.0
        d.qvel[1] = 0.0
        d.qvel[3] = 0.0
        d.qvel[5] = 0.0

    for _ in range(int(round(duration / m.opt.timestep))):
        mujoco.mj_step(m, d)
        hold()
    for _ in range(int(round(0.05 / m.opt.timestep))):
        mujoco.mj_forward(m, d)
        if _both_wheels_down(m, d):
            # A consistent snapshot, as settle_rolling's: only the rolling
            # DOFs move, at exactly v (the drive's droop otherwise leaves it
            # a few % slow, and differently per wheel size).
            pitch = 2 * np.arctan2(d.qpos[5], d.qpos[3])
            d.qvel[:] = 0.0
            d.qvel[0] = v * np.cos(pitch)
            d.qvel[2] = -v * np.sin(pitch)
            for j, rate in (("hub_spin", hub), ("input_a_spin", hub),
                            ("input_b_spin", hub), ("front_spin", v / r_front)):
                d.qvel[m.joint(j).dofadr[0]] = rate
            mujoco.mj_forward(m, d)
            return d
        mujoco.mj_step(m, d)
        hold()
    raise RuntimeError(f"rolling(v={v:+.2f}): no step in 50 ms had both wheels down")


def floor_touchers(model, data) -> list[str]:
    """Names of the bike's geoms touching the floor (world body)."""
    out = set()
    for i in range(data.ncon):
        c = data.contact[i]
        for g, o in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if model.geom_bodyid[o] == 0 and model.geom_bodyid[g] != 0:
                out.add(model.geom(g).name or model.body(model.geom_bodyid[g]).name)
    return sorted(out)


def frame_on_floor(bike: Bike, v: float = 0.3) -> list[str]:
    """Anything but the two tyres on the floor while rolling upright: a
    geometry the frame was not drawn for (a small wheel drops the built
    frame's rear pads onto the floor, and the bike stands on them). Empty
    when the version is valid."""
    m = bike.model()
    d = rolling(bike, m, v)
    return [n for n in floor_touchers(m, d)
            if not n.startswith(("front_tire", "rear_tire"))]


def roll(data) -> float:
    w, x, y, z = data.qpos[3:7]
    return float(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))


def roll_rate(data) -> float:
    """About the chassis x axis (the freejoint's angular velocity is local)."""
    return float(data.qvel[3])


def speed(data) -> float:
    """Forward speed along the chassis heading, m/s."""
    w, x, y, z = data.qpos[3:7]
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return float(np.cos(yaw) * data.qvel[0] + np.sin(yaw) * data.qvel[1])


def steer_addr(model) -> tuple[int, int]:
    j = model.joint("steer_joint")
    return int(j.qposadr[0]), int(j.dofadr[0])


def wing_down(model, data) -> bool:
    """A wing touching the floor: the bike has fallen onto it."""
    for i in range(data.ncon):
        c = data.contact[i]
        b1 = model.body(model.geom_bodyid[c.geom1]).name
        b2 = model.body(model.geom_bodyid[c.geom2]).name
        if "world" in (b1, b2) and ("wing" in b1 or "wing" in b2):
            return True
    return False
