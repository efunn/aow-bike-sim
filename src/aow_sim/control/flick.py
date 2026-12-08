"""Two-arc 180-degree flick: trajectory representation, rollout, cost, I/O.

The flick is a reverse-arc then forward-arc, with the front wheel sweeping
continuously 0->180 deg in one direction while the drive flips reverse->forward
(so the same steer direction yields same-sign yaw across both arcs). It is a
hard coordination problem, so the feedforward trajectory (steer + hub) is found
offline by trajectory optimization (see optimize_flick.py); a roll->crawl
balance runs underneath during the rollout.

This module holds the pieces the optimizer and the replay controller share:
  FlickTrajectory  — the parameterized feedforward schedules.
  rollout / cost   — simulate a candidate and score it.
  load_move/save   — read/write moves/<name>.yaml (the optimizer's output).

THE TRAJECTORY FLICK IS DEPRECATED (2026-09-21): an early attempt at a
manoeuvre that hands back to the analytic LQR, optimised against the July 2026
plant and never re-run. It falls on the current one and is no longer
supported; re-optimise before relying on it.
`load_move` and `MOVES_DIR` are NOT deprecated -- every RL move loads through
them, flick_rl included.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import date
from pathlib import Path

import numpy as np
import yaml

from .balance import extract_state, mix

GRAVITY = 9.81
MOVES_DIR = Path(__file__).resolve().parents[3] / "moves"  # repo-root/moves
# Retired moves: tracked, still loadable by bare name (move_path falls back
# here), but out of the teleop menu and out of the way. Moving a move between
# the two is a `mv`, never a rename -- its name is cited in commits and docs.
ARCHIVE = "archive"
MOVES_ARCHIVE = MOVES_DIR / ARCHIVE


def move_path(name: str, moves_dir: Path | str | None = None,
              suffix: str = ".yaml") -> Path:
    """`moves/NAME.yaml`, else `moves/archive/NAME.yaml` if only that exists.

    Returns the top-level path when neither does, so a caller's
    FileNotFoundError still names the place a new export would go.
    """
    d = Path(moves_dir or MOVES_DIR)
    p = d / f"{name}{suffix}"
    if not p.exists():
        a = d / ARCHIVE / f"{name}{suffix}"
        if a.exists():
            return a
    return p

# Parameter vector layout (7): [T, s1, s2, s3, v1, v2, v3]
#   steer knots at fractions 1/4,2/4,3/4 of T, endpoints 0 and pi (sorted).
#   hub knots at the same interior fractions, endpoints 0 and 0.
N_PARAM = 7
PARAM_BOUNDS = [
    (1.5, 4.0),                    # T horizon [s]
    (0.0, np.pi), (0.0, np.pi), (0.0, np.pi),   # steer knots [rad]
    (-0.6, 0.6), (-0.6, 0.6), (-0.6, 0.6),      # hub knots [m/s]
]


@dataclass
class FlickTrajectory:
    T: float
    steer_knots: np.ndarray   # 3 interior knots [rad]; profile is [0,*,*,*,pi]
    hub_knots: np.ndarray     # 3 interior knots [m/s]; profile is [0,*,*,*,0]
    direction: int = 1        # +1 as-authored; -1 mirrors steer & keeps hub
    kind: str = "trajectory"  # vs "policy" (RL); DriveController branches on this

    @classmethod
    def from_params(cls, p, direction: int = 1) -> "FlickTrajectory":
        return cls(float(p[0]), np.sort(np.asarray(p[1:4], float)),
                   np.asarray(p[4:7], float), direction)

    def _knot_times(self) -> np.ndarray:
        return np.array([0.0, 0.25, 0.5, 0.75, 1.0]) * self.T

    def steer(self, t: float) -> float:
        vals = np.concatenate([[0.0], self.steer_knots, [np.pi]])
        return self.direction * float(np.interp(t, self._knot_times(), vals))

    def hub(self, t: float) -> float:
        vals = np.concatenate([[0.0], self.hub_knots, [0.0]])
        return float(np.interp(t, self._knot_times(), vals))

    def to_dict(self) -> dict:
        return {"horizon": round(self.T, 4),
                "steer_knots": [round(float(x), 4) for x in self.steer_knots],
                "hub_knots": [round(float(x), 4) for x in self.hub_knots]}


def _fresh(model, eq_qpos):
    # Lazy: _fresh and the scoring rollout below are OFFLINE trajectory-
    # optimization helpers. The bike only ever calls load_move/FlickTrajectory
    # to replay an authored move, and has no MuJoCo installed.
    import mujoco
    data = mujoco.MjData(model)
    data.qpos[:] = eq_qpos
    a = np.deg2rad(0.5)                      # tiny lean so balance is exercised
    data.qpos[3:7] = [np.cos(a / 2), np.sin(a / 2), 0, 0]
    mujoco.mj_forward(model, data)
    return data


def rollout(model, params, eq_qpos, K0, flick: FlickTrajectory,
            settle: float = 2.0) -> dict:
    """Simulate one flick with feedforward steer+hub and roll->crawl balance.
    Returns metrics: max roll, max lateral |y|, final yaw/rates, x shift, fell."""
    import mujoco       # offline scoring only; see _fresh
    aid = {n: model.actuator(n).id for n in ("drive_a", "drive_b", "steer")}
    rate_hz = params["control"]["rate_hz"]
    ctrl_dt = 1.0 / rate_hz
    r_wheel = params["omni_wheel"]["outer_radius"]

    data = _fresh(model, eq_qpos)
    p0 = data.qpos[:2].copy()
    yaw0 = extract_state(data, p0).yaw
    psi = yaw0
    raw_prev = yaw0
    next_t = 0.0
    u = np.zeros(model.nu)
    total = flick.T + settle
    max_roll = 0.0
    max_roll_rate = 0.0
    max_lat = 0.0

    for _ in range(int(round(total / model.opt.timestep))):
        if data.time + 1e-12 >= next_t:
            s = extract_state(data, p0)
            psi += np.arctan2(np.sin(s.yaw - raw_prev), np.cos(s.yaw - raw_prev))
            raw_prev = s.yaw
            tau = min(data.time, flick.T)
            steer_ff = flick.steer(tau)
            hub = flick.hub(tau) if data.time < flick.T else 0.0
            # roll/lateral -> crawl balance (LQR-derived gains, crawl channel
            # only; steer & yaw states excluded — steer is committed, yaw is
            # the maneuver). Keeps the bike upright AND laterally bounded.
            d_bal = float(-K0[0] @ np.array([
                s.e_lat, s.roll, 0.0, 0.0, s.v_lat, s.roll_rate, 0.0, 0.0]))
            common = hub / r_wheel
            a, b = mix(common, d_bal)
            u[aid["drive_a"]], u[aid["drive_b"]] = a, b
            u[aid["steer"]] = steer_ff
            next_t = data.time + ctrl_dt
        data.ctrl[:] = u
        mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)):
            return {"fell": True, "max_roll": np.pi, "max_roll_rate": 99.0,
                    "max_lat": 9.9,
                    "yaw_final": psi - yaw0, "roll_f": np.pi, "roll_rate_f": 9.9,
                    "yaw_rate_f": 9.9, "v_f": 9.9, "x_shift": 0.0}
        sr = extract_state(data, p0)
        max_roll = max(max_roll, abs(sr.roll))
        max_roll_rate = max(max_roll_rate, abs(sr.roll_rate))
        # lateral offset in the START yaw frame (y perpendicular to entry heading)
        d = data.qpos[:2] - p0
        lat = -np.sin(yaw0) * d[0] + np.cos(yaw0) * d[1]
        max_lat = max(max_lat, abs(lat))

    s = extract_state(data, p0)
    psi += np.arctan2(np.sin(s.yaw - raw_prev), np.cos(s.yaw - raw_prev))
    d = data.qpos[:2] - p0
    x_shift = np.cos(yaw0) * d[0] + np.sin(yaw0) * d[1]
    return {
        "fell": bool(max_roll > np.deg2rad(60)),
        "max_roll": float(max_roll),
        "max_roll_rate": float(max_roll_rate),
        "max_lat": float(max_lat),
        "yaw_final": float(psi - yaw0),
        "roll_f": float(abs(s.roll)),
        "roll_rate_f": float(abs(s.roll_rate)),
        "yaw_rate_f": float(abs(data.qvel[5])),
        "v_f": float(abs(s.v_lon)),
        "x_shift": float(x_shift),
        "T": float(flick.T),
    }


# Cost weights (kept here so the move file can record them).
COST_WEIGHTS = dict(fell=1000.0, roll=3.0, rollrate=0.6, yaw=8.0, lat=15.0,
                    settle=2.0, time=0.5)


def cost(m: dict, weights: dict = COST_WEIGHTS) -> float:
    w = weights
    settle = m["roll_f"] + m["roll_rate_f"] + m["yaw_rate_f"] + m["v_f"]
    # Target |yaw| = 180 deg: a flick either direction is valid (mirror later).
    yaw_err2 = min((m["yaw_final"] - np.pi) ** 2, (m["yaw_final"] + np.pi) ** 2)
    return (w["fell"] * m["fell"]
            + w["roll"] * m["max_roll"]
            + w.get("rollrate", 0.0) * m.get("max_roll_rate", 0.0)  # damp oscillation
            + w["yaw"] * yaw_err2
            + w["lat"] * m["max_lat"]
            + w["settle"] * settle
            + w["time"] * m.get("T", 0.0))


# -- move file I/O ---------------------------------------------------------

def reserve_move_name(name: str, moves_dir: Path | str | None = None) -> str:
    """Return `name`, or the first free `name_2`, `name_3`, ... if it is taken.

    Every trainer's `_finish` wrote `moves/<name>.{npz,yaml}` unconditionally,
    so re-using an --export-name silently destroyed a previous export — hours
    of training, gone with no prompt and no copy. Suffixing rather than
    refusing matters because the collision is only discovered at the END of a
    run, after the export, verification and eval have already been computed:
    refusing there would throw away the very thing it is trying to protect.

    A name is taken if EITHER file exists; the pair must stay together, and a
    half-existing name is exactly the state worth stepping over.
    """
    d = Path(moves_dir or MOVES_DIR)
    # Taken in the archive counts too: an archived name still loads by bare name.
    free = lambda n: not any((dd / f"{n}{x}").exists() for dd in (d, d / ARCHIVE)
                             for x in (".yaml", ".npz"))
    if free(name):
        return name
    i = 2
    while not free(f"{name}_{i}"):
        i += 1
    return f"{name}_{i}"


def check_move_digest(move, params, warn=None) -> str:
    """Warn — do NOT raise — if `move` was trained against different params.

    The asymmetry with `hw/state.py`, which raises on a stale deploy bundle,
    is deliberate and is about what the operator is doing. A bundle mismatch
    means the bike is about to fly gains designed for a different machine,
    with nobody watching a number. Loading an older policy in teleop is
    something you do ON PURPOSE, to compare it against a newer one — refusing
    would break the main way these get evaluated.

    What it catches is the quiet case: a physical parameter moves, and every
    policy in moves/ silently becomes an artifact of the old plant. Nothing
    else says so. `params_digest` is empty for moves exported before the
    field existed, which is not a mismatch — it is an unknown, and is
    reported as one only once, on the first load.

    Returns "" when there is nothing to say, else the message (also emitted
    through `warn`, default `print`).
    """
    from ..params import params_digest, plant_digest   # numpy-free; see there
    name = getattr(move, "name", "?")
    # PREFER plant_digest. A policy reads nothing out of params["control"], so
    # judging it on the whole file failed it for LQR weights and PD gains it
    # cannot see. Exports stamped before the split carry only the legacy field
    # and are still judged the old way -- deliberately not backfilled, because
    # a migration that silently blesses a stale artifact defeats the mechanism.
    stamped_plant = getattr(move, "plant_digest", "")
    stamped = getattr(move, "params_digest", "")
    if stamped_plant:
        if stamped_plant == plant_digest(params):
            return ""
        msg = (f"moves/{name} was trained on plant {stamped_plant}, but the "
               f"bike now hashes to {plant_digest(params)} — this policy is an "
               "artifact of a DIFFERENT machine. Fine for a comparison; "
               "retrain before trusting it.")
    elif not stamped:
        msg = (f"moves/{name} carries no digest (exported before the field "
               "existed) — cannot tell whether it matches the current "
               "bike_params.yaml")
    elif stamped != params_digest(params):
        msg = (f"moves/{name} predates the digest split and was trained at "
               f"params digest {stamped}, which does not match the current "
               f"{params_digest(params)}. NOTE this is the WHOLE-FILE hash, so "
               "it can differ over controller settings the policy never reads; "
               "re-export it to be judged on the plant alone.")
    else:
        return ""
    (warn or print)(msg)
    return msg


def load_move(name: str, moves_dir: Path | str | None = None):
    """Load a move by name. `type: trajectory` (default/absent) -> a
    FlickTrajectory (scipy optimizer output); `type: rl` -> an MLPPolicy (RL
    output, replayed with numpy). Both carry `.kind` so DriveController can
    tell them apart."""
    path = move_path(name, moves_dir)
    with open(path) as f:
        d = yaml.safe_load(f)
    if d.get("type", "trajectory") == "rl":
        from .policy import load_policy_npz          # numpy-only
        pol = load_policy_npz(path.parent / d["policy_file"])
        pol.target = np.deg2rad(d.get("yaw_target_deg", 180.0))
        # Ball moves aim at a WORLD-frame launch direction instead of a yaw
        # target; carried through so replay builds the same observation training
        # did (ball_spec heading is measured against this, not the start pose).
        pol.launch_target = np.deg2rad(d.get("launch_target_deg", 0.0))
        pol.horizon = float(d.get("max_episode_s", 4.0))  # replay-safety timeout
        # Pivot moves: the velocity envelope the policy was trained for
        # (command_pivot_rl clamps its v_end argument to this).
        pol.v_max = float(d.get("v_max", 0.6))
        # General policy: the LATERAL (crab) envelope, as a fraction of v_max.
        # Teleop clamps its crab command to this so the operator cannot ask
        # for a sideways speed the policy never saw. The 0.4 default matches
        # every general_rl exported before the field existed.
        pol.v_lat_frac = float(d.get("v_lat_frac", 0.4))
        # The general (always-on) policy trains at its own control rate, which
        # need not be the controller's; replay must query it at that rate or
        # the effective action scale and closed-loop timing both shift.
        # 0.0 means "unspecified" -> replay falls back to the controller rate.
        pol.control_rate_hz = float(d.get("control_rate_hz", 0.0))
        # General policy: velocity-window time constant [s]. Part of the
        # OBSERVATION CONTRACT, not a preference — it decides whether the
        # policy expects 15 or 17 entries, and replay must low-pass with the
        # same constant or it feeds the net an input it never trained on.
        # 0.0 = no window, which is what every general_rl exported before the
        # field existed was trained with.
        pol.vel_window_s = float(d.get("vel_window_s", 0.0))
        # Does the policy observe (pitch, pitch_rate)? Also part of the obs
        # contract. Together with vel_window_s these decide the layout, and
        # `obs_layout` records the resulting entry names so a width collision
        # between two different feature combinations cannot pass silently.
        pol.obs_zero_lat = bool(d.get("obs_zero_lat", False))
        pol.obs_odometry = bool(d.get("obs_odometry", False))
        pol.odometry_encoder = str(d.get("odometry_encoder", "ideal"))
        # "joint" for every export before the field: they trained on the exact
        # steer velocity. "counts" = the Pi's differenced servo counts.
        pol.steer_rate_encoder = str(d.get("steer_rate_encoder", "joint"))
        # The resolved drivetrain overlay it trained on; None = ideal drives.
        pol.drivetrain_model = d.get("drivetrain_model")
        # The wheel play it trained with; None = none (or before the field).
        pol.wheel_play = d.get("wheel_play")
        pol.floor = d.get("floor")
        # The attitude error model this policy trained against. Same contract
        # role as the two lines above and the same invisible failure: the AHRS
        # corrupts roll/roll_rate/yaw_rate IN PLACE, so a policy evaluated
        # without it gets the right-shaped observation off a cleaner sensor
        # than it ever saw. Carried onto the policy (not left in the yaml)
        # because `general_spec.policy_env_overrides` reads it off the loaded
        # object, and because a caller forcing a sensor mode sets it HERE --
        # see that function's precedence note.
        #
        # tau defaults to the module constant rather than to a literal so an
        # AHRS move that predates the field still lands on the same number
        # `general_env` would have used; "none" moves ignore it entirely.
        from ..sim_ahrs import TAU_ORIENT_S
        pol.ahrs_level = str(d.get("ahrs_level", "none"))
        pol.ahrs_tau_s = float(d.get("ahrs_tau_s", TAU_ORIENT_S))
        pol.ahrs_channels = str(d.get("ahrs_channels", "both"))
        pol.obs_pitch = bool(d.get("obs_pitch", False))
        # Wings: observed and/or driven. Both part of the obs/action contract,
        # and `wing_max_deg` is the cap replay must integrate against or the
        # policy commands a stroke it never trained on.
        pol.obs_wings = bool(d.get("obs_wings", False))
        pol.act_wings = bool(d.get("act_wings", False))
        # The co-rotating pair (build_model _add_swing_wings). Same contract
        # role as the two above, and it has to be carried HERE as well as
        # written by the exporter: `general_spec.policy_flags` reads these off
        # the loaded object, so a key that reaches the yaml but not the policy
        # makes the layout guard compare a 17-wide declaration against a
        # 15-wide "flags give", and refuse a move that is actually fine.
        pol.obs_swing = bool(d.get("obs_swing", False))
        pol.act_swing = bool(d.get("act_swing", False))
        # The style bit: a command entry the operator sets (drive.set_style).
        pol.obs_style = bool(d.get("obs_style", False))
        # The detent phase + diff rate (general_spec.detent_angle).
        pol.obs_detent = bool(d.get("obs_detent", False))
        # The crank's previous action and its goal's lead.
        pol.obs_prev_swing = bool(d.get("obs_prev_swing", False))
        pol.wing_max_deg = float(d.get("wing_max_deg", 90.0))
        # Which swing mechanism (the four-bar or the geared stand-in) and the
        # tip masses on it: the same layout either way, so only these say.
        pol.swing_linkage = bool(d.get("swing_linkage", False))
        # The righting module it trained on. Absent = before 2026-10-09:
        # the wingless bike, or V1 for a four-bar policy (nodiff_2).
        pol.righting_module = str(d.get(
            "righting_module", "v1" if pol.swing_linkage else "none"))
        pol.righting_rigid = bool(d.get("righting_rigid", False))
        pol.swing_tip_mass_kg = float(d.get("swing_tip_mass_kg", 0.0))
        pol.wing_touch_fails = bool(d.get("wing_touch_fails", False))
        # The 4th action as a crank GOAL (general_spec.crank_goal); None = a
        # rate, every swing policy before 2026-12-07.
        pol.crank = d.get("crank")
        pol.obs_layout = tuple(d.get("obs_layout", ()) or ())
        # The parameter set this policy was TRAINED against. `plant_digest` is
        # the one that means anything for a policy; `params_digest` is the
        # legacy whole-file hash, kept so pre-split exports still get judged.
        # Both "" for moves exported before their field existed. See
        # check_move_digest.
        pol.params_digest = str(d.get("params_digest", ""))
        pol.plant_digest = str(d.get("plant_digest", ""))
        pol.name = name
        return pol
    return FlickTrajectory(float(d["horizon"]),
                           np.asarray(d["steer_knots"], float),
                           np.asarray(d["hub_knots"], float))


def save_move(name: str, flick: FlickTrajectory, metrics: dict,
              weights: dict, moves_dir: Path | str | None = None) -> Path:
    d = Path(moves_dir or MOVES_DIR)
    d.mkdir(exist_ok=True)
    path = d / f"{name}.yaml"
    doc = {"name": name, **flick.to_dict(),
           "optimized": {
               "date": date.today().isoformat(),
               "cost_weights": {k: float(v) for k, v in weights.items()},
               "metrics": {
                   "lateral_envelope_m": round(float(metrics["max_lat"]), 4),
                   "lateral_envelope_L": None,   # filled by caller if wanted
                   "final_yaw_deg": round(float(np.degrees(metrics["yaw_final"])), 2),
                   "max_roll_deg": round(float(np.degrees(metrics["max_roll"])), 2),
                   "max_roll_rate_deg_s": round(
                       float(np.degrees(metrics.get("max_roll_rate", 0.0))), 1),
                   "x_shift_m": round(float(metrics["x_shift"]), 3),
                   "duration_s": round(float(flick.T), 3),
               }}}
    with open(path, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    return path
