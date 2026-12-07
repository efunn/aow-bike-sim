"""mjModel/mjData stand-ins, so the controllers run unmodified on hardware.

The balance/drive control path touches mjData through exactly four attributes
— `qpos`, `qvel`, `time`, `ctrl` — and mjModel through a handful of constants.
That is shallow enough to duck-type, which is much better than refactoring the
controllers behind an abstract state interface: there is then no second code
path to keep in agreement with the simulator, and `tests/test_hw_replay.py`
can prove the two produce identical commands.

What actually gets filled, out of a ~40-DOF model:

    qpos[0:7]            chassis freejoint — [x, y, z, quat(w,x,y,z)]
    qpos[steer_qposadr]  steer joint, multi-turn radians
    qvel[0:6]            chassis freejoint — [vx, vy, vz(world), wx, wy, wz(body)]
    qvel[steer_dofadr]   steer joint rate
    qpos/qvel[crank]     the righting crank, for a policy that drives it

Everything else stays zero. The rollers, hub, ring, and front wheel have no
sensors and no controller reads them.

Two conventions inherited from MuJoCo's freejoint, both load-bearing:
  * qvel[0:3] is WORLD-frame linear velocity (extract_state rotates it into
    the body frame by yaw), while qvel[3:6] is BODY-frame angular velocity.
    The odometry estimator must therefore hand back world-frame linear and
    body-frame angular. Getting this backwards is silent and destabilizing.
  * qpos[3:7] is (w, x, y, z), not (x, y, z, w).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..control.lqr_design import LQRDesign


class _Named:
    """Stands in for the objects `model.actuator(name)` / `model.joint(name)`
    return; the controllers only ever read `.id`, `.qposadr`, `.dofadr`."""

    def __init__(self, id=0, qposadr=0, dofadr=0):
        self.id = int(id)
        self.qposadr = np.array([int(qposadr)])
        self.dofadr = np.array([int(dofadr)])


@dataclass
class DeployModel:
    """The mjModel constants `_Base.__init__` and `LQRBalance.__init__` read.

    Built from deploy/bundle.npz — no MJCF compile, no MuJoCo model on the Pi.
    """

    nq: int
    nv: int
    nu: int
    actuator_ctrlrange: np.ndarray
    actuator_ctrllimited: np.ndarray
    _actuators: dict
    _joints: dict

    def actuator(self, name: str) -> _Named:
        return self._actuators[name]

    def joint(self, name: str) -> _Named:
        return self._joints[name]


class HardwareData:
    """Quacks like mjData for the slots the controllers touch.

    `time` is the monotonic control-loop clock in seconds. The controllers use
    it only for zero-order-hold scheduling and maneuver timing, and
    `_Base.step` re-resets itself if time jumps backwards by more than 2 dt —
    so it must be monotonic, but its origin does not matter.
    """

    def __init__(self, nq: int, nv: int, nu: int):
        self.qpos = np.zeros(nq)
        self.qvel = np.zeros(nv)
        self.ctrl = np.zeros(nu)
        self.time = 0.0
        # Upright, identity orientation, so a controller constructed before the
        # first sensor read never sees an invalid (zero-norm) quaternion.
        self.qpos[3] = 1.0

    def set_orientation(self, quat_wxyz, gyro_body) -> None:
        """AHRS -> freejoint pose/rate. `gyro_body` is [wx, wy, wz] rad/s in
        the chassis frame (roll rate, pitch rate, yaw rate)."""
        q = np.asarray(quat_wxyz, dtype=float)
        self.qpos[3:7] = q / np.linalg.norm(q)
        self.qvel[3:6] = np.asarray(gyro_body, dtype=float)

    def set_velocity(self, v_world_xy) -> None:
        """Odometry -> freejoint linear velocity (WORLD frame, z left at 0)."""
        self.qvel[0:2] = np.asarray(v_world_xy, dtype=float)[:2]

    def integrate_position(self, dt: float) -> None:
        """Dead-reckon qpos[:2] from qvel[:2].

        Drifts without bound, and that is accepted: `general_rl` never reads
        world position (see control/general_spec.py), and the LQR/moves only
        need it over the seconds following a fresh anchor.
        """
        self.qpos[0:2] += self.qvel[0:2] * dt


def load_bundle(path: str | Path, params: dict | None = None,
                rate_hz: float | None = None
                ) -> tuple[LQRDesign, DeployModel]:
    """Load deploy/bundle.npz -> (LQRDesign, DeployModel).

    `rate_hz`: the loop rate the caller will tick the controller at. When the
    bundle carries a design at that rate (`onboard_rate_hz`, the bike's), that
    one is returned; otherwise the main one, whose `rate_hz` then says it is
    not the caller's -- the bike checks that before it will fly the LQR.

    If `params` is given, the bundle's digest is checked against it. A gain
    schedule designed for different parameters than the bike is running is a
    fall, not a warning — so this raises rather than warns.
    """
    d = np.load(path, allow_pickle=False)

    if params is not None:
        # params, not export_deploy: that module imports build_model and
        # linearize, i.e. MuJoCo and scipy, neither of which exists on the Pi.
        from ..params import params_digest, plant_digest, design_digest
        if "plant_digest" in d.files:
            # THE PLANT HALF RAISES. This covers DeployModel -- actuator ids,
            # joint addresses, qpos_eq -- which every controller uses, RL
            # included. Wrong here is a fall, not a warning.
            want, got = plant_digest(params), str(d["plant_digest"])
            if want != got:
                raise ValueError(
                    f"bundle {path} was built for plant digest {got}, but "
                    f"the loaded bike_params.yaml has plant digest {want}. "
                    f"Re-run `python -m aow_sim.export_deploy`.")
            # THE DESIGN HALF ONLY WARNS. It covers the LQR gain-design inputs
            # and nothing else. An RL policy cannot read any of them, so a
            # stale gain schedule must not be able to stop an RL run -- which
            # it did before the split, because run_bike loads this bundle
            # unconditionally for DeployModel whatever controller is chosen.
            dwant, dgot = design_digest(params), str(d["design_digest"])
            if dwant != dgot:
                print(f"WARNING: bundle {path} carries gains designed at "
                      f"design digest {dgot}, but the LQR design inputs now "
                      f"hash to {dwant}. "
                      f"The plant matches, so RL is unaffected; re-export "
                      f"before trusting the LQR.")
        else:
            # Pre-split bundle: only the whole-file hash to go on, so judge it
            # the old way. Not backfilled on purpose -- see
            # docs/plans/params-digest-split.md.
            want, got = params_digest(params), str(d["params_digest"])
            if want != got:
                raise ValueError(
                    f"bundle {path} predates the digest split and was designed "
                    f"for params digest {got}, but bike_params.yaml now hashes "
                    f"to {want}. Re-run `python -m aow_sim.export_deploy`.")

    sfx = ""
    if (rate_hz is not None and "onboard_rate_hz" in d.files
            and float(d["onboard_rate_hz"]) == float(rate_hz)):
        sfx = "_onboard"
    design = LQRDesign(
        K=d["K" + sfx], qpos_eq=d["qpos_eq"], fit_r2=d["fit_r2" + sfx],
        speeds=d["speeds"], Ks=d["Ks" + sfx], fit_r2_grid=d["fit_r2_grid" + sfx],
        K0_legacy=(d["K0_legacy" + sfx] if "K0_legacy" + sfx in d.files
                   else None),
        rate_hz=(float(d["onboard_rate_hz"]) if sfx else
                 float(d["rate_hz"]) if "rate_hz" in d.files else None),
    )
    names = [str(n) for n in d["actuator_names"]]
    joints = {"steer_joint": _Named(qposadr=d["steer_qposadr"],
                                    dofadr=d["steer_dofadr"])}
    if "crank_qposadr" in d.files:      # bundles before 2026-12-07 have none
        joints["swing_crank_joint"] = _Named(qposadr=d["crank_qposadr"],
                                             dofadr=d["crank_dofadr"])
    model = DeployModel(
        nq=int(d["nq"]), nv=int(d["nv"]), nu=int(d["nu"]),
        actuator_ctrlrange=d["actuator_ctrlrange"],
        actuator_ctrllimited=d["actuator_ctrllimited"],
        _actuators={n: _Named(id=i) for n, i in zip(names, d["actuator_ids"])},
        _joints=joints,
    )
    return design, model


def load_ahrs_mount(path: str | Path) -> tuple[np.ndarray, str]:
    """Load the AHRS mounting quaternion from a bundle -> (q_mount, source).

    Separate from `load_bundle` so its two-tuple return stays stable for the
    callers that only want the controller.

    Unlike the gain schedule, a missing value here is NOT fatal: bundles
    exported before this was persisted have no such key, and identity is
    exactly what the code assumed before. It is still worth shouting about —
    an uncalibrated mount is a permanent roll bias, not a neutral default —
    so the source string is returned for the caller to check rather than
    swallowed.
    """
    d = np.load(path, allow_pickle=False)
    if "ahrs_q_mount" not in d:
        return np.array([1.0, 0.0, 0.0, 0.0]), "absent"
    q = np.asarray(d["ahrs_q_mount"], dtype=float)
    return q / np.linalg.norm(q), str(d["ahrs_mount_source"])
