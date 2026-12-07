"""Starting states for a bike that is already down: mid-fall, and lying.

    pool = drop_pool(model, data, eq, pre_step, hold, roll_of, cfg, rng)
    side, qpos, qvel = pool["rest"][0]

Each is a DROP in the sim, as righting_env's are: the bike cut upright with a
roll kick (and some speed), the crank limp, held at centre, or held at the
bike's lying angle in turn, the drives holding. From one drop come the states
passed on the way down, one every `snap_dt_s` from `takeover_deg` of roll, and
the state it comes to rest in. Training only (GeneralEnv `start_down`).
"""
from __future__ import annotations

import mujoco
import numpy as np


def drop_pool(model, data, eq, pre_step, hold, roll_of, cfg: dict, rng) -> dict:
    """{"falling": [(side, qpos, qvel)], "rest": [...]}, side +1 = on its right.

    `pre_step(data)` is the env's own per-substep hooks; `hold(data, crank,
    current)` points every command at "hold" with the crank's goal [rad] and
    Goal Current, after qpos and qvel are set; `roll_of(data)` [rad].
    """
    dt = model.opt.timestep
    every = max(1, round(cfg["snap_dt_s"] / dt))
    window = int(cfg["fall_window_s"] / dt)
    take, lying = np.deg2rad(cfg["takeover_deg"]), np.deg2rad(cfg["min_lying_deg"])
    rest = np.deg2rad(cfg["rest_crank_deg"])
    modes = ((0.0, 0), (0.0, cfg["held_current"]), (rest, cfg["rest_current"]))
    pool = {"falling": [], "rest": []}
    for side in (1, -1):
        for i in range(int(cfg["n_per_side"])):
            goal, current = modes[i % len(modes)]
            data.qpos[:] = eq
            data.qvel[:] = 0.0
            data.qvel[0] = rng.uniform(-1, 1) * cfg["v_max"]
            data.qvel[3] = side * rng.uniform(*cfg["kick_range"])
            hold(data, -side * goal, current)
            k0 = None
            for k in range(int(cfg["drop_s"] / dt)):
                pre_step(data)
                mujoco.mj_step(model, data)
                if k0 is None and side * roll_of(data) > take:
                    k0 = k
                if k0 is not None and k - k0 < window and (k - k0) % every == 0:
                    pool["falling"].append((side, data.qpos.copy(), data.qvel.copy()))
            if side * roll_of(data) > lying:
                pool["rest"].append((side, data.qpos.copy(), np.zeros(model.nv)))
    for kind in pool:
        if {s for s, _, _ in pool[kind]} != {1, -1}:
            raise RuntimeError(f"drops gave no {kind} state on one side; check start_down")
    return pool
