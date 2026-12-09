"""The crank's 4th action (aow_sim.gpu.action.apply_crank) against
GeneralEnv.step's crank_goal with `rate: true`, step by step in the loop:
GeneralEnv flies its config from lying, stuck and upright starts with random
actions (half of them pushed to the ends), with the blades' read offsets
drawn per episode as in training; before each step the kernel gets the
state the step starts from, afterwards its goal and ctrl are compared with
GeneralEnv's. CPU Warp:

  PYTHONPATH=src ~/miniforge3/envs/aow-sim-gpu/bin/python \\
      analysis/gpu/phase2/check_crank_action.py
"""
import argparse

import numpy as np
import warp as wp

from aow_sim.control.general_env import GeneralEnv, _load_rl_config
from aow_sim.gpu import action as ga


def main(a):
    wp.config.quiet = True
    wp.init()
    env = GeneralEnv(None, _load_rl_config(a.config), seed=a.seed)
    c = ga.crank_const_from(env)
    ga.const_from(env)                       # the 3-channel half accepts it too
    rng = np.random.default_rng(a.seed)
    aw = env._aid["wings"]
    e_goal, e_ctrl, n, eased, clamped = [], [], 0, 0, 0
    for ep, start in enumerate(a.starts):
        env.reset(seed=a.seed + ep, options={"start": start})
        for _ in range(a.steps):
            act = rng.uniform(-1.2, 1.2, env.action_space.shape)
            if rng.random() < 0.5:
                act[3] = np.sign(act[3])
            wing = wp.array([env._wing], dtype=float)
            off = wp.array(env._crank_off[None].astype(np.float32), dtype=float)
            ctrl = wp.array(env.data.ctrl[None].astype(np.float32), dtype=float)
            ga.launch_apply_crank(c, wp.array(act[None].astype(np.float32), dtype=float),
                                  wp.array(env.data.qpos[None].astype(np.float32), dtype=float),
                                  wing, off, ctrl)
            crank = env._crank_read()
            _, _, term, trunc, _ = env.step(act)
            e_goal.append(abs(wing.numpy()[0] - env._wing))
            e_ctrl.append(abs(ctrl.numpy()[0, aw] - env.data.ctrl[aw]))
            n += 1
            eased += (env._wing - crank) * crank > 0
            clamped += abs(abs(env._wing) - env.wing_max) < 1e-9
            if term or trunc:
                break
    print(f"{a.config}: {n} steps; goal further out {eased / n:.0%}, at the stroke's end "
          f"{clamped / n:.0%}")
    print(f"  goal max |err| {max(e_goal):.3g} rad, ctrl max |err| {max(e_ctrl):.3g} rad")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config/rl/rl_general_rate3.yaml")
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--starts", nargs="+", default=["rest", "stuck", "upright", "propped"])
    main(ap.parse_args())
