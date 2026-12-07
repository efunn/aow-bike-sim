"""Does the physics step change what a policy does? One policy, several steps.

    python analysis/contact/timestep_policies.py                # 0.2, 0.4, 0.5 ms
    python analysis/contact/timestep_policies.py --dt 4e-4 6e-4

`contact_surrogates.py --study timestep` asks the contact alone; this flies
the trained policies at each `sim.timestep`, so the wheel play, the detent,
the servos and the blades are in it. Per policy and step:

  grid      the eval's driving commands (5 s each), `--shifts` times over from
            starts rolled by 0, -0.5, +1, -1.5 deg: survival, tracking, speed
            reached over speed asked, the errors at the end, drift on a hold
  stand     on a blade with no command, the blade exact and 4 deg further
            out than it reads (offset -4, the case that slaps), 8 seeds
            x 2 sides x 20 s (blade_slap.py): crank rms [deg/s], reversals/s
  get-ups   from lying and mid-fall, 6 each a side

0.2 ms is the reference; the question is whether 0.5 is further from it than
0.4 is. Read-only.
"""
from __future__ import annotations

import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "policy"))

POLICIES = {"general_rl_rules": "config/rl/rl_general_rules.yaml",
            "general_puffer_5090_v6_s1_80M": "config/rl/rl_general_v6.yaml"}


def _env(config, dt, seconds=None):
    from aow_sim.build_model import load_params
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.eval_general import _eval_cfg
    p = load_params()
    p["sim"]["timestep"] = dt
    cfg = _eval_cfg(_load_rl_config(config))
    if seconds:
        cfg["env"]["max_episode_s"] = seconds + 1.0
    return GeneralEnv(p, cfg, seed=0)


def _actor(move):
    from aow_sim.control.flick import load_move
    pol = load_move(move)
    pol.reset()
    scale = np.array(pol.bounds.to_list())

    def act(obs):
        a = np.asarray(pol.action(obs))
        return a / scale[:len(a)]
    act.reset = pol.reset
    return act


def grid(job):
    from aow_sim.eval_general import _eval_episodes, eval_cmds
    import mujoco
    move, config, dt, shift = job
    env, act = _env(config, dt), _actor(move)
    if shift:
        # another start, not another seed: with randomisation off the seed
        # moves only the sensor noise
        reset = env.reset

        def rolled(**k):
            first = reset(**k)
            a = np.deg2rad(0.5 * shift * (-1) ** shift)
            q = np.zeros(4)
            mujoco.mju_mulQuat(q, env.data.qpos[3:7].copy(),
                               np.array([np.cos(a / 2), np.sin(a / 2), 0, 0]))
            env.data.qpos[3:7] = q
            mujoco.mj_forward(env.model, env.data)
            return first        # one observation, 20 ms, before the roll
        env.reset = rolled
    m, _rows = _eval_episodes(env, act, eval_cmds(env.v_max))
    return job, m


def stand(job):
    from blade_slap import measure
    from aow_sim.control.general_env import extract_state
    move, config, dt, off, seed, side = job
    env, act = _env(config, dt, 20.0), _actor(move)
    act.reset()
    obs, _ = env.reset(seed=seed, options={
        "start": "propped", "side": side, "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0,
        "difficulty": 1.0, "crank_offset_deg": (-off, off)})
    crank, roll = [], []
    for _ in range(1000):
        obs, _r, te, tr, _i = env.step(act(obs))
        crank.append(np.degrees(env.data.qpos[env._wj]))
        roll.append(np.degrees(extract_state(env.data, env._p0).roll))
        if te or tr:
            break
    k = 150 if len(crank) > 200 else 0
    return job, measure(crank[k:], roll[k:])


def getups(job):
    from aow_sim.eval_general import _eval_getups
    move, config, dt = job
    return job, _eval_getups(_env(config, dt), _actor(move), n=6)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dt", type=float, nargs="+", default=[2e-4, 4e-4, 5e-4])
    ap.add_argument("--policies", nargs="+", default=list(POLICIES), choices=list(POLICIES))
    ap.add_argument("--shifts", type=int, default=4)
    a = ap.parse_args()
    with ProcessPoolExecutor(8) as ex:
        for move in a.policies:
            cfg = POLICIES[move]
            crank = "rules" in move
            g = {}
            for (_, _, dt, _), out in ex.map(grid, [(move, cfg, dt, s) for dt in a.dt
                                                    for s in range(a.shifts)]):
                g.setdefault(dt, []).append(out)
            print(f"\n{move}: the driving grid, {a.shifts} starts; mean (spread over the starts)")
            keys = [k for k in KEYS if k in g[a.dt[0]][0]]
            print(f"{'dt ms':>6s} " + " ".join(f"{k:>18s}" for k in keys))
            for dt, outs in g.items():
                cells = []
                for k in keys:
                    v = np.array([o[k] for o in outs], float)
                    cells.append(f"{v.mean():9.3f} ({v.std():.3f})".rjust(18))
                print(f"{dt * 1e3:6.2f} " + " ".join(cells))
            if not crank:
                continue
            s = {}
            for (_, _, dt, off, _, _), r in ex.map(stand, [
                    (move, cfg, dt, off, seed, side) for dt in a.dt for off in (0.0, -4.0)
                    for seed in range(1, 9) for side in (1, -1)]):
                s.setdefault((dt, off), []).append(r)
            print(f"{'dt ms':>6s} {'offset':>7s} {'crank deg/s':>12s} {'reversals/s':>12s} "
                  f"{'lean':>6s} {'over 25':>8s}")
            for (dt, off), r in s.items():
                x = np.array(r)
                print(f"{dt * 1e3:6.2f} {off:+7.1f} {x[:, 0].mean():6.0f} ({x[:, 0].std():3.0f}) "
                      f"{x[:, 1].mean():12.1f} {x[:, 2].mean():6.1f} {(x[:, 3] > 25).mean():8.2f}")
            for (_, _, dt), out in ex.map(getups, [(move, cfg, dt) for dt in a.dt]):
                print(f"{dt * 1e3:6.2f} get-ups {out}")


KEYS = ("survive_rate", "track", "speed_ratio_fwd", "speed_ratio_rev", "vel_err",
        "head_err_deg", "drift_m")

if __name__ == "__main__":
    main()
