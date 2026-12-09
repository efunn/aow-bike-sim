"""When during training does v7's pinned differential appear?

Every checkpoint of every seed (exported with --no-eval to a scratch moves dir,
names v7_s<seed>_<steps in 0.1M>), flown like crank_commands.py (rl_general_rate.yaml's
eval env, the policy's own crank, no randomization) at a fixed forward command
from standing on each blade, 8 s. Prints mean |diff action| and forward speed
over the last 4 s.

  PYTHONPATH=src python analysis/policy/crank_eval/diff_over_training.py <moves dir>
"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

CONFIG = "config/rl/rl_general_rate.yaml"
SPEEDS = (0.6, 0.9)


def fly(job):
    d, name, v, side = job
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config, extract_state
    from aow_sim.eval_general import _eval_cfg
    cfg, pol = _eval_cfg(_load_rl_config(CONFIG)), load_move(name, d)
    cfg["env"].update(crank=pol.crank, obs_prev_swing=pol.obs_prev_swing,
                      wing_max_deg=pol.wing_max_deg, max_episode_s=8.0)
    cfg["env"]["action_bounds"]["wing_rate_max"] = float(pol.bounds.wing_rate_max)
    env, sc = GeneralEnv(rl_cfg=cfg, seed=0), np.array(pol.bounds.to_list())
    o, _ = env.reset(seed=10, options={"start": "propped", "side": side, "v_cmd": (v, 0.0),
                                       "psi_cmd_rel": 0.0, "difficulty": 1.0})
    pol.reset()
    A, S, fell = [], [], False
    for _ in range(400):
        a = np.asarray(pol.action(o), float) / sc
        o, _r, te, tr, i = env.step(a)
        A.append(a[2]); S.append(extract_state(env.data, env._p0).v_lon)
        fell |= bool(i.get("falls", 0))
        if te or tr:
            break
    return job, abs(np.mean(A[-200:])), np.mean(S[-200:]), fell


if __name__ == "__main__":
    d = Path(sys.argv[1])
    names = sorted(p.stem for p in d.glob("v7_s*.yaml"))
    jobs = [(d, n, v, s) for n in names for v in SPEEDS for s in (1, -1)]
    R = {}
    with ProcessPoolExecutor(8) as ex:
        for (dd, n, v, s), da, sp, f in ex.map(fly, jobs):
            R.setdefault(n, {}).setdefault(v, []).append((da, sp, f))
    print("|diff| and forward speed, mean of the two blades; * = a fall in either")
    print("%-14s %s" % ("checkpoint", "  ".join("cmd %.1f: |diff|  speed" % v for v in SPEEDS)))
    for n in names:
        cells = []
        for v in SPEEDS:
            x = R[n][v]
            cells.append("        %5.2f  %5.2f%s" % (np.mean([a for a, _, _ in x]),
                                                np.mean([s for _, s, _ in x]),
                                                "*" if any(f for *_, f in x) else " "))
        s, m = n.split("_")[1], int(n.split("_")[2]) / 10
        print("%-3s %6.1fM    %s" % (s, m, "  ".join(cells)))
