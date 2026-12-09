"""Does the sign of v7's differential follow steer x direction of travel?

Each policy, each blade, commands 0.6 / 0.9 forward and 0.3 / 0.5 back (C MuJoCo,
rl_general_v7.yaml, no randomization, 8 s). Over every step after the first 1 s
where |diff| > 0.5 and |steer| > 1 deg: the share where
sign(diff) == -sign(steer) * sign(v_lon), and the same for roll in place of steer.

  PYTHONPATH=src python analysis/policy/crank_eval/diff_vs_steer.py [moves...]
"""
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np

MOVES = sys.argv[1:] or ["general_rl_rate3"] + [f"general_puffer_5090_v7_s{s}_80M" for s in (1, 2, 3, 4)]


def fly(job):
    move, side, v = job
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config, extract_state
    from aow_sim.eval_general import _eval_cfg
    raw = _load_rl_config("config/rl/rl_general_v7.yaml")
    cfg = _eval_cfg(raw)
    cfg["randomization"] = {**raw["randomization"], "enabled": False}
    cfg["env"]["max_episode_s"] = 8.0
    pol = load_move(move)
    env, sc = GeneralEnv(rl_cfg=cfg, seed=0), np.array(pol.bounds.to_list())
    o, _ = env.reset(seed=10, options={"start": "propped", "side": side, "v_cmd": (v, 0.0),
                                       "psi_cmd_rel": 0.0, "difficulty": 1.0})
    env._next_resample = 1e9
    pol.reset()
    H = []
    for k in range(400):
        a = np.asarray(pol.action(o), float) / sc
        o, *_ = env.step(a)
        s = extract_state(env.data, env._p0)
        H.append([a[2], np.degrees(env.data.qpos[env._sj]), s.v_lon, np.degrees(s.roll)])
    return job, np.array(H[50:])


if __name__ == "__main__":
    jobs = [(m, s, v) for m in MOVES for s in (1, -1) for v in (0.6, 0.9, -0.3, -0.5)]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(fly, jobs))
    print("%-32s %5s %6s %8s %7s %7s %10s %10s" % ("policy", "blade", "cmd", "diff", "steer", "roll", "-steer*v", "-roll*v"))
    tot = {}
    for (m, s, v), H in res:
        d, st, vl, rl = H.T
        k = (np.abs(d) > 0.5) & (np.abs(st) > 1.0)
        a = (np.sign(d[k]) == -np.sign(st[k]) * np.sign(vl[k])).mean() if k.any() else np.nan
        b = (np.sign(d[k]) == -np.sign(rl[k]) * np.sign(vl[k])).mean() if k.any() else np.nan
        t = tot.setdefault(m, [0, 0, 0]); t[0] += k.sum(); t[1] += np.nansum(a * k.sum()); t[2] += np.nansum(b * k.sum())
        print("%-32s %5s %+6.1f %+8.2f %+7.1f %+7.1f %10s %10s" % (m, "R" if s > 0 else "L", v, d.mean(), st.mean(), rl.mean(),
              "-" if np.isnan(a) else "%.2f" % a, "-" if np.isnan(b) else "%.2f" % b))
    print()
    for m, (n, a, b) in tot.items():
        print("%-32s states %5d   sign(diff) = -sign(steer)*sign(v): %.2f   = -sign(roll)*sign(v): %.2f" % (m, n, a / max(n, 1), b / max(n, 1)))
