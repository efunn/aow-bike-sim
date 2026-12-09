"""Does the pinned differential follow the blade the bike rides on, and is it a roll loop?

Each policy from standing on each blade, fixed forward command, 8 s, rl_general_v7.yaml
eval env, no randomization (C MuJoCo). Over the last 4 s: the blade it is on (crank
sign), mean differential action, share of steps at the rail (|a|>0.95), its std, and
its correlation with roll and roll rate.

  PYTHONPATH=src python analysis/policy/crank_eval/diff_by_side.py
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
    cfg["env"].update(crank=pol.crank, obs_prev_swing=pol.obs_prev_swing, wing_max_deg=pol.wing_max_deg)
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
        H.append([a[2], np.degrees(s.roll), np.degrees(s.roll_rate), np.degrees(env.data.qpos[env._wj])])
    H = np.array(H[200:])
    d, roll, rr, cr = H.T
    c = lambda x: np.corrcoef(d, x)[0, 1] if d.std() > 1e-3 else float("nan")
    return job, np.sign(cr.mean()), d.mean(), (np.abs(d) > 0.95).mean(), d.std(), roll.mean(), c(roll), c(rr)


if __name__ == "__main__":
    jobs = [(m, s, v) for m in MOVES for v in (0.6, 0.9) for s in (1, -1)]
    with ProcessPoolExecutor(8) as ex:
        print("%-32s %5s %5s %6s %8s %6s %6s %6s %9s" % ("policy", "cmd", "start", "blade", "diff", "@rail", "std", "roll", "corr roll / rate"))
        for (m, s, v), bl, dm, rail, sd, rl, cro, crr in ex.map(fly, jobs):
            print("%-32s %5.1f %5s %6s %+8.2f %6.2f %6.2f %+6.1f %+8.2f / %+.2f" % (
                m, v, "R" if s > 0 else "L", "R" if bl > 0 else "L", dm, rail, sd, rl, cro, crr))
