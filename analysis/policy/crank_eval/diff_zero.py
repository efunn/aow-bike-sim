"""With v7's differential forced to 0: does the steer go back toward centre, and does
the heading hold? Each policy, each blade, 0.6 forward and 0.5 back, own vs diff 0
(C MuJoCo, rl_general_v7.yaml, no randomization, 8 s). Last 4 s: mean steer, mean |heading
error| to the command, yaw rate, sideways speed, blade at the end, falls.

  PYTHONPATH=src python analysis/policy/crank_eval/diff_zero.py [moves...]
"""
import sys
from concurrent.futures import ProcessPoolExecutor
import numpy as np

MOVES = sys.argv[1:] or [f"general_puffer_5090_v7_s{s}_80M" for s in (1, 2, 3, 4)]


def fly(job):
    move, side, v, zero = job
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
    H, falls = [], 0
    for k in range(400):
        a = np.asarray(pol.action(o), float) / sc
        if zero:
            a[2] = 0.0
        o, _r, te, tr, i = env.step(a)
        s = extract_state(env.data, env._p0)
        H.append([np.degrees(env.data.qpos[env._sj]), abs(i["head_err_deg"]), np.degrees(s.yaw_rate) if hasattr(s, "yaw_rate") else np.degrees(env.data.qvel[5]),
                  s.v_lat, s.v_lon, np.degrees(env.data.qpos[env._wj])])
        falls = i["falls"]
        if te or tr:
            break
    H = np.array(H[200:])
    return job, H.mean(0), np.sign(H[-1, 5]), falls


if __name__ == "__main__":
    jobs = [(m, s, v, z) for m in MOVES for s in (1, -1) for v in (0.6, -0.5) for z in (False, True)]
    with ProcessPoolExecutor(8) as ex:
        res = list(ex.map(fly, jobs))
    print("%-30s %5s %5s %6s %7s %8s %8s %7s %6s %6s %5s" % ("policy", "start", "cmd", "diff", "steer", "|head|", "yawrate", "v_lat", "v_lon", "blade", "falls"))
    for (m, s, v, z), x, bl, f in res:
        print("%-30s %5s %+5.1f %6s %+7.1f %8.1f %+8.1f %+7.2f %+6.2f %6s %5d" % (
            m.replace("general_puffer_5090_", ""), "R" if s > 0 else "L", v, "0" if z else "own",
            x[0], x[1], x[2], x[3], x[4], "R" if bl > 0 else "L", f))
