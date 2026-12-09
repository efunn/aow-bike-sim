"""v7 pins the drive differential at its rail when driving. Does the GPU env (the
one it trained in) see the same physics and reward for that as C MuJoCo?

Each policy flies a fixed forward command (no resample, randomization off) in
  C:   GeneralEnv on rl_general_v7.yaml
  GPU: GpuGeneralEnv on the same config, on CPU Warp, NW worlds
once with its own actions and once with the differential (action[2]) forced to
0. Reports forward speed and mean reward over the last 4 s of 8 s.

  PYTHONPATH=src ~/miniforge3/envs/aow-sim-gpu/bin/python \
      analysis/policy/crank_eval/diff_gpu_vs_c.py
"""
import copy
import sys

import numpy as np

CONFIG = "config/rl/rl_general_v7.yaml"
MOVES = sys.argv[1:] or ["general_puffer_5090_v7_s1_80M", "general_puffer_5090_v7_s4_80M"]
V, SECS, TAIL, NW = 0.9, 8.0, 4.0, 4


def no_rand(cfg):
    cfg = copy.deepcopy(cfg)
    cfg["randomization"] = {**cfg["randomization"], "enabled": False}
    return cfg


def c_side(move, zero):
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config, extract_state
    from aow_sim.eval_general import _eval_cfg
    cfg = no_rand(_eval_cfg(_load_rl_config(CONFIG)))
    cfg["env"]["max_episode_s"] = SECS
    pol = load_move(move)
    env = GeneralEnv(rl_cfg=cfg, seed=0)
    sc = np.array(pol.bounds.to_list())
    out = []
    for side in (1, -1):
        o, _ = env.reset(seed=10, options={"start": "propped", "side": side,
                                           "v_cmd": (V, 0.0), "psi_cmd_rel": 0.0,
                                           "difficulty": 1.0})
        env._next_resample = 1e9
        pol.reset()
        R, S, A = [], [], []
        n = int(SECS / env.ctrl_dt)
        for k in range(n):
            a = np.asarray(pol.action(o), float) / sc
            if zero:
                a[2] = 0.0
            o, r, te, tr, _ = env.step(a)
            R.append(r); A.append(a[2])
            S.append(extract_state(env.data, env._p0).v_lon)
            if te or tr:
                break
        t = int(TAIL / env.ctrl_dt)
        out.append((np.mean(S[-t:]), np.mean(R[-t:]), np.mean(A[-t:]), k + 1))
    return out


def gpu_side(move, zero):
    import warp as wp
    from aow_sim.control.flick import load_move
    from aow_sim.gpu.env import GpuGeneralEnv
    wp.init()
    env = GpuGeneralEnv(CONFIG, NW, seed=0, device="cpu", cfg_override=no_rand)
    pols = [load_move(move) for _ in range(NW)]
    sc = np.array(pols[0].bounds.to_list())
    obs = env.reset().numpy()
    psi = env.psi.numpy()
    env.v_cmd_w.assign(np.stack([V * np.cos(psi), V * np.sin(psi)], 1).astype(np.float32))
    env.psi_cmd.assign(psi.astype(np.float32))
    env.next_resample.fill_(10**9)
    for p in pols:
        p.reset()
    n = int(SECS / env.cpu.ctrl_dt)
    R, S, A, alive = [], [], [], np.ones(NW, bool)
    for k in range(n):
        act = np.stack([np.asarray(p.action(o), float) / sc for p, o in zip(pols, obs)])
        if zero:
            act[:, 2] = 0.0
        o, r, te, tr = env.step(wp.array(act.astype(np.float32), device="cpu"))
        obs = o.numpy()
        alive &= ~(te.numpy().astype(bool) | tr.numpy().astype(bool))
        q = env.d.qpos.numpy(); qv = env.d.qvel.numpy()
        yaw = env.psi.numpy()
        S.append(qv[:, 0] * np.cos(yaw) + qv[:, 1] * np.sin(yaw))
        R.append(r.numpy()); A.append(act[:, 2])
    t = int(TAIL / env.cpu.ctrl_dt)
    S, R, A = (np.array(x)[-t:] for x in (S, R, A))
    return S.mean(0), R.mean(0), A.mean(0), alive


if __name__ == "__main__":
    for m in MOVES:
        for zero in (False, True):
            tag = "diff 0" if zero else "own   "
            for side, (s, r, a, k) in zip("RL", c_side(m, zero)):
                print(f"{m} C   {tag} start {side}: v_lon {s:.2f}  reward/step {r:+.3f}  diff {a:+.2f}  steps {k}")
            s, r, a, alive = gpu_side(m, zero)
            for w in range(NW):
                print(f"{m} GPU {tag} world {w}: v_lon {s[w]:.2f}  reward/step {r[w]:+.3f}  "
                      f"diff {a[w]:+.2f}  {'' if alive[w] else '(ended/reset)'}")
            sys.stdout.flush()
