"""What state drives v7's differential?

Per policy: fly a set of commands from each blade (C MuJoCo, rl_general_v7.yaml, no
randomization, 8 s each), recording every step's observation and MinGRU memory.
Then over the recorded states (after the first 1 s):

  sens   how much the diff action moves when ONE obs channel is nudged by its own
         std over the data (central difference, memory held: `peek`), mean |.|;
         what the policy READS, not what merely correlates
  corr   plain correlation of the diff action with the channel
  latch  the diff action with prev_diff (its own last command) set to 0, against
         its own: does the pin hold itself?

  PYTHONPATH=src python analysis/policy/crank_eval/diff_inputs.py [moves...]
"""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

MOVES = sys.argv[1:] or [f"general_puffer_5090_v7_s{s}_80M" for s in (1, 2, 3, 4)]
CMDS = [(0.0, 0.0), (0.3, 0.0), (0.6, 0.0), (0.9, 0.0), (-0.3, 0.0), (-0.5, 0.0),
        (0.0, 90.0), (0.0, -90.0), (0.6, 90.0), (0.6, -90.0)]


def collect(job):
    move, side, (v, dpsi) = job
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.eval_general import _eval_cfg
    raw = _load_rl_config("config/rl/rl_general_v7.yaml")
    cfg = _eval_cfg(raw)
    cfg["randomization"] = {**raw["randomization"], "enabled": False}
    cfg["env"]["max_episode_s"] = 8.0
    pol = load_move(move)
    env, sc = GeneralEnv(rl_cfg=cfg, seed=0), np.array(pol.bounds.to_list())
    o, _ = env.reset(seed=10, options={"start": "propped", "side": side, "v_cmd": (v, 0.0),
                                       "psi_cmd_rel": np.radians(dpsi), "difficulty": 1.0})
    env._next_resample = 1e9
    pol.reset()
    O, Hs, A = [], [], []
    for k in range(400):
        O.append(np.array(o, float)); Hs.append(pol.h.copy())
        a = np.asarray(pol.action(o), float) / sc
        A.append(a[2])
        o, _r, te, tr, _ = env.step(a)
        if te or tr:
            break
    return job, np.array(O[50:]), np.array(Hs[50:]), np.array(A[50:])


def analyse(move, O, Hs, A, names):
    from aow_sim.control.flick import load_move
    pol = load_move(move)
    sc = float(pol.bounds.to_list()[2])
    sd = O.std(0)
    idx = np.random.default_rng(0).choice(len(O), size=min(1500, len(O)), replace=False)

    def diff_at(o, h):
        pol.h = h.copy()
        return float(np.asarray(pol.peek(o), float)[2]) / sc

    sens = np.zeros(O.shape[1])
    for i in range(O.shape[1]):
        if sd[i] < 1e-9:
            continue
        acc = 0.0
        for j in idx:
            up, dn = O[j].copy(), O[j].copy()
            up[i] += 0.5 * sd[i]; dn[i] -= 0.5 * sd[i]
            acc += abs(diff_at(up, Hs[j]) - diff_at(dn, Hs[j]))
        sens[i] = acc / len(idx)
    corr = np.array([np.corrcoef(A, O[:, i])[0, 1] if sd[i] > 1e-9 else np.nan
                     for i in range(O.shape[1])])
    pd = names.index("prev_diff")
    latch = []
    for j in idx:
        o = O[j].copy(); o[pd] = 0.0
        latch.append((A[j], diff_at(o, Hs[j])))
    latch = np.array(latch)
    return sens, corr, latch


if __name__ == "__main__":
    import yaml
    names = yaml.safe_load(open(f"moves/{MOVES[0]}.yaml"))["obs_layout"]
    jobs = [(m, s, c) for m in MOVES for s in (1, -1) for c in CMDS]
    data = {}
    with ProcessPoolExecutor(8) as ex:
        for (m, s, c), O, Hs, A in ex.map(collect, jobs):
            data.setdefault(m, []).append((O, Hs, A))
    for m in MOVES:
        O = np.concatenate([x[0] for x in data[m]]); Hs = np.concatenate([x[1] for x in data[m]])
        A = np.concatenate([x[2] for x in data[m]])
        sens, corr, latch = analyse(m, O, Hs, A, names)
        print(f"\n{m}: {len(A)} states, |diff| mean {np.abs(A).mean():.2f}, at rail {(np.abs(A) > .95).mean():.2f}")
        for i in np.argsort(-sens)[:8]:
            print(f"    {names[i]:15s} sens {sens[i]:.3f}   corr {corr[i]:+.2f}")
        pinned = np.abs(latch[:, 0]) > 0.95
        if pinned.any():
            print(f"    latch: pinned states {pinned.sum()}, prev_diff -> 0 leaves |diff| "
                  f"{np.abs(latch[pinned, 1]).mean():.2f} (own 1.00); still >0.95 in "
                  f"{(np.abs(latch[pinned, 1]) > .95).mean():.2f}")
