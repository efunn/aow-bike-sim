"""The differential COMMAND while standing on a blade on a hold, in the sim, in the
units the bike records (bike_ctrl drive_a - drive_b, rad/s): |diff| and its std,
randomization off and on (judge2's env). The bike's side of the comparison is
bike_rest.py, on a ride's engaged zero-command stretches.

  PYTHONPATH=src python analysis/policy/crank_eval/rest_diff.py [moves...]
"""
import os, sys
import numpy as np
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
MOVES = sys.argv[1:] or ["general_rl_rate2", "general_rl_rate3", "general_puffer_5090_v7_s1_80M",
                         "general_puffer_5090_v7_s2_80M", "general_puffer_5090_v7_s4_80M"]


def go(j):
    m, side, seed, rand = j
    from judge2 import mk
    env, f = mk(m, rand, 8.)
    o, _ = env.reset(seed=seed, options={"start": "propped", "side": side, "v_cmd": (0., 0.),
                                         "psi_cmd_rel": 0., "difficulty": 1.})
    env._next_resample = 1e9
    f.reset()
    D = []
    for k in range(400):
        a = f(o)
        o, *_ = env.step(a)
        D.append(float(a[2]) * env.bounds.diff_max)
    x = np.array(D[100:])
    return j, np.abs(x).mean(), x.std()


if __name__ == "__main__":
    J = [(m, s, q, r) for m in MOVES for s in (1, -1) for q in (1, 2, 3) for r in (0, 1)]
    R = {}
    with ProcessPoolExecutor(8) as ex:
        for (m, s, q, r), a, sd in ex.map(go, J):
            R.setdefault((m, r), []).append((a, sd))
    for (m, r), v in R.items():
        print("%-32s rand %d  |diff| %5.1f rad/s  std %5.1f" % (m, r, np.mean([x[0] for x in v]),
                                                              np.mean([x[1] for x in v])))
