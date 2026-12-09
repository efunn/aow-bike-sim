"""pool16's stuck starts (2 rests x 2 sides x 4 wheel angles), one noise seed, under
different commands from the first step: hold, a heading change of +-90 / 180, and
0.4 m/s forward or back. Up = inside 15 deg for 15 steps within 10 s.

  PYTHONPATH=src python analysis/policy/crank_eval/stuck_cmd.py <moves...>
"""
import os, sys
import numpy as np
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
D = np.degrees
CMDS = {"hold": (0.0, 0.0), "turn +90": (0.0, 90.0), "turn -90": (0.0, -90.0),
        "turn 180": (0.0, 180.0), "fwd 0.4": (0.4, 0.0), "back 0.4": (-0.4, 0.0)}


def go(j):
    m, k, cmd = j
    from judge2 import mk
    from aow_sim.control.general_env import extract_state
    env, f = mk(m, False, 12.)
    env.reset(seed=0, options={"start": "upright"})
    p = env._down_pool(); one = p["stuck"][k]; env._pool = {**p, "stuck": [one]}
    v, dpsi = CMDS[cmd]
    o, _ = env.reset(seed=7, options={"start": "stuck", "side": one[0], "v_cmd": (v, 0.),
                                      "psi_cmd_rel": np.radians(dpsi), "difficulty": 1.})
    env._next_resample = 1e9
    f.reset()
    r0 = abs(D(extract_state(env.data, env._p0).roll)); still = 0
    for n in range(500):
        o, _r, te, tr, i = env.step(f(o)); r = D(extract_state(env.data, env._p0).roll)
        still = still + 1 if abs(r) < 15 else 0
        if still == 15:
            return j, one[0], r0 > 95, n * .02
        if te or tr:
            break
    return j, one[0], r0 > 95, None


if __name__ == "__main__":
    ms = sys.argv[1:]
    J = [(m, k, c) for m in ms for k in range(16) for c in CMDS]
    R = {}
    with ProcessPoolExecutor(8) as ex:
        for (m, k, c), side, past, t in ex.map(go, J):
            R.setdefault((m, c, "past 90" if past else "nose up", "R" if side > 0 else "L"), []).append(t)
    print("up within 10 s, of 4 wheel angles each")
    hdr = [(p, s) for p in ("nose up", "past 90") for s in ("L", "R")]
    print("%-32s %-9s " % ("policy", "command") + "  ".join("%s %s" % h for h in hdr))
    for m in ms:
        for c in CMDS:
            print("%-32s %-9s " % (m, c) + "  ".join("    %d/4  " % sum(t is not None for t in R[(m, c) + h]) for h in hdr))
