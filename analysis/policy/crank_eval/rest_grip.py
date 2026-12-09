"""Does a grippier roller contact make v7 shake in yaw at rest in the sim, as it
does on the bike (~4.7 Hz)? Standing on a blade, hold command, 8 s, no
randomization; MuJoCo opt.impratio (friction-to-normal impedance ratio) set after
build. Reports the differential command's std and its >2 Hz rms, and yaw rate rms
with its 1-10 Hz peak.

  PYTHONPATH=src python analysis/policy/crank_eval/rest_grip.py
"""
import os, sys
import numpy as np
from numpy.fft import rfft, irfft, rfftfreq
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
MOVES = sys.argv[1:] or ["general_rl_rate3", "general_puffer_5090_v7_s1_80M", "general_puffer_5090_v7_s2_80M"]


def go(j):
    m, side, imp = j
    from judge2 import mk
    env, f = mk(m, False, 8.)
    env.model.opt.impratio = imp
    o, _ = env.reset(seed=1, options={"start": "propped", "side": side, "v_cmd": (0., 0.),
                                      "psi_cmd_rel": 0., "difficulty": 1.})
    env._next_resample = 1e9
    f.reset()
    D, Y = [], []
    for k in range(400):
        a = f(o)
        o, *_ = env.step(a)
        D.append(float(a[2]) * env.bounds.diff_max); Y.append(np.degrees(env.data.qvel[5]))
    D, Y = np.array(D[100:]), np.array(Y[100:])
    fr = rfftfreq(len(D), 0.02)
    hi = irfft(np.where(fr > 2, rfft(D - D.mean()), 0), len(D))
    band = (fr > 1) & (fr < 10)
    return j, D.std(), np.sqrt(np.mean(hi ** 2)), Y.std(), fr[np.argmax(np.abs(rfft(Y - Y.mean())) * band)]


if __name__ == "__main__":
    J = [(m, s, i) for m in MOVES for i in (1.0, 10.0) for s in (1, -1)]
    with ProcessPoolExecutor(8) as ex:
        for (m, s, i), sd, hi, ys, fp in ex.map(go, J):
            print("%-32s impratio %4.0f blade %s | diff std %5.1f, >2 Hz %5.1f rad/s | yaw rate rms %5.1f deg/s, peak %.1f Hz" % (
                m, i, "R" if s > 0 else "L", sd, hi, ys, fp))
