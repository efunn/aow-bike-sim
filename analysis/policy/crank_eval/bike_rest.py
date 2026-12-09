"""A crank policy on the bike, from its run records (traces/bike/<stamp>_run):

  rest    engaged on a zero speed command: the differential COMMAND (bike_ctrl
          columns 0 - 1: the record's `ctrl` is drive_a, drive_b, steer) and the MEASURED drive-shaft speed difference, each
          split at 2 Hz into a slow and a fast rms; yaw rate rms and its 1-10 Hz
          peak over the longest such stretch, the command's peak and phase there
  pitch   engaged stretches with the nose more than 6 deg off its median for
          >= 0.1 s (negative = nose up, the convention the stuck-start scripts use),
          with the yaw turned and the roll during each

  python analysis/policy/crank_eval/bike_rest.py traces/bike/261209-160413_run ...

Written 2026-12-09 for the v7 rides (all four seeds shook in yaw at ~4.7 Hz at
rest with the differential on; rate3 did not). Read-only.
"""
import json
import sys
from pathlib import Path

import numpy as np
from numpy.fft import irfft, rfft, rfftfreq

D = np.degrees


def split(x):
    X = rfft(x - x.mean())
    f = rfftfreq(len(x), 0.01)
    hi = irfft(np.where(f > 2, X, 0), len(x))
    return np.sqrt(np.mean((x - hi) ** 2)), np.sqrt(np.mean(hi ** 2))


def one(d: Path):
    z = np.load(d / "capture.npz")
    M = json.loads((d / "meta.json").read_text())
    st, c = z["bike_state"], z["bike_ctrl"]
    v = np.hypot(*z["bike_cmd_v_world"].T)
    eng = st == 0
    rest = eng & (v < 1e-3)
    ids = list(z["ids"])
    role = {r: ids.index(int(k)) for k, r in M["roles"].items()}
    vel = z["raw_present_velocity"].astype(np.int64)
    vel = np.where(vel > 2 ** 31, vel - 2 ** 32, vel) * 0.229 * 2 * np.pi / 60
    dv = vel[:, role["drive_a"]] - vel[:, role["drive_b"]]
    dc = c[:, 0] - c[:, 1]                 # ctrl = (drive_a, drive_b, steer)
    name = f"{d.name} {M['policy']}" + (" --zero-diff" if M.get("zero_diff") else "")
    print(name)
    if rest.sum() > 100:
        clo, chi = split(dc[rest])
        mlo, mhi = split(dv[rest])
        e = np.flatnonzero(np.diff(np.r_[0, rest.astype(int), 0]))
        a, b = max(zip(e[::2], e[1::2]), key=lambda s: s[1] - s[0])
        yr = D(z["bike_gyro"][a:b, 2])
        f = rfftfreq(b - a, 0.01)
        band = (f > 1) & (f < 10)
        Y, C = rfft(yr - yr.mean()), rfft(dc[a:b] - dc[a:b].mean())
        k = np.argmax(np.abs(Y) * band)
        print(f"  rest {rest.sum() * .01:.0f} s: command slow {clo:.1f} / >2 Hz {chi:.1f} rad/s; "
              f"measured slow {mlo:.1f} / >2 Hz {mhi:.1f}; longest stretch {(b - a) * .01:.1f} s: "
              f"yaw rate rms {yr.std():.0f} deg/s, peak {f[k]:.1f} Hz, command peak "
              f"{f[np.argmax(np.abs(C) * band)]:.1f} Hz, phase {D(np.angle(C[k] / Y[k])):+.0f} deg")
    w, x, y, q = z["bike_quat"].T
    pitch = D(np.arcsin(np.clip(2 * (w * y - q * x), -1, 1)))
    roll, yaw_rate, t = D(z["bike_roll"]), D(z["bike_gyro"][:, 2]), z["bike_t"]
    dp = pitch - np.median(pitch[eng])
    h = eng & (np.abs(dp) > 6) & (np.abs(roll) < 40)
    e = np.flatnonzero(np.diff(np.r_[0, h.astype(int), 0]))
    ev = [(a, b) for a, b in zip(e[::2], e[1::2]) if b - a >= 10]
    print(f"  pitch: {len(ev)} stretches past 6 deg in {eng.sum() * .01:.0f} s engaged")
    for a, b in ev:
        p = dp[a:b][np.argmax(np.abs(dp[a:b]))]
        print(f"    t {t[a]:6.1f}  {(b - a) * .01:.2f} s  {p:+.1f} deg  yaw turned "
              f"{np.sum(yaw_rate[a:b]) * .01:+.0f} deg  roll {roll[a:b].mean():+.0f}")


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        one(Path(arg))
