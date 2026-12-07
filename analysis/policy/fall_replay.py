"""How often the sim falls on the commands the bike was given, beside the bike.

    python analysis/policy/fall_replay.py                 # every variant below
    python analysis/policy/fall_replay.py --variants today mu0.9 --seeds 5

A check of the PLANT, not of a policy: three policies flew on the bike, so
each has a fall rate there, and a sim that stands for the bike should give
each about the same. `cmd_replay.py` stops at a policy's first fall; this
flies every stretch the bike spent engaged (`bike_state` 0), starts again
where it fell, and counts.

Each stretch's commands are replayed open loop, as cmd_replay does, the
heading re-anchored at every start. A fall on the bike: engaged -> cut with
the roll past 50 deg inside 1.5 s. In the sim: the env's own (60 deg). After
one the sim skips 1 s of commands and starts upright, as the user would.

The bike each run was flown on: no ballast (fitted 11-07), and the front
axle's drag as it was that day, 0.03 N m until it was loosened on 10-31,
0.015 after (physical-bike-tests.md, test 11). The wheel play is
`bike_params.yaml`'s for every policy, not the one it trained with: that is
the bike's since the 10-28 shim. Randomization off; a seed is the sensor
noise and the detent's phase only.

Read-only: prints a table.
"""
from __future__ import annotations

import argparse
import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import per_command as pc                                   # noqa: E402
from rsa_policies import env_for, load_general             # noqa: E402
from aow_sim.build_model import load_params                # noqa: E402
from aow_sim.control.steer import wrap_pi                  # noqa: E402

BIKE = Path(__file__).resolve().parents[2] / "traces/bike"
V4, V5, V6 = ("general_puffer_a40_v4_80M", "general_puffer_5090_v5floor_s1_80M",
              "general_puffer_5090_v6_s1_80M")
# (policy, label, axle drag N m, runs). Driving runs only, after the 10-28 shim.
SETS = [
    (V4, "v4, axle 0.03", 0.03, ["261028-232101_run_v4_80M", "261029-131450_run_v4_80M",
                                 "261031-111322_run"]),
    (V4, "v4, axle 0.015", 0.015, ["261031-115626_run"]),
    (V5, "v5 s1, axle 0.03", 0.03, ["261029-130150_run_v5_s1", "261029-130954_run_v5_s1"]),
    (V6, "v6 s1, axle 0.015", 0.015, ["261102-203829_run"]),
]
SHIPPED = [0.005, 1.0]
VARIANTS = {              # (floor mu, wheels' own contact damping)
    "today": (None, True),
    "mu0.7": (0.7, True),
    "mu0.9": (0.9, True),
    "old contacts": (None, False),
    "mu0.7 + old": (0.7, False),
    "mu0.9 + old": (0.9, False),
}


def stretches(run):
    """[(i0, i1, fell)] engaged stretches over 1 s, and the record."""
    z = np.load(BIKE / run / "capture.npz")
    t = z["t_host"] - z["t_host"][0]
    s = z["bike_state"].astype(int)
    e = np.flatnonzero(np.diff(np.r_[0, (s == 0).astype(int), 0]))
    roll = np.degrees(np.abs(z["bike_roll"]))
    out = [(a, b, b < len(s) and s[b] == 1 and roll[b:b + 150].max() > 50)
           for a, b in zip(e[::2], e[1::2]) if t[min(b, len(t) - 1)] - t[a] > 1.0]
    return out, t, z["bike_cmd_v_world"], z["bike_cmd_psi"], z["bike_psi"]


def plant(variant, axle):
    p = copy.deepcopy(load_params())
    mu, own = VARIANTS[variant]
    p["bike"]["front_wheel"]["axle_friction_nm"] = axle
    p["righting"]["module"]["ballast"]["mass"] = 0.0
    if mu is not None:
        p["sim"]["friction_sliding"] = mu
    if not own:
        for k in ("front_tire", "roller"):
            p["sim"]["contact_parts"][k]["solref"] = SHIPPED
    return p


def fly(job):
    """(variant, set index, falls, seconds engaged) for one run and seed."""
    variant, si, run, seed = job
    name, _, axle, _ = SETS[si]
    params = plant(variant, axle)
    pol = load_general(name)
    pol.wheel_play = params["wheel_play"]
    pol.odometry_encoder = "counts"
    pol.ahrs_level, pol.ahrs_tau_s, pol.ahrs_channels = "tm151_filter", 2.0, "both"
    cfg = pc._cfg_for()
    cfg = {**cfg, "env": {**cfg["env"], "max_episode_s": 1e4}}
    env = env_for(pol, params, cfg)
    scale = np.asarray(pol.bounds.to_list(), float)[:pol.act_dim]
    n_act = env.action_space.shape[0]
    st, t, cmd, cpsi, psi = stretches(run)
    falls = secs = 0
    for i0, i1, _ in st:
        tt, end = t[i0], t[i1 - 1]
        while tt < end - 0.5:
            obs, _ = env.reset(seed=10_000 + 97 * seed + falls,
                               options={"v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0,
                                        "difficulty": 1.0})
            pol.reset()
            k = int(np.searchsorted(t, tt))
            # the first start takes the bike's heading, a restart the command's
            off = env._psi - (psi[k] if k <= i0 + 1 else cpsi[k])
            R = np.array([[np.cos(off), -np.sin(off)], [np.sin(off), np.cos(off)]])
            fell = False
            while tt < end and not fell:
                k = min(int(np.searchsorted(t, tt)), i1 - 1)
                env._v_cmd_w = R @ cmd[k]
                env._psi_cmd = float(wrap_pi(cpsi[k] + off))
                obs, _r, fell, _tr, _ = env.step(
                    (np.asarray(pol.action(obs), float) / scale)[:n_act])
                tt += env.ctrl_dt
                secs += env.ctrl_dt
            falls += bool(fell)
            tt += 1.0
    return variant, si, falls, secs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--variants", nargs="+", default=list(VARIANTS), choices=list(VARIANTS))
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--jobs", type=int, default=9)
    a = ap.parse_args()
    jobs = [(v, si, run, s) for v in a.variants for si, S in enumerate(SETS)
            for run in S[3] for s in range(a.seeds)]
    tot = {}
    with ProcessPoolExecutor(a.jobs) as ex:
        for v, si, f, s in ex.map(fly, jobs):
            x = tot.setdefault((v, si), [0, 0.0])
            x[0] += f
            x[1] += s
    print(f"falls per engaged minute (falls / minutes); sim: {a.seeds} seeds of every run\n")
    print(f"  {'':18s}" + "".join(f"{S[1]:>22s}" for S in SETS))
    cells = []
    for _, _, _, runs in SETS:
        f = s = 0
        for r in runs:
            st, t, *_ = stretches(r)
            f += sum(x[2] for x in st)
            s += sum(t[b - 1] - t[a_] for a_, b, _ in st)
        cells.append(f"{f / s * 60:5.2f} ({f} / {s / 60:.1f})")
    print(f"  {'BIKE':18s}" + "".join(f"{c:>22s}" for c in cells))
    for v in a.variants:
        print(f"  {v:18s}" + "".join(
            f"{f'{f / s * 60:5.2f} ({f} / {s / 60:.1f})':>22s}"
            for f, s in (tot[(v, i)] for i in range(len(SETS)))))


if __name__ == "__main__":
    main()
