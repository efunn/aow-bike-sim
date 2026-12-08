"""How much a policy slaps the floor with its blade, standing on it, beside the bike.

    python analysis/policy/blade_slap.py general_rl_rules
    python analysis/policy/blade_slap.py general_rl_rules general_rl_offset \
        --run traces/bike/261207-151118_run --window 26 50

Standing start on each blade, no command, the sensors it trained with, the
first 3 s dropped. `offset` is how far the servo reads the blade from where it
is, deg: + reads further OUT than it is (the bike leans more), - further in
(it stands closer to the top). Per row, over both blades and the seeds:

  crank     rms crank speed [deg/s], from the angle at the policy's 50 Hz
  reverse   crank reversals over 5 deg, per second
  lean      median |roll|; `max` the worst
  over 25   share of the stands that went past 25 deg (a lift, not a stand)

The bike's row is the same from a run's record, every other 100 Hz tick; give
a `--window` where it was engaged on a blade with no command. Each policy
flies config/rl/rl_general_rules.yaml's env (--config for another), so they
share one floor. Read-only.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

CONFIG = "config/rl/rl_general_rules.yaml"
DT = 0.02


def reversals(x, h=5.0) -> int:
    """Turns of more than `h`, so encoder ripple does not count."""
    n, way, lo, hi = 0, 0, x[0], x[0]
    for a in x:
        hi, lo = max(hi, a), min(lo, a)
        if way >= 0 and hi - a > h:
            n, way, lo = n + 1, -1, a
        elif way <= 0 and a - lo > h:
            n, way, hi = n + 1, 1, a
    return n


def measure(crank, roll) -> tuple:
    """-> rms crank speed, reversals/s, median |roll|, max |roll|. Degrees."""
    crank, roll = np.asarray(crank, float), np.abs(roll)
    return (np.gradient(crank, DT).std(), reversals(crank) / (len(crank) * DT),
            np.median(roll), roll.max())


def stand(job) -> tuple:
    move, off, seed, side, config, seconds = job
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config, extract_state
    from aow_sim.eval_general import _eval_cfg
    cfg = _eval_cfg(_load_rl_config(config))
    cfg["env"]["max_episode_s"] = seconds + 1.0
    pol = load_move(move)
    # its own crank: what the action means, its scale, what it is shown of it
    cfg["env"].update(crank=pol.crank, obs_prev_swing=pol.obs_prev_swing,
                      wing_max_deg=pol.wing_max_deg)
    cfg["env"]["action_bounds"]["wing_rate_max"] = float(pol.bounds.wing_rate_max)
    env = GeneralEnv(rl_cfg=cfg, seed=0)
    scale = np.array(pol.bounds.to_list())
    pol.reset()
    obs, _ = env.reset(seed=seed, options={
        "start": "propped", "side": side, "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0,
        "difficulty": 1.0, "crank_offset_deg": (-off, off)})    # out is + either way
    crank, roll = [], []
    for _ in range(int(seconds / DT)):
        obs, _r, term, trunc, _i = env.step(np.asarray(pol.action(obs)) / scale)
        crank.append(np.degrees(env.data.qpos[env._wj]))
        roll.append(np.degrees(extract_state(env.data, env._p0).roll))
        if term or trunc:
            break
    k = int(3.0 / DT)
    return (move, off), measure(crank[k:] if len(crank) > k + 50 else crank,
                                roll[k:] if len(roll) > k + 50 else roll)


def bike(run: Path, window) -> tuple:
    z = np.load(run / "capture.npz")
    t = z["bike_t"]
    i = list(z["ids"]).index(104)
    raw = z["raw_present_position"][:, i].astype(np.uint32).astype(np.int32)
    w = (z["bike_state"] == 0) & (t > window[0]) & (t < window[1])
    return measure((raw * 360 / 4096 - 180.0)[w][::2], np.degrees(z["bike_roll"])[w][::2])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("moves", nargs="+")
    ap.add_argument("--offsets", type=float, nargs="+", default=[-4, -2, 0, 2, 4])
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--config", default=CONFIG)
    ap.add_argument("--run", type=Path, help="a traces/bike run to print beside")
    ap.add_argument("--window", type=float, nargs=2, default=(0.0, 1e9), metavar="S")
    a = ap.parse_args()
    print(f"{'':28s} offset  crank  reverse   lean   max  over 25")
    if a.run:
        c, r, lean, top = bike(a.run, a.window)
        print(f"{'BIKE ' + a.run.name:28s} {'':6s} {c:6.0f} {r:8.1f} {lean:6.1f} {top:5.0f}")
    jobs = [(m, o, s, side, a.config, a.seconds) for m in a.moves for o in a.offsets
            for s in range(1, a.seeds + 1) for side in (1, -1)]
    got: dict = {}
    with ProcessPoolExecutor(8) as ex:
        for key, row in ex.map(stand, jobs):
            got.setdefault(key, []).append(row)
    for (m, o), rows in got.items():
        x = np.array(rows)
        print(f"{m:28s} {o:+6.1f} {x[:, 0].mean():6.0f} {x[:, 1].mean():8.1f} "
              f"{x[:, 2].mean():6.1f} {x[:, 3].max():5.0f} {(x[:, 3] > 25).mean():8.2f}")


if __name__ == "__main__":
    main()
