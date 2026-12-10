"""Level 1: how wide is the band of PD gains that balances the bike?
(docs/plans/no-diff-bike.md, stage B.)

A hand-written controller, the simplest that can balance a bike: steer into
the lean,

    steer target = -(kp * roll + kd * roll_rate)      clipped to +-45 deg

the same in reverse: the path's sideways acceleration is v^2 tan(steer) / L,
whatever the sign of v, so steering into the lean catches it both ways

at the control rate (`control.rate_hz`, 200 Hz, zero-order hold), on the true
roll (no AHRS, no sensor delay; the steer servo's own 4 ms command delay
stays). The drives hold v. Nothing steers the heading, so the bike circles
slowly round its CoM offset; that is fine, the question is balance.

Every (kp, kd) on a grid is flown from a 15 deg/s roll kick for 6 s. A cell
PASSES if the lean stays under 20 deg throughout, the last 2 s hold it to
under 3 deg RMS, and the steer spends under 10 % of them on its clip. The
BAND is the passing area: the fraction of the grid, and the range of kp that
passes (kp min to kp max; inf when the grid's top still passes). A wide band is a forgiving bike (a policy, the AHRS
and the servo all have room to be off); a narrow one is not, whatever a
trained policy later manages on it.

FORWARD ONLY. In reverse this controller balances nothing on any bike (0 %
of the grid, either sign, 12-10). With the CoM x_c = 84-94 mm ahead of the
rear axle, the CoM's first sideways push from a steer comes from the yaw
acceleration, x_c v (d steer/dt) / L, which flips sign with v, before the
turn's v^2 tan(steer) / L, which does not. Reversing, the two disagree: the
plant is non-minimum phase, and a PD on roll cannot use both. The plant can
be balanced in reverse (v7 reverses on no_diff with the diff held at 0), but
not by this, so reverse is left to level 2.

Not a controller proposal. It only compares plants, so the same controller
and grid go on every bike.

    python analysis/design/pid_band.py                         # the stock no_diff
    python analysis/design/pid_band.py config/variants/no_diff.yaml:wheelbase=0.24 --tag wb240
    python analysis/design/pid_band.py ... --fast --speeds 0.3,0.6   # a sweep: 1/4 the flights

Writes analysis/design/plots/pid_band_<tag>.png and prints the band per speed.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant  # noqa: E402

DEFAULT_BIKES = ["config/variants/no_diff.yaml"]
SPEEDS = [0.3, 0.6, 0.9, 1.2]
KP = np.geomspace(0.03, 300.0, 21)                 # rad of steer per rad of roll
KD = np.array([0.0, 0.01, 0.02, 0.04, 0.07, 0.1, 0.15, 0.2, 0.3, 0.5, 0.7, 1.0])  # s
KICK = np.deg2rad(15.0)
T_RUN, T_JUDGE = 6.0, 2.0
FALL, HOLD_RMS = np.deg2rad(20.0), np.deg2rad(3.0)
CLIP = np.deg2rad(45.0)


def fly(bike: plant.Bike, model, start, v, kp, kd):
    """(passed, roll RMS over the judged window [deg], fell)."""
    d = mujoco.MjData(model)
    mujoco.mj_copyData(d, model, start)
    d.qvel[3] += KICK
    steer = model.actuator("steer").id
    rate = bike.params["control"]["rate_hz"]
    every = max(1, int(round(1.0 / (rate * model.opt.timestep))))
    n = int(T_RUN / model.opt.timestep)
    judge = int((T_RUN - T_JUDGE) / model.opt.timestep)
    sq2, clipped, nj = 0.0, 0, 0
    for k in range(n):
        if k % every == 0:
            u = -(kp * plant.roll(d) + kd * plant.roll_rate(d))
            d.ctrl[steer] = float(np.clip(u, -CLIP, CLIP))
        mujoco.mj_step(model, d)
        r = plant.roll(d)
        if abs(r) > FALL:
            return False, np.nan, True
        if k >= judge:
            sq2 += r * r
            nj += 1
            clipped += abs(d.ctrl[steer]) >= CLIP
    rms = np.sqrt(sq2 / nj)
    return bool(rms < HOLD_RMS and clipped < 0.1 * nj), float(np.rad2deg(rms)), False


_PLANTS: dict = {}


def _plant(spec, v):
    """(bike, model, rolling start) per worker, built once per bike and speed."""
    if (spec, v) not in _PLANTS:
        bike = plant.load_bike(spec)
        m = bike.model()
        _PLANTS[(spec, v)] = (bike, m, plant.rolling(bike, m, v))
    return _PLANTS[(spec, v)]


def run_cell(args):
    spec, v, kp, kd = args
    bike, m, start = _plant(spec, v)
    ok, rms, _ = fly(bike, m, start, v, kp, kd)
    return ok, rms


def run_grid(bikes, speeds, kps, kds, workers):
    """Every (bike, speed, kd, kp) is one job: all cores stay busy however
    few bikes and speeds there are."""
    cells = [(b, v, kp, kd) for b in bikes for v in speeds for kd in kds for kp in kps]
    with ProcessPoolExecutor(workers) as ex:
        res = list(ex.map(run_cell, cells, chunksize=8))
    rows, k = [], 0
    n = len(kps) * len(kds)
    for b in bikes:
        lab = plant.load_bike(b).label
        for v in speeds:
            chunk = res[k:k + n]
            k += n
            rows.append({"bike": lab, "v": v, "kp": kps, "kd": kds,
                         "passed": np.array([c[0] for c in chunk]).reshape(len(kds), len(kps)),
                         "rms": np.array([c[1] for c in chunk]).reshape(len(kds), len(kps))})
    return rows


def band(r):
    """(fraction of the grid, lowest kp that passes at any kd, highest, the
    kd with the most passing kp). The highest is inf if the grid's top
    edge still passes: the band is open above."""
    p, kp, kd = r["passed"], r["kp"], r["kd"]
    frac = p.mean()
    if not p.any():
        return frac, np.nan, np.nan, np.nan
    cols = p.any(axis=0)
    hi = np.inf if cols[-1] else kp[cols].max()
    return frac, kp[cols].min(), hi, kd[int(np.argmax(p.sum(axis=1)))]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bikes", nargs="*", default=DEFAULT_BIKES)
    ap.add_argument("--speeds", default=",".join(f"{v:g}" for v in SPEEDS))
    ap.add_argument("--tag", default="stock")
    ap.add_argument("--fast", action="store_true",
                    help="every other kp and kd: a quarter of the flights, for sweeps")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    speeds = [float(x) for x in a.speeds.split(",")]
    kps, kds = (KP[::2], KD[::2]) if a.fast else (KP, KD)
    t0 = time.time()
    rows = run_grid(a.bikes, speeds, kps, kds, a.j)

    print(f"\ngrid: kp {kps[0]:g}..{kps[-1]:g} ({len(kps)} log steps) x kd "
          f"{kds[0]:g}..{kds[-1]:g} s ({len(kds)}), "
          f"{len(a.bikes) * len(speeds) * len(kps) * len(kds)} flights in "
          f"{time.time() - t0:.0f} s")
    for b in a.bikes:
        lab = plant.load_bike(b).label
        print(f"\n{lab}")
        print(f"{'v m/s':>6} {'passing':>8} {'kp min':>7} {'kp max':>7} {'best kd':>8}")
        for r in rows:
            if r["bike"] != lab:
                continue
            frac, lo, hi, kd = band(r)
            print(f"{r['v']:>6.2f} {frac:>8.0%} {lo:>7.2f} {hi:>7.1f} {kd:>8.2f}")
    _plot(rows, a.bikes, speeds, a.tag)


def _num(k: float) -> str:
    return f"{k:.0f}" if k >= 10 else f"{k:.1f}" if k >= 1 else f"{k:.2g}"


def _plot(rows, bikes, speeds, tag):
    """One panel per bike and speed. Passing cells are coloured by how still
    they held (roll RMS over the judged 2 s, log scale, purple steadiest,
    yellow at the 3 deg pass limit); failing cells are grey."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import LogNorm
    from matplotlib.patches import Patch
    labels = [plant.load_bike(b).label for b in bikes]
    fig, axes = plt.subplots(len(labels), len(speeds), figsize=(2.6 * len(speeds),
                             2.3 * len(labels)), squeeze=False, sharex=True, sharey=True)
    cmap = plt.get_cmap("viridis").copy()
    cmap.set_bad("#d9d9d9")
    norm = LogNorm(vmin=0.05, vmax=np.rad2deg(HOLD_RMS), clip=True)
    im = None
    for i, lab in enumerate(labels):
        for j, v in enumerate(speeds):
            ax = axes[i, j]
            r = next(r for r in rows if r["bike"] == lab and r["v"] == v)
            kp, kd = r["kp"], r["kd"]
            img = np.where(r["passed"], np.maximum(r["rms"], 0.05), np.nan)
            im = ax.imshow(np.ma.masked_invalid(img), origin="lower", aspect="auto",
                           cmap=cmap, norm=norm,
                           extent=(-0.5, len(kp) - 0.5, -0.5, len(kd) - 0.5))
            frac = band(r)[0]
            ax.set_title(f"{lab}, {v:+.1f} m/s: {frac:.0%} pass", fontsize=8)
            step = max(1, len(kp) // 5)
            ax.set_xticks(range(0, len(kp), step), [_num(k) for k in kp[::step]], fontsize=7)
            ax.set_yticks(range(0, len(kd), 2), [f"{k:g}" for k in kd[::2]], fontsize=7)
            if i == len(labels) - 1:
                ax.set_xlabel("kp [rad steer / rad roll]", fontsize=8)
            if j == 0:
                ax.set_ylabel("kd [s]", fontsize=8)
    fig.suptitle("PD gains that balance the bike", fontsize=10)
    fig.tight_layout(rect=(0, 0, 0.86, 1))
    cax = fig.add_axes((0.885, 0.30, 0.013, 0.55))
    cb = fig.colorbar(im, cax=cax)
    ticks = [0.05, 0.1, 0.3, 1.0, 3.0]
    cb.set_ticks(ticks, labels=["<=0.05", "0.1", "0.3", "1", "3 (limit)"])
    cb.set_label("passes: roll RMS, last 2 s [deg]", fontsize=8)
    cb.ax.tick_params(labelsize=7)
    fig.legend(handles=[Patch(facecolor="#d9d9d9", label="fails")], loc="lower left",
               bbox_to_anchor=(0.87, 0.08), fontsize=8, frameon=False)
    out = Path(__file__).resolve().parent / "plots"
    out.mkdir(exist_ok=True)
    fig.savefig(out / f"pid_band_{tag}.png", dpi=130)
    print(f"\nwrote {out / f'pid_band_{tag}.png'}")


if __name__ == "__main__":
    main()
