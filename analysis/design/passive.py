"""Level 0: the bike with no controller (docs/plans/no-diff-bike.md, stage B).

GROWTH. How fast a small lean grows, lam [1/s]: the lean goes like
exp(lam t). Lower is an easier bike to balance; lam < 0 at some speed would
be a self-stable one. Measured on the full nonlinear sim, by a paired kick:
from one rolling state (drives holding v), two copies are kicked to +0.5 and
-0.5 deg/s of roll and stepped side by side; half their difference is the
response to the kick alone. lam is the slope of the log of that difference's
size (roll, steer and their rates) from 0.1 s until either copy passes 10
deg or 2 s, averaged over three starting wheel phases (4 ms apart; the
spread is printed).

THE COM IS CENTRED FOR THIS TEST (`centre_com`). no_diff's is centred in
its own params since 12-10 (0.04 mm left), but any other params file or
override may not be: at 0.7 mm (the built chassis's layout) both copies tip
over within ~0.9 s at 1.2 m/s, too short to fit a slow oscillation, and the
fit jumped 0.1-2.2 /s between wheel phases. Moving only the CoM sideways
keeps the reference upright for the whole 2 s.

The steer two ways:
  lock  the servo holding 0 (its position loop and 4 ms command delay)
  free  torque off: no loop, no back-EMF drag, the gearbox's friction only
lock minus free is what the steering geometry (rake, trail, the front
wheel) does by itself: one that turns the front into the lean lowers lam.

REJECTED, both tried 12-10:
  - A released fall, fitting log|roll|. It mostly measured the CoM offset,
    and with the steer free the front flops 20-40 deg into the lean and
    catches it, which no single exponential fits (it read 1.8 /s where this
    method reads 2.5).
  - Linearising one physics step (`mjd_transitionFD`) and taking
    eigenvalues: the classic bicycle eigenvalue plot, but the soft contacts
    switch within a step, so the same bike at the same speed read 0.2 to 7.6
    /s across 8 wheel phases 4 ms apart (no_diff, 0.6 m/s; the rollers were
    worse, up to 59). Unusable without averaging, and averaging is what the
    paired kick already does along a trajectory.

COAST. Rolling at v, roll held upright (projected each step), drives
torque-off: the distance until the speed falls below 0.05 m/s (or 10 s).
Rolling resistance in MuJoCo is contact softness plus joint friction, so
compare bikes on it; don't read it as metres.

    python analysis/design/passive.py                      # the stock no_diff
    python analysis/design/passive.py config/bike_params.yaml --tag built   # any params file
    python analysis/design/passive.py config/variants/no_diff.yaml:rake=25 --tag rake25

Writes analysis/design/plots/passive_<tag>.png and prints the tables.
"""

from __future__ import annotations

import argparse
import copy
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant  # noqa: E402

DEFAULT_BIKES = ["config/variants/no_diff.yaml"]
SPEEDS = [-0.6, -0.3, 0.15, 0.3, 0.45, 0.6, 0.75, 0.9, 1.05, 1.2]
STEERS = ("lock", "free")
KICK = np.deg2rad(0.5)          # rad/s of roll, each way
PHASES = (0.5, 0.504, 0.508)    # settle durations, i.e. starting wheel phases
STOP = np.deg2rad(10.0)


def centre_com(m) -> float:
    """Move the chassis body's own CoM sideways so the whole bike's sits on
    the wheel plane; returns the offset removed [m]. Only the CoM moves (the
    inertia stays): the same bike, balanced upright."""
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    root = m.body("chassis").id
    off = float(d.subtree_com[root][1])
    m.body_ipos[root][1] -= off * m.body_subtreemass[root] / m.body_mass[root]
    return off


def growth(bike: plant.Bike, v: float, steer: str, settle: float = 0.5) -> float:
    """lam [1/s] from one paired kick (see the module docstring)."""
    m = bike.model(free_steer=steer == "free")
    centre_com(m)
    d0 = plant.rolling(bike, m, v, duration=settle)
    sq, sv = plant.steer_addr(m)
    a, b = copy.copy(d0), copy.copy(d0)
    a.qvel[3] += KICK
    b.qvel[3] -= KICK
    t, size = [], []
    for _ in range(int(2.0 / m.opt.timestep)):
        mujoco.mj_step(m, a)
        mujoco.mj_step(m, b)
        dr = (plant.roll(a) - plant.roll(b)) / 2
        drr = (a.qvel[3] - b.qvel[3]) / 2
        ds = (a.qpos[sq] - b.qpos[sq]) / 2
        dsr = (a.qvel[sv] - b.qvel[sv]) / 2
        t.append(a.time - d0.time)
        size.append(np.sqrt(dr**2 + (drr / 10) ** 2 + ds**2 + (dsr / 10) ** 2))
        if max(abs(plant.roll(a)), abs(plant.roll(b))) > STOP:
            break
    t, size = np.array(t), np.array(size)
    w = t > 0.1
    return float(np.polyfit(t[w], np.log(size[w]), 1)[0])


def _hold_upright(d):
    """Remove roll from the chassis pose, keep yaw and pitch."""
    w, x, y, z = d.qpos[3:7]
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    cy, sy, cp, sp = np.cos(yaw / 2), np.sin(yaw / 2), np.cos(pitch / 2), np.sin(pitch / 2)
    d.qpos[3:7] = (cy * cp, -sy * sp, cy * sp, sy * cp)
    d.qvel[3] = 0.0


def coast(bike, v, t_max=10.0):
    m = bike.model(limp_drive=True)
    d = plant.rolling(bike, m, v)
    x0 = d.qpos[:2].copy()
    for _ in range(int(t_max / m.opt.timestep)):
        mujoco.mj_step(m, d)
        _hold_upright(d)
        if abs(plant.speed(d)) < 0.05:
            break
    return float(np.linalg.norm(d.qpos[:2] - x0))


def run_bike_speed(args):
    spec, v = args
    bike = plant.load_bike(spec)
    out = {"bike": bike.label, "v": v}
    for steer in STEERS:
        lams = [growth(bike, v, steer, ph) for ph in PHASES]
        out[f"lam_{steer}"] = float(np.mean(lams))
        out[f"sd_{steer}"] = float(np.ptp(lams) / 2)
    out["coast_m"] = coast(bike, v) if v > 0 else np.nan
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bikes", nargs="*", default=DEFAULT_BIKES)
    ap.add_argument("--speeds", default=",".join(f"{v:g}" for v in SPEEDS))
    ap.add_argument("--tag", default="stock")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    speeds = [float(x) for x in a.speeds.split(",")]
    jobs = [(b, v) for b in a.bikes for v in speeds]
    with ProcessPoolExecutor(a.j) as ex:
        rows = list(ex.map(run_bike_speed, jobs))

    for b in a.bikes:
        bike = plant.load_bike(b)
        print(f"\n{bike.label}: trail {bike.trail_mm:.1f} mm, "
              f"wheelbase {bike.params['bike']['wheelbase'] * 1000:.0f} mm.  "
              "lam [1/s], +- half the range over 3 wheel phases")
        print(f"{'v m/s':>6} " + " ".join(f"{s:>13}" for s in STEERS) + f" {'coast m':>8}")
        for r in rows:
            if r["bike"] != bike.label:
                continue
            cells = [f"{r[f'lam_{s}']:5.2f} +-{r[f'sd_{s}']:4.2f}" for s in STEERS]
            print(f"{r['v']:>6.2f} " + " ".join(f"{c:>13}" for c in cells)
                  + f" {r['coast_m']:>8.2f}")
    _plot(rows, a.bikes, a.tag)


def _plot(rows, bikes, tag):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = [plant.load_bike(b).label for b in bikes]
    colors = ["#2a6fdb", "#d9822b", "#3a9e5f", "#9b59b6", "#7f8c8d", "#c0392b"]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), gridspec_kw={"width_ratios": [2, 1]})
    for lab, c in zip(labels, colors):
        rr = sorted((r for r in rows if r["bike"] == lab), key=lambda r: r["v"])
        v = [r["v"] for r in rr]
        ax[0].plot(v, [r["lam_lock"] for r in rr], ":", color=c, lw=1.5)
        ax[0].plot(v, [r["lam_free"] for r in rr], "-", color=c, lw=2, marker="o",
                   ms=4, label=lab)
        fw = [r for r in rr if r["v"] > 0]
        ax[1].plot([r["v"] for r in fw], [r["coast_m"] for r in fw], "-", color=c,
                   lw=2, marker="o", ms=4)
    ax[0].set_title("lean growth rate (solid steer free, dotted locked)",
                    fontsize=10)
    ax[0].set_ylabel("growth rate lam [1/s], lower is easier")
    ax[1].set_title("coast distance, held upright", fontsize=10)
    ax[1].set_ylabel("m")
    for a_ in ax:
        a_.set_xlabel("speed [m/s]")
        a_.grid(alpha=0.25)
        a_.axhline(0, color="0.6", lw=0.8)
    ax[0].legend(fontsize=8, frameon=False)
    fig.tight_layout()
    out = Path(__file__).resolve().parent / "plots"
    out.mkdir(exist_ok=True)
    fig.savefig(out / f"passive_{tag}.png", dpi=130)
    print(f"\nwrote {out / f'passive_{tag}.png'}")


if __name__ == "__main__":
    main()
