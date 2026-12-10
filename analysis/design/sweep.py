"""Stage C: move one lever at a time from the stock no-diff bike and score
each version on levels 0 and 1 (docs/plans/no-diff-bike.md).

Every version is the stock `config/variants/no_diff.yaml` with ONE lever
moved (`plant.LEVERS`), so each column of the figure is a sensitivity: which
way the lever helps and how much. Combining winners is the next sweep's job.

Scores, all at walking pace and just above, where balance is hardest:
  pass %   level 1: the share of the PD gain grid that balances
           (`pid_band`, the --fast grid unless --full), at 0.3 and 0.6 m/s.
           Higher is a more forgiving bike.
  kp min   level 1: the least kp that balances at 0.3 m/s. Lower is better.
  lam      level 0: how fast a small lean grows [1/s] (`passive.growth`),
           steer held by its servo and torque-off, at 0.3 m/s. Lower is
           better.
  coast    level 0: metres from 0.6 m/s, drives torque-off, held upright:
           the tyres' rolling loss.

    python analysis/design/sweep.py                 # all levers, ~2 min
    python analysis/design/sweep.py --levers rake,front_r --full

A version where anything but the tyres touches the floor while rolling
upright (`plant.frame_on_floor`) is reported and not scored: the built
frame was not drawn for it.

Writes analysis/design/plots/sweep_<tag>.png and prints a table per lever.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import passive  # noqa: E402
import pid_band  # noqa: E402
import plant  # noqa: E402

BASE = "config/variants/no_diff.yaml"
# lever -> (values, the stock value, how a value is written into the spec)
SWEEP = {
    "wheelbase": ([0.16, 0.18, 0.2005, 0.23, 0.26], 0.2005, "wheelbase={}"),
    "rake": ([0, 10, 20, 30, 40], 20, "rake={}"),
    "front_r": ([35, 45, 51.25, 65, 80], 51.25, "front_r={}"),
    "front_crown": ([20, 40, 80, 200, np.inf], 80, "front_crown={}"),
    "rear_r": ([35, 45, 51.2, 65, 80], 51.2, "rear_r={}"),
    "rear_w": ([20, 26, 33, 40, 50], 33, "rear_w={}"),
    "rear_crown": ([20, 40, 80, 200, np.inf], 80, "rear_crown={}"),
    "ballast_30g_up": ([None, -10, 40, 90, 140], None, "ballast_g=30,ballast_up={}"),
}
UNITS = {"wheelbase": "m", "rake": "deg", "front_r": "mm", "front_crown": "mm",
         "rear_r": "mm", "rear_w": "mm", "rear_crown": "mm",
         "ballast_30g_up": "mm above the wing rod (none = no ballast)"}
SPEEDS = [0.3, 0.6]


def spec_of(lever, value) -> str:
    if value is None or value == SWEEP[lever][1]:
        return BASE
    return f"{BASE}:{SWEEP[lever][2].format(value)}"


def _frame_check(spec):
    return plant.frame_on_floor(plant.load_bike(spec))


def level0(spec):
    bike = plant.load_bike(spec)
    out = {}
    for steer in ("lock", "free"):
        out[steer] = float(np.mean([passive.growth(bike, 0.3, steer, ph)
                                    for ph in passive.PHASES]))
    out["coast"] = passive.coast(bike, 0.6)
    return spec, out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--levers", default=",".join(SWEEP))
    ap.add_argument("--full", action="store_true", help="the full gain grid (4x the flights)")
    ap.add_argument("--tag", default="levers")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    levers = a.levers.split(",")
    specs = sorted({spec_of(lv, v) for lv in levers for v in SWEEP[lv][0]})
    kps, kds = (pid_band.KP, pid_band.KD) if a.full else (pid_band.KP[::2], pid_band.KD[::2])

    with ProcessPoolExecutor(a.j) as ex:
        bad = {sp: f for sp, f in zip(specs, ex.map(_frame_check, specs)) if f}
    for sp, f in bad.items():
        print(f"INVALID, not scored: {plant.load_bike(sp).label}: {', '.join(f)} on the floor")
    specs = [sp for sp in specs if sp not in bad]

    t0 = time.time()
    rows = pid_band.run_grid(specs, SPEEDS, kps, kds, a.j)
    with ProcessPoolExecutor(a.j) as ex:
        l0 = dict(ex.map(level0, specs))
    print(f"{len(specs)} bikes, {len(rows) * len(kps) * len(kds)} flights, "
          f"{time.time() - t0:.0f} s")

    score = {}
    for spec in specs:
        lab = plant.load_bike(spec).label
        rr = {r["v"]: r for r in rows if r["bike"] == lab}
        score[spec] = {
            "pass03": pid_band.band(rr[0.3])[0], "pass06": pid_band.band(rr[0.6])[0],
            "kpmin": pid_band.band(rr[0.3])[1],
            "lam_lock": l0[spec]["lock"], "lam_free": l0[spec]["free"],
            "coast": l0[spec]["coast"],
            "trail": plant.load_bike(spec).trail_mm,
        }

    for lv in levers:
        print(f"\n{lv} [{UNITS[lv]}]")
        print(f"{'value':>8} {'pass 0.3':>9} {'pass 0.6':>9} {'kp min':>7} "
              f"{'lam held':>9} {'lam free':>9} {'coast m':>8} {'trail mm':>9}")
        for v in SWEEP[lv][0]:
            if spec_of(lv, v) not in score:
                print(f"{str(v):>8}   invalid: the frame touches the floor")
                continue
            s = score[spec_of(lv, v)]
            mark = " *" if v == SWEEP[lv][1] else ""
            print(f"{str(v) + mark:>8} {s['pass03']:>9.0%} {s['pass06']:>9.0%} "
                  f"{s['kpmin']:>7.2f} {s['lam_lock']:>9.2f} {s['lam_free']:>9.2f} "
                  f"{s['coast']:>8.2f} {s['trail']:>9.1f}")
    _plot(levers, score, a.tag, a.full)


def _plot(levers, score, tag, full):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    metrics = [("pass03", "pass @0.3 m/s", "#2a6fdb", "-"), ("pass06", "pass @0.6 m/s", "#2a6fdb", "--"),
               ("lam_lock", "lam held @0.3", "#d9822b", "-"), ("lam_free", "lam torque-off @0.3", "#d9822b", "--")]
    fig, axes = plt.subplots(2, len(levers), figsize=(2.5 * len(levers), 5.2),
                             squeeze=False, sharey="row")
    for j, lv in enumerate(levers):
        vals = SWEEP[lv][0]
        x = np.arange(len(vals))
        stock = vals.index(SWEEP[lv][1])
        for row, keys in ((0, metrics[:2]), (1, metrics[2:])):
            ax = axes[row, j]
            for key, lab, c, ls in keys:
                y = [score[spec_of(lv, v)][key] if spec_of(lv, v) in score else np.nan
                     for v in vals]
                y = [100 * v for v in y] if key.startswith("pass") else y
                ax.plot(x, y, ls, color=c, lw=2, marker="o", ms=4, label=lab)
            ax.axvline(stock, color="0.7", lw=6, alpha=0.4, zorder=0)
            ax.set_xticks(x, ["none" if v is None else ("flat" if v == np.inf else f"{v:g}")
                              for v in vals], fontsize=7)
            ax.grid(alpha=0.25)
            if row == 1:
                ax.set_xlabel(f"{lv} [{UNITS[lv].split(' ')[0]}]", fontsize=8)
        axes[0, j].set_title(lv, fontsize=9)
    axes[0, 0].set_ylabel("gain grid passing [%]\nhigher is better", fontsize=8)
    axes[1, 0].set_ylabel("lean growth lam [1/s]\nlower is better", fontsize=8)
    axes[0, 0].legend(fontsize=7, frameon=False)
    axes[1, 0].legend(fontsize=7, frameon=False)
    fig.suptitle("One lever at a time from the stock no-diff bike (grey band = stock)"
                 + ("" if full else "; level 1 on the --fast grid"), fontsize=10)
    fig.tight_layout()
    out = Path(__file__).resolve().parent / "plots"
    out.mkdir(exist_ok=True)
    fig.savefig(out / f"sweep_{tag}.png", dpi=130)
    print(f"\nwrote {out / f'sweep_{tag}.png'}")


if __name__ == "__main__":
    main()
