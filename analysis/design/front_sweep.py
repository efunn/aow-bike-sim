"""The front tyre's width and profile, scored on straight lines and turns
(docs/plans/no-diff-bike.md, stage C).

Each version is the stock no_diff with its front tyre swapped: a FAMILY (a
profile shape, `plant.LEVERS`) at each WIDTH. Every version is flown through

  straight   pid_band's --fast grid: the share of (kp, kd) that balances, at
             0.3 and 0.6 m/s
  lean map   lean_map.run over lean targets 0-10 deg in 0.25 deg steps: does
             a target of 0 hold straight, and the TURN GAP: the widest range
             of steer angles with no steady turn in it. Each lean target
             settles into a steady turn at some steer; where a 0.25 deg step
             in lean takes the steer from 5 deg to 41, no steer in between
             can be held, and the gap is 36 deg. 0 = every steer reachable
  tight      turn.fly at its default gains: the tightest steer held, and the
             steer's sd (the ~2 Hz wobble) in a 60 deg turn at 0.3 m/s and a
             50 deg turn at 0.6

    python analysis/design/front_sweep.py                           # 24-50 mm, three families
    python analysis/design/front_sweep.py --widths 24,50 --families taper80

The tyre's mass stays the stock 60 g at every width (an inertia question
left out on purpose). Writes analysis/design/plots/front_sweep_<tag>.png
and prints the table.

12-10 (24-50 mm, 188 s): NOT bigger-is-better. The straight-line band
hardly moves with width (36-38 % / 44-47 % for the stock shape). The stock
shape made wider keeps its 0.3 m/s turn gap to 42 mm and loses tight turns
(60 deg held at 24 mm, 30 at 50: its 80 mm crown is still under the contact
at large steer). taper80 closes the gap with width (36 deg of jump at 24 mm,
12 at 36, 7 at 42, 9 at 50), holds 55 deg at 0.3 and 50 at 0.6, and its
wobble at 50 deg / 0.6 drops from 1.7 to 0.8 deg past 36 mm: 36-42 mm is
its best. taper40 holds 60 deg at every width but balances on a band of
20-23 % at 0.3 and will not run straight there. 0.6 m/s never held 55 deg
on any version.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import lean_map  # noqa: E402
import pid_band  # noqa: E402
import plant  # noqa: E402
import turn  # noqa: E402

BASE = "config/variants/no_diff.yaml"
FAMILIES = {
    # the stock shape at any width: 80 mm crown to a 7 mm shoulder
    "splice80": "front_crown=80,front_shoulder=7",
    # 80 mm at the crown, tapering to 4 mm at whatever camber fills the width
    "taper80": "front_profile=0@80/?@4",
    # 40 mm at the crown: half the lever, spread over twice the camber
    "taper40": "front_profile=0@40/?@4",
}
WIDTHS = [24, 30, 36, 42, 50]
LEANS = np.round(np.arange(0.0, 10.01, 0.25), 2)
TIGHT = {0.3: [10, 20, 30, 40, 45, 50, 55, 60, 65, 70, 75], 0.6: [10, 20, 30, 40, 45, 50, 55, 60]}
WOBBLE = {0.3: 60, 0.6: 50}
SPEEDS = [0.3, 0.6]

_P: dict = {}


def _plant(spec, v):
    if (spec, v) not in _P:
        b = plant.load_bike(spec)
        m = b.model()
        _P[(spec, v)] = (b, m, plant.rolling(b, m, v))
    return _P[(spec, v)]


def tight(args):
    """(held, steer sd over the last 6 s [deg]) for one turn."""
    spec, v, s = args
    b, m, st = _plant(spec, v)
    sa, _ = plant.steer_addr(m)
    x = []

    def rec(t, d, c):
        if t > turn.T_RUN - 6.0:
            x.append(d.qpos[sa])

    r = turn.fly(b, m, st, v, np.deg2rad(s), 15.0, 0.1, 0.1, record=rec, after_fall=0)
    if r["fell"] is not None:
        return False, np.nan
    return True, float(np.rad2deg(np.std(x)))


def spec_of(family, w):
    return f"{BASE}:front_w={w},{FAMILIES[family]}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--widths", default=",".join(map(str, WIDTHS)))
    ap.add_argument("--families", default=",".join(FAMILIES))
    ap.add_argument("--tag", default="width")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    widths = [float(x) for x in a.widths.split(",")]
    fams = a.families.split(",")
    specs = {(f, w): spec_of(f, w) for f in fams for w in widths}
    for k, s in specs.items():
        if plant.frame_on_floor(plant.load_bike(s)):
            raise SystemExit(f"{k}: the frame touches the floor")
    t0 = time.time()
    with ProcessPoolExecutor(a.j) as ex:
        lm_jobs = [(s, v, L) for s in specs.values() for v in SPEEDS for L in LEANS]
        lm = dict(zip(lm_jobs, ex.map(lean_map.run, lm_jobs, chunksize=4)))
        t_jobs = [(s, v, st) for s in specs.values() for v in SPEEDS for st in TIGHT[v]]
        ti = dict(zip(t_jobs, ex.map(tight, t_jobs, chunksize=2)))
    kps, kds = pid_band.KP[::2], pid_band.KD[::2]
    band = pid_band.run_grid(list(specs.values()), SPEEDS, kps, kds, a.j)
    print(f"{len(lm_jobs)} lean-map, {len(t_jobs)} turn and "
          f"{len(specs) * len(SPEEDS) * len(kps) * len(kds)} straight flights in {time.time() - t0:.0f} s")

    rows = []
    k = 0
    for (f, w), s in specs.items():
        row = {"family": f, "width": w}
        for v in SPEEDS:
            pts = [lm[(s, v, L)] for L in LEANS]
            row[f"straight_{v}"] = pts[0] is not None and abs(pts[0][0]) < 3.0
            steer = [p[0] if p is not None and p[1] < 3.0 else np.nan for p in pts]
            jumps = np.abs(np.diff(steer))
            row[f"jump_{v}"] = float(np.nanmax(jumps)) if np.isfinite(jumps).any() else np.nan
            held = [st for st in TIGHT[v] if ti[(s, v, st)][0]]
            row[f"tight_{v}"] = max(held) if held else np.nan
            row[f"wobble_{v}"] = ti[(s, v, WOBBLE[v])][1]
            r = band[k]
            row[f"pd_{v}"] = float(r["passed"].mean())
            k += 1
        rows.append(row)

    hdr = ("family", "width", "PD 0.3", "PD 0.6", "straight 0.3/0.6", "turn gap 0.3", "turn gap 0.6",
           "tightest 0.3", "tightest 0.6", "wobble 0.3/60", "wobble 0.6/50")
    print(" | ".join(hdr))
    for r in rows:
        print(f"{r['family']:9s} | {r['width']:4.0f} | {100 * r['pd_0.3']:4.0f}% | {100 * r['pd_0.6']:4.0f}% | "
              f"{'yes' if r['straight_0.3'] else 'NO':>3s}/{'yes' if r['straight_0.6'] else 'NO':3s} | "
              f"{r['jump_0.3']:5.1f} | {r['jump_0.6']:5.1f} | {r['tight_0.3']:4.0f} | {r['tight_0.6']:4.0f} | "
              f"{r['wobble_0.3']:5.1f} | {r['wobble_0.6']:5.1f}")
    _plot(rows, fams, a.tag)


def _plot(rows, fams, tag):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colours = {"splice80": "#1d2226", "taper80": "#2a6fc9", "taper40": "#d0532a"}
    panels = [("pd_{v}", "PD band [share of grid]", 100.0),
              ("jump_{v}", "turn gap: steer angles with no steady turn [deg]", 1.0),
              ("tight_{v}", "tightest steer held [deg]", 1.0),
              ("wobble_{v}", "steer sd in a tight turn [deg]", 1.0)]
    fig, axes = plt.subplots(1, 4, figsize=(16, 3.8))
    for ax, (key, title, scale) in zip(axes, panels):
        for f in fams:
            rr = [r for r in rows if r["family"] == f]
            w = [r["width"] for r in rr]
            for v, ls in zip(SPEEDS, ("-", "--")):
                ax.plot(w, [scale * r[key.format(v=v)] for r in rr], ls, marker="o", ms=3.5,
                        color=colours.get(f, "#888"), label=f"{f}, {v} m/s")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("front tyre width [mm]")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.suptitle("Front tyre width, no_diff (solid 0.3 m/s, dashed 0.6; wobble at 60 deg / 50 deg)", fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"front_sweep_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"wrote {path.relative_to(plant.REPO)}")


if __name__ == "__main__":
    main()
