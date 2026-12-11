"""Bikes scored on straight lines and turns (docs/plans/no-diff-bike.md,
stage C): any lever against a second (`--vary` / `--by`), or a tyre's width
and profile (`--tyre front|rear|both`).

    python analysis/design/score_sweep.py --vary wheelbase=0.12,0.14,0.16,0.18,0.2005 \
        --by rake=15,20 --speeds 0.3,0.6,0.9,1.2      # plots/score_sweep_wheelbase_rake.png
    python analysis/design/score_sweep.py --vary rake=10,15,20,25,30,35 \
        --by wheelbase=0.12,0.14,0.16,0.18,0.2005      # plots/score_sweep_rake_wheelbase.png

The lever modes start from BASE, the current stage C bike; the tyre modes
from their own bases (TYRES), so the figures they made stay reproducible.

Each version is a BASE bike with one tyre swapped: a FAMILY (a profile
shape, `plant.LEVERS`) at each WIDTH. The front's base is the stock
no_diff.yaml (its front_sweep_width.png); the rear's is no_diff_c1.yaml,
which carries the front the front sweep chose. Every version is flown through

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

    python analysis/design/score_sweep.py                  # front, 24-50 mm, three families
    python analysis/design/score_sweep.py --tyre rear      # rear, 24-50 mm, four families
    python analysis/design/score_sweep.py --widths 24,50 --families taper80
    python analysis/design/score_sweep.py --tyre rear --widths 36 --crowns 80,100,120,150,200 --tag crown
    python analysis/design/score_sweep.py --tyre both --widths 36 --crowns 80,100,120,150,200 --tag crown
    python analysis/design/score_sweep.py --tyre both --knots "0@80/?@{}" \
        --values 4,6,8,12 --widths 36,42 --xlabel "corner radius [mm]" --tag corner

The tyre's mass stays 60 g at every width (an inertia question left out on
purpose). Writes analysis/design/plots/<tyre>_sweep_<tag>.png and prints the
table.

FRONT, 12-10 (24-50 mm, 188 s): NOT bigger-is-better. The straight-line band
hardly moves with width (36-38 % / 44-47 % for the stock shape). The stock
shape made wider keeps its 0.3 m/s turn gap to 42 mm and loses tight turns
(60 deg held at 24 mm, 30 at 50: its 80 mm crown is still under the contact
at large steer). taper80 closes the gap with width (36 deg of jump at 24 mm,
12 at 36, 7 at 42, 9 at 50), holds 55 deg at 0.3 and 50 at 0.6, and its
wobble at 50 deg / 0.6 drops from 1.7 to 0.8 deg past 36 mm: 36-42 mm is
its best. taper40 holds 60 deg at every width but balances on a band of
20-23 % at 0.3 and will not run straight there. 0.6 m/s never held 55 deg
on any version.

REAR, 12-10 (24-50 mm on no_diff_c1, 292 s): the crown radius is the
lever, not the width. taper200 (nearly flat) balances on 82 % / 77-79 % of
the grid at every width (the rest 27-38 % / 33-47 %), but its 0.3 m/s turn
gap is 43-54 deg and it holds nothing past 30 deg there. splice80 and
taper80 from 30 mm: gaps 8-16 deg, 55-60 deg held at 0.3. splice80 at
24 mm has the rear's own tread edge: a 36 deg gap. Every rear's gap at
0.6 m/s is ~2 deg.

CORNER, 12-10 (both tyres 0@80/?@<corner>, 4-12 mm at 36 and 42 mm,
113 s): no corner holds tighter than 60 deg at 0.3 / 50 at 0.6; at 36 mm a
softer corner eats the crown and opens the 0.3 m/s gap (13 / 15 / 34 / 41
deg at 4 / 6 / 8 / 12 mm), at 42 mm less so (10-21).

RAKE x WHEELBASE, 12-10 (no_diff_c2, 470 s): rake 15-20 at every
wheelbase (25+ opens a 26-43 deg gap at 0.3 m/s; 10 loses the tight 0.6 m/s
circles). Shorter is better to ~140 mm: the 0.6 m/s band 47 -> 56-59 %, the
tightest 0.6 m/s circle ~170 mm against ~180-210; at 120 those circles open
to 215-221 mm. The PD band carries ~2-3 points of noise.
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

TYRES = {
    "front": ("config/variants/no_diff.yaml", {
        # the stock shape at any width: 80 mm crown to a 7 mm shoulder
        "splice80": "front_crown=80,front_shoulder=7",
        # 80 mm at the crown, tapering to 4 mm at whatever camber fills the width
        "taper80": "front_profile=0@80/?@4",
        # 40 mm at the crown: half the lever, spread over twice the camber
        "taper40": "front_profile=0@40/?@4",
    }),
    "rear": ("config/variants/no_diff_c1.yaml", {
        # the rear as it is: 80 mm crown to the 7 mm shoulder (no rear_shoulder lever; the base's)
        "splice80": "rear_crown=80",
        "taper80": "rear_profile=0@80/?@4",
        "taper40": "rear_profile=0@40/?@4",
        # nearly flat: the wide-and-flat end
        "taper200": "rear_profile=0@200/?@4",
    }),
    # the same tyre at both ends: families only from --crowns
    "both": ("config/variants/no_diff_c1.yaml", {}),
}
WIDTHS = [24, 30, 36, 42, 50]
LEANS = np.round(np.arange(0.0, 10.01, 0.25), 2)
TIGHT = {0.3: [10, 20, 30, 40, 45, 50, 55, 60, 65, 70, 75], 0.6: [10, 20, 30, 40, 45, 50, 55, 60]}
WOBBLE = {0.3: 60, 0.6: 50}
SPEEDS = [0.3, 0.6]
TIGHT_OTHER = [10, 20, 30, 40, 45, 50, 55, 60]   # any other --speeds
LINES = {0.3: "-", 0.6: "--", 0.9: ":", 1.2: "-."}


def _tight(v):
    return TIGHT.get(v, TIGHT_OTHER)


def _ls(v):
    return LINES.get(v, (0, (5, 1, 1, 1)))


def _speeds_note():
    return ", ".join(f"{v:g} m/s {dict({'-': 'solid', '--': 'dashed', ':': 'dotted', '-.': 'dash-dot'}).get(_ls(v), 'other')}"
                     for v in SPEEDS)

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


def _sides(tyre):
    return ("front", "rear") if tyre == "both" else (tyre,)


CROWN_KNOTS = "0@{}/?@4"


def knots_family(tyre, template, x):
    """The profile `template` with `{}` -> x, on each side swept."""
    return ",".join(f"{t}_profile={template.format(f'{x:g}')}" for t in _sides(tyre))


def crown_family(tyre, c):
    """An 80 -> 4 style taper from a crown of `c` mm, on each side swept."""
    return knots_family(tyre, CROWN_KNOTS, c)


def spec_of(tyre, family, w, fams=None):
    base, known = TYRES[tyre]
    over = (fams or known)[family]
    widths = ",".join(f"{t}_w={w:g}" for t in _sides(tyre))
    return f"{base}:{widths},{over}"


BASE = "config/variants/no_diff_c2.yaml"


def _lever(text):
    k, _, vals = text.partition("=")
    if k not in plant.LEVERS:
        raise SystemExit(f"unknown lever {k!r} (have {', '.join(plant.LEVERS)})")
    return k, [float(x) for x in vals.split(",")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vary", default=None, help="lever=v1,v2,... on the x axis (plant.LEVERS units)")
    ap.add_argument("--by", default=None, help="lever=v1,v2,...: one line each")
    ap.add_argument("--base", default=BASE, help="the bike --vary/--by start from")
    ap.add_argument("--speeds", default=None, help="m/s, for --vary only (default 0.3,0.6)")
    ap.add_argument("--tyre", choices=list(TYRES), default="front")
    ap.add_argument("--widths", default=",".join(map(str, WIDTHS)))
    ap.add_argument("--families", default=None, help="default: every family of the tyre")
    ap.add_argument("--crowns", default=None,
                    help="mm, e.g. 80,100,120,150,200: families taper<c> (crown c -> 4 mm), "
                         "plotted against the crown")
    ap.add_argument("--knots", default=None,
                    help="a profile template with {} for the swept value, e.g. '0@80/?@{}' "
                         "(the corner's radius); with --values")
    ap.add_argument("--values", default=None, help="the values put into --knots")
    ap.add_argument("--xlabel", default=None, help="the x axis for --knots")
    ap.add_argument("--tag", default=None, help="default: width (tyre modes), <vary>_<by> (levers)")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    if a.speeds:
        if not a.vary:
            raise SystemExit("--speeds is for --vary (the tyre figures are at 0.3 and 0.6)")
        SPEEDS[:] = [float(x) for x in a.speeds.split(",")]
    if a.vary:
        xl, xs = _lever(a.vary)
        bl, bs = _lever(a.by) if a.by else (None, [None])
        specs = {(f"{bl}={b:g}" if bl else Path(a.base).stem, x):
                 f"{a.base}:{xl}={x:g}" + (f",{bl}={b:g}" if bl else "") for b in bs for x in xs}
        rows = score(specs, a.j)
        tag = a.tag or (f"{xl}_{bl}" if bl else xl)
        _plot_lever(rows, xl, xs, [k for k in dict.fromkeys(f for f, _ in specs)], a.base, tag)
        return
    a.tag = a.tag or "width"
    widths = [float(x) for x in a.widths.split(",")]
    crowns = [float(x) for x in a.crowns.split(",")] if a.crowns else None
    template, xlabel = CROWN_KNOTS, "crown radius of curvature [mm]"
    if a.knots:
        if crowns or not a.values:
            raise SystemExit("--knots takes --values, not --crowns")
        crowns = [float(x) for x in a.values.split(",")]
        template, xlabel = a.knots, a.xlabel or f"the value in {a.knots}"
    if crowns:
        name = "taper{:g}" if template == CROWN_KNOTS else "x{:g}"
        famd = {name.format(c): knots_family(a.tyre, template, c) for c in crowns}
    elif a.tyre == "both":
        raise SystemExit("--tyre both needs --crowns or --knots")
    else:
        famd = TYRES[a.tyre][1]
    fams = a.families.split(",") if a.families else list(famd)
    specs = {(f, w): spec_of(a.tyre, f, w, famd) for f in fams for w in widths}
    rows = score(specs, a.j)
    if crowns:
        _plot_crown(rows, crowns, widths, a.tyre, a.tag, template, xlabel)
    else:
        _plot(rows, fams, a.tyre, a.tag)


def radius_mm(spec, steer_deg):
    """The commanded radius of a steer angle on this bike (turn.py's
    kinematics: ground steer atan(tan d cos rake), R = L / tan(ground))."""
    if not np.isfinite(steer_deg):
        return np.nan
    b = plant.load_bike(spec).params["bike"]
    return 1000 * b["wheelbase"] / (np.tan(np.deg2rad(steer_deg)) * np.cos(np.deg2rad(b["rake_deg"])))


def score(specs, j):
    """{(label, x): spec} -> one row of scores per bike, printed as a table.
    The row's `family` is the label, its `width` the x."""
    for k, s in specs.items():
        if plant.frame_on_floor(plant.load_bike(s)):
            raise SystemExit(f"{k}: the frame touches the floor")
    t0 = time.time()
    with ProcessPoolExecutor(j) as ex:
        lm_jobs = [(s, v, L) for s in specs.values() for v in SPEEDS for L in LEANS]
        lm = dict(zip(lm_jobs, ex.map(lean_map.run, lm_jobs, chunksize=4)))
        t_jobs = [(s, v, st) for s in specs.values() for v in SPEEDS for st in _tight(v)]
        ti = dict(zip(t_jobs, ex.map(tight, t_jobs, chunksize=2)))
    kps, kds = pid_band.KP[::2], pid_band.KD[::2]
    band = pid_band.run_grid(list(specs.values()), SPEEDS, kps, kds, j)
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
            held = [st for st in _tight(v) if ti[(s, v, st)][0]]
            row[f"tight_{v}"] = max(held) if held else np.nan
            row[f"tightR_{v}"] = radius_mm(s, row[f"tight_{v}"])
            row[f"wobble_{v}"] = ti[(s, v, WOBBLE[v])][1] if v in WOBBLE else np.nan
            r = band[k]
            row[f"pd_{v}"] = float(r["passed"].mean())
            k += 1
        rows.append(row)

    if SPEEDS != [0.3, 0.6]:
        print("bike | x | " + " | ".join(f"{v:g} m/s: PD, straight, gap, tightest (R mm)" for v in SPEEDS))
        for r in rows:
            print(f"{r['family']:9s} | {r['width']:6g} | " + " | ".join(
                f"{100 * r[f'pd_{v}']:3.0f}% {'yes' if r[f'straight_{v}'] else 'NO':>3s} {r[f'jump_{v}']:5.1f} "
                f"{r[f'tight_{v}']:3.0f} ({r[f'tightR_{v}']:4.0f})" for v in SPEEDS))
        return rows
    hdr = ("bike", "x", "PD 0.3", "PD 0.6", "straight 0.3/0.6", "turn gap 0.3", "turn gap 0.6",
           "tightest 0.3", "tightest 0.6", "wobble 0.3/60", "wobble 0.6/50")
    print(" | ".join(hdr))
    for r in rows:
        print(f"{r['family']:9s} | {r['width']:6g} | {100 * r['pd_0.3']:4.0f}% | {100 * r['pd_0.6']:4.0f}% | "
              f"{'yes' if r['straight_0.3'] else 'NO':>3s}/{'yes' if r['straight_0.6'] else 'NO':3s} | "
              f"{r['jump_0.3']:5.1f} | {r['jump_0.6']:5.1f} | {r['tight_0.3']:4.0f} | {r['tight_0.6']:4.0f} | "
              f"{r['wobble_0.3']:5.1f} | {r['wobble_0.6']:5.1f}")
    return rows


PANELS = [("pd_{v}", "PD band [share of grid]", 100.0),
          ("jump_{v}", "turn gap: steer angles with no steady turn [deg]", 1.0),
          ("tight_{v}", "tightest steer held [deg]", 1.0),
          ("wobble_{v}", "steer sd in a tight turn [deg]", 1.0)]


def _plot_lever(rows, xl, xs, labels, base, tag):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 5, figsize=(20, 3.8))
    colours = ["#2a6fc9", "#d0532a", "#1d2226", "#3a9a5b", "#8a5cc2", "#b8860b"]
    panels = PANELS[:3] + [("tightR_{v}", "tightest circle held: radius [mm]", 1.0)] + PANELS[3:]
    for ax, (key, title, scale) in zip(axes, panels):
        for lab, col in zip(labels, colours):
            rr = [r for r in rows if r["family"] == lab]
            for v in SPEEDS:
                ax.plot(xs, [scale * r[key.format(v=v)] for r in rr], linestyle=_ls(v), marker="o", ms=3.5,
                        color=col, label=f"{lab}, {v} m/s")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel(f"{xl} [{plant.LEVERS[xl].split(',')[0]}]")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.suptitle(f"{Path(base).stem}: {xl}" + (f" against {labels[0].split('=')[0]}" if "=" in labels[0] else "")
                 + f" ({_speeds_note()}; wobble at 60 deg / 50 deg)", fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"score_sweep_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"wrote {path.relative_to(plant.REPO)}")


def _plot_crown(rows, crowns, widths, tyre, tag, template=CROWN_KNOTS,
                xlabel="crown radius of curvature [mm]"):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 4, figsize=(16, 3.8))
    colours = ["#2a6fc9", "#d0532a", "#1d2226", "#3a9a5b", "#8a5cc2"]
    for ax, (key, title, scale) in zip(axes, PANELS):
        for w, col in zip(widths, colours):
            rr = [r for r in rows if r["width"] == w]
            for v, ls in zip(SPEEDS, ("-", "--")):
                ax.plot(crowns, [scale * r[key.format(v=v)] for r in rr], ls, marker="o", ms=3.5,
                        color=col, label=f"{w:g} mm, {v} m/s")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel(xlabel)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    what = "both tyres (one tyre at each end)" if tyre == "both" else f"the {tyre} tyre"
    base = Path(TYRES[tyre][0]).stem
    lead = (f"Crown of {what}, tapering to 4 mm at the edge" if template == CROWN_KNOTS
            else f"Profile {template} on {what}")
    fig.suptitle(f"{lead}, {base} "
                 f"(solid 0.3 m/s, dashed 0.6; wobble at 60 deg / 50 deg)",
                 fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"{tyre}_sweep_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"wrote {path.relative_to(plant.REPO)}")


def _plot(rows, fams, tyre, tag):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colours = {"splice80": "#1d2226", "taper80": "#2a6fc9", "taper40": "#d0532a", "taper200": "#3a9a5b"}
    panels = PANELS
    fig, axes = plt.subplots(1, 4, figsize=(16, 3.8))
    for ax, (key, title, scale) in zip(axes, panels):
        for f in fams:
            rr = [r for r in rows if r["family"] == f]
            w = [r["width"] for r in rr]
            for v, ls in zip(SPEEDS, ("-", "--")):
                ax.plot(w, [scale * r[key.format(v=v)] for r in rr], ls, marker="o", ms=3.5,
                        color=colours.get(f, "#888"), label=f"{f}, {v} m/s")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel(f"{tyre} tyre width [mm]")
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    base = Path(TYRES[tyre][0]).stem
    fig.suptitle(f"{tyre.capitalize()} tyre width, {base} (solid 0.3 m/s, dashed 0.6; wobble at 60 deg / 50 deg)",
                 fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"{tyre}_sweep_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"wrote {path.relative_to(plant.REPO)}")


if __name__ == "__main__":
    main()
