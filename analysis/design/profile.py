"""Tyre profiles, drawn: the cross-section at true scale, its radius of
curvature against camber, and where the contact sits for each camber
(docs/plans/no-diff-bike.md, stage C).

A profile is `geometry.curvature_profile`'s knots, camber deg @ radius of
curvature mm, as the `front_profile` / `rear_profile` levers take them
(`plant.LEVERS`); a `?` camber is solved for the tyre's width:

    python analysis/design/profile.py "0@80/3.927@80/3.927@7" "0@80/?@7" "0@80/?@4" \
        "0@80/?@20/30@4" "0@40/?@7" "0@200/?@4" --tag front_candidates
    python analysis/design/profile.py --rear "0@200/?@7" --tag rear

(Quote the knots: zsh globs a bare `?`.)

The stock front's crown + shoulder splice is the first line above. Writes
analysis/design/plots/profile_<tag>.png and prints each profile's width and
how far the contact moves per degree of camber at 0, 5, 10, 20, 45 deg.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import plant  # noqa: E402

from aow_sim.geometry import curvature_profile  # noqa: E402

BASE = "config/variants/no_diff.yaml"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("profiles", nargs="+", help="knots, e.g. 0@80/?@7")
    ap.add_argument("--rear", action="store_true", help="the rear tyre's radius and width")
    ap.add_argument("--bike", default=BASE)
    ap.add_argument("--tag", default="front")
    a = ap.parse_args()
    lever = "rear_profile" if a.rear else "front_profile"
    part = "rear_tire" if a.rear else "front_wheel"
    rows = []
    for text in a.profiles:
        bike = plant.load_bike(f"{a.bike}:{lever}={text}")
        t = bike.params["bike"][part]
        knots = np.array(t["profile"], float)
        z, r = curvature_profile(t["radius"], knots)
        half = len(z) // 2
        zc, rc = z[half:], r[half:]                      # crown -> sidewall
        cam = np.linspace(0, 90, len(zc))                 # 1 deg steps (plus knots)
        rows.append((text, knots, t["radius"], z, r, zc))
        rho = lambda g: np.interp(g, knots[:, 0], knots[:, 1], right=knots[-1, 1])
        lever_mm = [1e3 * rho(g) * np.pi / 180 for g in (0, 5, 10, 20, 45)]
        print(f"{text:22s} width {2e3 * z.max():5.1f} mm  sidewall at r {1e3 * r[-1]:5.1f} mm  "
              f"knots {' '.join(f'{g:g}@{1e3 * p:g}' for g, p in knots)}")
        print(f"{'':22s} contact moves per deg of camber at 0/5/10/20/45: "
              + " / ".join(f"{x:.2f}" for x in lever_mm) + " mm")
    _plot(rows, a.tag, part)


def _plot(rows, tag, part):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colours = ["#1d2226", "#2a6fc9", "#d0532a", "#1f8a70", "#8a5cc2", "#c9a227"]
    fig, ax = plt.subplots(1, 3, figsize=(14, 4.4), gridspec_kw={"width_ratios": [1.1, 1, 1]})
    for k, (text, knots, R, z, r, zc) in enumerate(rows):
        c = colours[k % len(colours)]
        ax[0].plot(1e3 * z, 1e3 * (r - R), color=c, lw=1.6, label=text)
        g = np.linspace(0, 90, 901)
        rho = np.interp(g, knots[:, 0], knots[:, 1], right=knots[-1, 1])
        # a step knot draws as a vertical
        ax[1].plot(g, 1e3 * rho, color=c, lw=1.6)
        # the contact for camber g: the point whose tilt is g
        gg = np.unique(np.concatenate([np.arange(0, 90, 1.0), [90.0], knots[:, 0]]))
        ax[2].plot(gg, 1e3 * zc[:len(gg)], color=c, lw=1.6)
    ax[0].set_aspect("equal")
    ax[0].set_xlabel("across the tyre [mm]")
    ax[0].set_ylabel("below the crown [mm]")
    ax[0].set_title("cross-section (true scale)")
    ax[0].legend(fontsize=8, loc="lower center")
    ax[1].set_yscale("log")
    ax[1].set_xlabel("camber [deg]")
    ax[1].set_ylabel("radius of curvature [mm]")
    ax[1].set_title("the profile's knots: rho(camber)")
    ax[2].set_xlabel("camber [deg]")
    ax[2].set_ylabel("contact's offset from the mid-plane [mm]")
    ax[2].set_title("where the contact sits")
    for x in ax[1:]:
        x.set_xlim(0, 45)
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle(f"{part} profiles", fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"profile_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"wrote {path.relative_to(plant.REPO)}")


if __name__ == "__main__":
    main()
