"""Where can a bike sit in a steady turn? The steer it settles at for each
lean, per bike and speed (docs/plans/no-diff-bike.md, stage C).

The straight-line PD of `turn.py` with a fixed lean target and no steer
feedforward or trim:

    steer = -kp (roll - lean target) - kd roll_rate

flown 8 s from a straight, upright roll (the target ramps in over 1.5 s);
the last 3 s give the steady steer and lean, and their spread. A smooth,
monotone map is a bike whose turns can be reached by leaning further. A
JUMP is a fold: targets in a band take the bike to a different branch,
and turns there wobble between branches whatever the controller does with a
lean target (turn.py at 0.3 m/s, 10-30 deg of steer, 12-10).

Every point is a steady turn the plant really holds; a gap is where this
controller found none.

12-10. Every rake (10/20/30) and wheelbase (160/200/240) has the jump, at
~2.5 deg of lean, at every speed (0.3: from ~4 deg of steer to 34-59; 0.6:
to 3-12). Geometry only moves where the upper branch starts. The FRONT
TYRE'S PROFILE moves the jump itself: the 80 mm crown run to the sidewall
(no shoulder) keeps the gentle branch to ~4 deg of lean and 11 deg of steer
at 0.3; a round section (shoulder 12 mm, or a 12 mm crown) has no gentle
branch at all, and at 0.3 cannot go straight (lean target 0 settles at 49
deg of steer, 3.2 deg of lean).

THE JUMP IS THE EDGE OF THE TREAD (stock front: 80 mm crown to +-5.48 mm,
then a 7 mm shoulder). With `--leans 0:4:0.1`, the front contact walks out
across the crown with the lean (0 -> 5.2 mm, camber to 3.8 deg) and the jump
comes as it reaches the tread's edge: at 0.3 m/s it lands at 6.8 mm on the
shoulder, steer 5 -> 51 deg; at 0.6 it parks at 5.48 mm while the camber
climbs 4.8 -> 8.9 deg. On the crown a degree of camber moves the contact
~1.4 mm sideways; on the shoulder ~0.12 mm. Not the shoulder's 8 facets: the
same map with 65 profile points (facets of ~1.4 deg) jumps at the same lean.

SMOOTH PROFILES (`front_profile` knots, geometry.curvature_profile), all
24 mm wide (`--tag front_candidates`, 12-10): at 0.6 m/s a taper from 80 mm
to 4 mm over 12 deg, or 80 -> 20 at 6 deg -> 4 at 30, fills the map nearly
in; at 0.3 m/s none does: every 24 mm profile jumps to 43-55 deg of steer,
the upper branch the same for all (the bike's geometry, not its tyre). The
profile sets how far the gentle branch reaches: a 40 mm crown ends it at
0.3 deg of lean, a 200 mm crown holds up to 3.5 deg while steering slightly
OUT of the turn (its contact moves under the lean: it stands, rocking-chair).

    python analysis/design/lean_map.py                       # stock, rake 10/30, wheelbase 160/240
    python analysis/design/lean_map.py config/variants/no_diff.yaml config/variants/no_diff.yaml:rake=30 --tag rake
    B=config/variants/no_diff.yaml; python analysis/design/lean_map.py ${B} "${B}:front_shoulder=0" \
        "${B}:front_shoulder=0,front_crown=12" "${B}:front_shoulder=12" --speeds 0.3,0.6 --tag front_profile
    python analysis/design/lean_map.py ${B} "${B}:front_profile=0@80/?@7" "${B}:front_profile=0@80/?@4" \
        "${B}:front_profile=0@80/?@20/30@4" "${B}:front_profile=0@40/?@7" "${B}:front_profile=0@200/?@4" \
        --speeds 0.3,0.6 --leans 0:10:0.25 --tag front_candidates

Writes analysis/design/plots/lean_map_<tag>.png and prints each map.
"""

from __future__ import annotations

import argparse
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import plant  # noqa: E402
import turn  # noqa: E402

BASE = "config/variants/no_diff.yaml"
DEFAULT_BIKES = [BASE, f"{BASE}:rake=10", f"{BASE}:rake=30",
                 f"{BASE}:wheelbase=0.16", f"{BASE}:wheelbase=0.24"]
SPEEDS = [0.3, 0.45, 0.6]
LEANS = np.round(np.arange(0.0, 16.01, 0.5), 2)        # deg, to the LEFT (a left turn)
KP, KD = 15.0, 0.1
T_RAMP, T_RUN, T_JUDGE = 1.5, 8.0, 3.0
FALL = np.deg2rad(40.0)

_PLANTS: dict = {}


def _plant(spec, v):
    if (spec, v) not in _PLANTS:
        bike = plant.load_bike(spec)
        m = bike.model()
        _PLANTS[(spec, v)] = (bike, m, plant.rolling(bike, m, v))
    return _PLANTS[(spec, v)]


def run(args):
    """(steer mean, steer sd, lean mean, lean sd [deg], front contact's
    offset from the tyre's mid-plane [mm], front camber [deg]) over the last
    T_JUDGE s, or None if it fell."""
    spec, v, lean = args
    bike, m, start = _plant(spec, v)
    d = mujoco.MjData(m)
    mujoco.mj_copyData(d, m, start)
    act = m.actuator("steer").id
    sa, _ = plant.steer_addr(m)
    every = max(1, int(round(1.0 / (bike.params["control"]["rate_hz"] * m.opt.timestep))))
    target = -np.deg2rad(lean)
    st, ro, off, cam = [], [], [], []
    probe = turn.Probe(m)
    for i in range(int(T_RUN / m.opt.timestep)):
        t = i * m.opt.timestep
        s = min(1.0, t / T_RAMP)
        if i % every == 0:
            d.ctrl[act] = -KP * (plant.roll(d) - s * target) - KD * plant.roll_rate(d)
        mujoco.mj_step(m, d)
        if abs(plant.roll(d)) > FALL:
            return None
        if t > T_RUN - T_JUDGE and i % 10 == 0:
            st.append(d.qpos[sa])
            ro.append(plant.roll(d))
            fc = probe.front_contact(d)
            if fc is not None:
                off.append(fc[0])
                cam.append(fc[1])
    st, ro = np.rad2deg(st), np.rad2deg(ro)
    return (float(st.mean()), float(st.std()), float(-ro.mean()), float(ro.std()),
            float(np.mean(off)) if off else np.nan, float(np.mean(cam)) if cam else np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bikes", nargs="*", default=DEFAULT_BIKES)
    ap.add_argument("--speeds", default=",".join(f"{v:g}" for v in SPEEDS))
    ap.add_argument("--tag", default="geometry")
    ap.add_argument("--leans", help="lo:hi:step deg, instead of 0:16:0.5")
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    speeds = [float(x) for x in a.speeds.split(",")]
    bad = [b for b in a.bikes if plant.frame_on_floor(plant.load_bike(b))]
    if bad:
        raise SystemExit(f"frame on the floor (not a valid version): {bad}")
    leans = LEANS
    if a.leans:
        lo, hi, step = (float(x) for x in a.leans.split(":"))
        leans = np.round(np.arange(lo, hi + step / 2, step), 3)
    jobs = [(b, v, L) for b in a.bikes for v in speeds for L in leans]
    t0 = time.time()
    with ProcessPoolExecutor(a.j) as ex:
        res = list(ex.map(run, jobs, chunksize=4))
    print(f"{len(jobs)} flights in {time.time() - t0:.0f} s (kp {KP}, kd {KD})")
    out = {}
    for (b, v, L), r in zip(jobs, res):
        out.setdefault((b, v), []).append((L, r))
    for (b, v), rows in out.items():
        print(f"\n{plant.load_bike(b).label}  v {v}")
        print("  lean target  ->  steer (sd)   lean (sd)   F contact mm  camber")
        for L, r in rows:
            print(f"  {L:5.1f}  " + ("fell" if r is None else
                  f"{r[0]:6.1f} ({r[1]:4.1f})  {r[2]:5.1f} ({r[3]:3.1f})   {r[4]:6.2f}   {r[5]:6.1f}"))
    _plot(out, a.bikes, speeds, a.tag, leans)


def _plot(out, bikes, speeds, tag, leans):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colours = ["#1d2226", "#2a6fc9", "#6aa5f0", "#d0532a", "#f0a070", "#1f8a70"]
    fig, axes = plt.subplots(1, len(speeds), figsize=(4.4 * len(speeds), 4.2), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, v in zip(axes, speeds):
        for k, b in enumerate(bikes):
            rows = [(L, r) for L, r in out[(b, v)] if r is not None]
            if not rows:
                continue
            lean = np.array([r[2] for _, r in rows])
            steer = np.array([r[0] for _, r in rows])
            sd = np.array([r[1] for _, r in rows])
            c = colours[k % len(colours)]
            lab = plant.load_bike(b).label.replace("no_diff ", "").replace("no_diff", "stock")
            ax.plot(steer, lean, "-", color=c, lw=1.2, alpha=0.5)
            steady = sd < 3.0
            ax.plot(steer[steady], lean[steady], "o", color=c, ms=3.5, label=lab)
            ax.plot(steer[~steady], lean[~steady], "o", mfc="none", color=c, ms=5)
        ax.set_title(f"{v:g} m/s")
        ax.set_xlabel("steady steer [deg, left]")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("steady lean [deg, into the turn]")
    axes[0].legend(fontsize=8, title="filled: steady; open: steer sd > 3 deg", title_fontsize=7)
    fig.suptitle(f"Lean against steer in steady turns (PD kp {KP:g} kd {KD:g}, lean target {leans[0]:g}-{leans[-1]:g} deg)", fontsize=11)
    fig.tight_layout()
    path = HERE / "plots" / f"lean_map_{tag}.png"
    fig.savefig(path, dpi=130)
    print(f"\nwrote {path.relative_to(plant.REPO)}")


if __name__ == "__main__":
    main()
