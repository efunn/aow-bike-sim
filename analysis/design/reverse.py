"""Reverse and track stands: searched controllers, and what a geometry lets
them do (docs/plans/no-diff-bike.md, stage C, "Reverse").

Reversing, the steer's first push on the CoM is the wrong way: a +3 deg
steer step rolls the bike against its eventual direction for ~0.2 s at
-1.2 and -2.0 m/s and for over 0.4 s at -0.6. A PD on roll (pid_band) barely
balances it, and an LQR on `linearize`'s 8-state model, fitted over one
5 ms step, falls in under a second at every reverse speed: it cannot see
that slow wrong-way phase. So the controllers here are SEARCHED in the full
sim (a cross-entropy search: pop 30, elite 6, from a seed gain set). Steer
is unclipped (the model's steer has no limit; the servo's torque and speed
bound it). Three modes:

STRAIGHT (`--mode straight`), the rear wheel held at v < 0:
    steer = -(g . [roll, steer, v_lat (body), roll rate, yaw rate, steer rate])
searched on falls and roll RMS from +-`--kick` deg/s roll kicks, 5 s each.
The measured steer and the sideways speed are what a roll-only PD lacks.

LEAN (`--mode lean`), a reverse circle: the same six gains about a lean
target, plus a seventh, a steer feedforward per rad of lean,
    steer = g7 lean_ref - g . [roll - lean_ref, steer, v_lat, ...]
with lean_ref ramped in over 4 s; searched on holding the lean for 14 s
(roll and steer steadiness, and how close the lean got), from LEAN_G0. Asking for a
steer instead (the forward turn controller's form) only ever settled near
zero steer.

STAND (`--mode stand`), a track stand: the steer held at steer0, the drive
the balance actuator. A speed change pushes the CoM sideways by about
x_c tan(steer0) dv/dt / L, so
    v_cmd = kp roll + kd roll_rate + kx travel + kv v       (clipped +-1.2 m/s)
from a standing start (steer turned with the roll held, then let go with a
1 deg/s nudge), searched over 10 s on roll RMS and how far it travels.

A geometry can be scored by the controller found FOR it (`score`, straight
mode): the largest roll kick it survives 10 s, and the extra steer delay it
takes. Both are properties of the found controller as well as the bike, so
each line is a search; --seeds shows the spread.

12-10, no_diff_c2 (doc: "Reverse"; page: reverse_page.py). Straight: from
~0.45-0.5 m/s up (1 deg/s nudge: -0.5 held on 3 / 3 seeds, -0.45 on 1 / 4),
not -0.4. Kick score at -0.6, seeds 0/1/2: stock 8/8/8, CoM 25 mm back
16/20/20, 25 mm forward 0/0/0, rake 5 0/0/4; -1.2 balances every geometry
tried. Lean: the tightest circles held are 2.2 m at -1.2 m/s (9.8 deg lean,
4.8 deg steer) and 2.7 m at -0.9. Stand: stays up 30 s at steer0 45 (both
seeds) and 60 (one), but by CHEATING: the rear tyre hops (off the floor
on 13-19 % of control steps) and the bike creeps sideways while it is
unloaded. _cost_stand does not penalise that yet. The searches are fragile (seed, start,
even gains rounded to 3-4 figures change the result): print and paste
gains at full precision.

    python analysis/design/reverse.py                                   # straight, stock, -0.6 and -1.2
    python analysis/design/reverse.py "config/variants/no_diff_c2.yaml:com_x=-25" --seeds 0,1,2
    python analysis/design/reverse.py --speeds=-0.45,-0.5 --kick 1 --gens 25 --seeds 1,2,3
    python analysis/design/reverse.py --mode lean --speeds=-1.2,-0.9 --leans 4,6,8,12,16,20
    python analysis/design/reverse.py --mode stand --steers 45,60 --seeds 0,1
"""

from __future__ import annotations

import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant  # noqa: E402

DEFAULT_BIKES = ["config/variants/no_diff_c2.yaml"]
T, TJ = 5.0, 2.0
FALL = np.deg2rad(20)
SEARCH_KICK = np.deg2rad(8.0)
NAMES = ["roll", "steer", "v_lat", "roll_rate", "yaw_rate", "steer_rate"]
# seed gains per speed (found on no_diff_c2 at that speed, 12-10)
G0 = {-1.2: [1.391, 1.343, -2.146, 0.2249, -0.02137, -0.03523],
      -0.6: [1.863, 0.7951, -2.215, 0.5016, 0.00244, -0.04502]}
SIG = [1, 1, 2, 0.2, 0.2, 0.03]
# the lean search's seed: a 4 deg hold at -1.2 m/s (12-10). Seeded from the
# straight gains with no feedforward, the search settles on driving straight
# (lean ~0.8 deg at every lean asked) and never finds the circles.
LEAN_G0 = [2.108, 1.976, -3.256, 0.177, -0.217, -0.017, -1.155]
KICKS = [4, 8, 12, 16, 20, 25, 30, 40, 50]
DELAYS = [0, 5, 10, 15, 20, 30, 40, 60]
LEAN_RAMP, LEAN_T, LEAN_TJ, LEAN_FALL = 4.0, 14.0, 5.0, np.deg2rad(25)
STAND_T, STAND_VMAX = 10.0, 1.2
_C: dict = {}


def g0_for(v):
    """The seed gains of the nearest speed in G0."""
    return G0[min(G0, key=lambda s: abs(s - v))]


def _state(d, sa, sd):
    R = d.xmat[1].reshape(3, 3)
    vb = R.T @ d.qvel[0:3]
    return np.array([plant.roll(d), d.qpos[sa], vb[1], d.qvel[3], d.qvel[5], d.qvel[sd]])


def _plant(spec, v):
    if (spec, v) not in _C:
        b = plant.load_bike(spec)
        m = b.model()
        _C[(spec, v)] = (b, m, plant.rolling(b, m, v))
    return _C[(spec, v)]


def _every(b, m):
    return max(1, int(round(1.0 / (b.params["control"]["rate_hz"] * m.opt.timestep))))


def fly(spec, v, g, kick, t_run=T, delay_extra=0.0, lean=0.0, record=None):
    """Straight (six gains) or a lean hold (`lean` [deg, left] and seven
    gains): (fall time or None, roll RMS over the last 2 s [deg]).
    `record(t, d, ctl)` is called every control step and the run goes on
    1 s past a fall."""
    b, m, d0 = _plant(spec, v)
    d = mujoco.MjData(m)
    mujoco.mj_copyData(d, m, d0)
    st = m.actuator("steer").id
    sa, sd = plant.steer_addr(m)
    every = _every(b, m)
    g = np.asarray(g, float)
    ff = g[6] if len(g) > 6 else 0.0
    lc = -np.deg2rad(lean)
    queue = [0.0] * int(round(delay_extra / (every * m.opt.timestep)))
    d.qvel[3] += kick
    n, j = int(t_run / m.opt.timestep), int((t_run - TJ) / m.opt.timestep)
    sq = nj = 0
    fell, n_end = None, n
    for k in range(n + (int(1.0 / m.opt.timestep) if record else 0)):
        if k >= n_end:
            break
        t = k * m.opt.timestep
        s = min(1.0, t / LEAN_RAMP) if lean else 1.0
        s = s * s * (3 - 2 * s)
        if k % every == 0:
            x = _state(d, sa, sd)
            x[0] -= s * lc
            queue.append(float(ff * s * lc - g[:6] @ x))
            d.ctrl[st] = queue.pop(0)
            if record:
                record(t, d, {"cmd": d.ctrl[st], "ref": s * lc})
        mujoco.mj_step(m, d)
        r = plant.roll(d)
        if fell is None and (not np.isfinite(r) or abs(r - s * lc) > (LEAN_FALL if lean else FALL)):
            fell = t
            if not record:
                break
            n_end = k + int(1.0 / m.opt.timestep)
        if fell is None and k >= j:
            sq += r * r
            nj += 1
    if fell is not None:
        return fell, np.nan
    return None, float(np.rad2deg(np.sqrt(sq / nj)))


def stand_start(spec, steer0):
    """Standing upright, the steer servo turned to steer0 [deg] over 0.5 s
    with the roll held level, then a consistent snapshot."""
    key = (spec, "stand", steer0)
    if key not in _C:
        b = plant.load_bike(spec)
        m = b.model()
        d = plant.rolling(b, m, 0.0)
        d.ctrl[m.actuator("steer").id] = np.deg2rad(steer0)
        for _ in range(int(0.5 / m.opt.timestep)):
            mujoco.mj_step(m, d)
            w, x, y, z = d.qpos[3:7]
            pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
            yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            cy, sy, cp, sp = np.cos(yaw / 2), np.sin(yaw / 2), np.cos(pitch / 2), np.sin(pitch / 2)
            d.qpos[3:7] = (cy * cp, -sy * sp, cy * sp, sy * cp)
            d.qvel[3] = 0.0
        mujoco.mj_forward(m, d)
        _C[key] = (b, m, d)
    return _C[key]


def fly_stand(spec, steer0, g, kick, t_run=STAND_T, record=None):
    """A track stand: (fall time or None, roll RMS [deg], largest travel
    [m], speed RMS [m/s])."""
    b, m, d0 = stand_start(spec, steer0)
    d = mujoco.MjData(m)
    mujoco.mj_copyData(d, m, d0)
    r_w = b.params["omni_wheel"]["outer_radius"]
    hub = m.joint("hub_spin")
    ha, hv = hub.qposadr[0], hub.dofadr[0]
    acts = [m.actuator(nm).id for nm in ("drive_a", "drive_b")]
    every = _every(b, m)
    p0 = d.qpos[ha]
    d.qvel[3] += kick
    kp, kd, kx, kv = g
    n = int(t_run / m.opt.timestep)
    sq, travel_max, vs = 0.0, 0.0, []
    fell, n_end = None, n
    for i in range(n + (int(1.0 / m.opt.timestep) if record else 0)):
        if i >= n_end:
            break
        if i % every == 0:
            travel = (d.qpos[ha] - p0) * r_w
            v = d.qvel[hv] * r_w
            vc = float(np.clip(kp * plant.roll(d) + kd * plant.roll_rate(d) + kx * travel + kv * v,
                               -STAND_VMAX, STAND_VMAX))
            for a in acts:
                d.ctrl[a] = vc / r_w
            if fell is None:
                travel_max = max(travel_max, abs(travel))
                vs.append(v)
            if record:
                record(i * m.opt.timestep, d, {"cmd": d.ctrl[m.actuator("steer").id], "ref": 0.0,
                                               "v_cmd": vc, "travel": travel})
        mujoco.mj_step(m, d)
        ro = plant.roll(d)
        if fell is None and (not np.isfinite(ro) or abs(ro) > FALL):
            fell = i * m.opt.timestep
            if not record:
                break
            n_end = i + int(1.0 / m.opt.timestep)
        if fell is None:
            sq += ro * ro
    if fell is not None:
        return fell, np.nan, travel_max, np.nan
    vs = np.array(vs)
    return None, float(np.rad2deg(np.sqrt(sq / n))), travel_max, float(np.sqrt((vs ** 2).mean()))


# ---- costs (module level, for the process pool) ---------------------------
def _cost(a):
    spec, v, g, kick = a
    c = 0.0
    for s in (1, -1):
        t, rms = fly(spec, v, np.asarray(g), s * kick)
        c += 50 + 50 * (1 - t / T) if t is not None else min(rms, 20)
    return c


def lean_result(spec, v, lean, g, t_run=LEAN_T):
    """A lean hold judged over its last LEAN_TJ s: dict, or {'fell': t}."""
    rows = []
    b, m, _ = _plant(spec, v)
    sa, _sd = plant.steer_addr(m)
    j0 = t_run - LEAN_TJ

    def rec(t, d, ctl):
        if t >= j0:
            rows.append((yaw(d), plant.roll(d), d.qpos[sa], np.hypot(d.qvel[0], d.qvel[1]), t))

    fell, _ = fly(spec, v, g, 0.0, t_run, lean=lean, record=rec)
    if fell is not None:
        return {"fell": fell}
    a = np.array(rows)
    yw = np.unwrap(a[:, 0])
    yr = (yw[-1] - yw[0]) / (a[-1, 4] - a[0, 4])
    return {"fell": None, "R": abs(a[:, 3].mean() / yr) if yr else np.inf,
            "roll": np.rad2deg(a[:, 1].mean()), "roll_sd": np.rad2deg(a[:, 1].std()),
            "steer": np.rad2deg(a[:, 2].mean()), "steer_sd": np.rad2deg(a[:, 2].std()),
            "ground": float(a[:, 3].mean())}


def _cost_lean(a):
    spec, v, lean, g = a
    r = lean_result(spec, v, lean, g)
    if r["fell"] is not None:
        return 100 + 100 * (1 - r["fell"] / LEAN_T)
    return r["roll_sd"] + 0.2 * r["steer_sd"] + 1.0 * abs(abs(r["roll"]) - lean)


def _cost_stand(a):
    spec, steer0, g = a
    c = 0.0
    for s in (1, -1):
        t, rms, travel, _ = fly_stand(spec, steer0, np.asarray(g), s * np.deg2rad(1.0))
        c += 100 + 100 * (1 - t / STAND_T) if t is not None else rms + 2.0 * travel
    return c


def yaw(d) -> float:
    w, x, y, z = d.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def cem(fn, args, g0, sig0, ex, gens=20, lam=30, elite=6, seed=0):
    """(cost, gains): cross-entropy search; fn((*args, gains)) -> cost."""
    rng = np.random.default_rng(seed)
    mu, sig0 = np.array(g0, float), np.array(sig0, float)
    sig = sig0.copy()
    best = (np.inf, mu)
    for _ in range(gens):
        pop = mu + sig * rng.standard_normal((lam, len(mu)))
        pop[0] = mu
        if np.isfinite(best[0]):
            pop[1] = best[1]
        cs = np.array(list(ex.map(fn, [(*args, p) for p in pop])))
        o = np.argsort(cs)
        if cs[o[0]] < best[0]:
            best = (cs[o[0]], pop[o[0]].copy())
        el = pop[o[:elite]]
        mu = el.mean(0)
        sig = np.maximum(0.7 * sig + 0.3 * el.std(0), 0.02 * sig0)
    return best


def _cost_straight(a):
    spec, v, kick, g = a
    return _cost((spec, v, g, kick))


def search(spec, v, g0, ex, gens=20, lam=30, elite=6, seed=0, kick=SEARCH_KICK):
    """Straight: (cost, gains), flown from +-kick [rad/s]."""
    return cem(_cost_straight, (spec, v, kick), g0, SIG, ex, gens, lam, elite, seed)


def _survives(a):
    spec, v, g, kick, delay = a
    return all(fly(spec, v, np.asarray(g), s * np.deg2rad(kick), 10.0, delay / 1000)[0] is None
               for s in (1, -1))


def score(spec, v, g, ex):
    """(max kick [deg/s], max extra delay [ms]; -1 = not even 0)."""
    ok_k = list(ex.map(_survives, [(spec, v, g, k, 0) for k in KICKS]))
    ok_d = list(ex.map(_survives, [(spec, v, g, 8, dl) for dl in DELAYS]))
    return (max([k for k, o in zip(KICKS, ok_k) if o], default=0),
            max([dl for dl, o in zip(DELAYS, ok_d) if o], default=-1))


def _g(g):
    return "[" + ", ".join(repr(float(x)) for x in g) + "]"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bikes", nargs="*", default=DEFAULT_BIKES)
    ap.add_argument("--mode", choices=("straight", "lean", "stand"), default="straight")
    ap.add_argument("--speeds", default="-0.6,-1.2", help="m/s (straight, lean)")
    ap.add_argument("--kick", type=float, default=8.0, help="deg/s, the straight search's kick")
    ap.add_argument("--leans", default="4,6,8,12,16,20", help="deg (lean); each warm-starts the next")
    ap.add_argument("--steers", default="30,45,60,75", help="deg, steer0 (stand)")
    ap.add_argument("--seeds", default="0")
    ap.add_argument("--gens", type=int, default=20)
    ap.add_argument("-j", type=int, default=10)
    a = ap.parse_args()
    speeds = [float(x) for x in a.speeds.split(",")]
    seeds = [int(s) for s in a.seeds.split(",")]
    with ProcessPoolExecutor(a.j) as ex:
        for spec in a.bikes:
            lab = plant.load_bike(spec).label
            if a.mode == "straight":
                for v in speeds:
                    for seed in seeds:
                        c, g = search(spec, v, g0_for(v), ex, gens=a.gens, seed=seed,
                                      kick=np.deg2rad(a.kick))
                        held = [fly(spec, v, g, s * np.deg2rad(1.0), 20.0) for s in (1, -1)]
                        k, dl = score(spec, v, g, ex)
                        hold = ("held 20 s, roll %.2f" % max(h[1] for h in held)
                                if all(h[0] is None for h in held) else "falls in 20 s")
                        print(f"{lab} {v:+.2f} seed {seed}: cost {c:.2f}, {hold}, max kick {k}, "
                              f"delay {dl} ms  g {_g(g)}", flush=True)
            elif a.mode == "lean":
                for v in speeds:
                    for seed in seeds:
                        g = list(LEAN_G0)
                        for lean in (float(x) for x in a.leans.split(",")):
                            c, gb = cem(_cost_lean, (spec, v, lean), g, SIG + [0.5], ex,
                                        gens=15, seed=seed)
                            r = lean_result(spec, v, lean, gb, 20.0)
                            if r["fell"] is not None:
                                print(f"{lab} {v:+.2f} lean {lean:g} seed {seed}: falls at "
                                      f"{r['fell']:.1f} s of 20  g {_g(gb)}", flush=True)
                                continue
                            g = list(gb)
                            print(f"{lab} {v:+.2f} lean {lean:g} seed {seed}: R {1000 * r['R']:.0f} mm, "
                                  f"lean {r['roll']:.1f}, steer {r['steer']:.1f}, held 20 s  g {_g(gb)}",
                                  flush=True)
            else:
                for s0 in (float(x) for x in a.steers.split(",")):
                    for seed in seeds:
                        c, g = cem(_cost_stand, (spec, s0), np.zeros(4), [10.0, 2.0, 2.0, 1.0], ex,
                                   gens=25, seed=seed)
                        rs = [fly_stand(spec, s0, g, k * np.deg2rad(1.0), 30.0) for k in (1, -1)]
                        if any(r[0] is not None for r in rs):
                            print(f"{lab} stand {s0:g} seed {seed}: falls at "
                                  f"{min(r[0] for r in rs if r[0] is not None):.1f} s of 30  g {_g(g)}",
                                  flush=True)
                            continue
                        print(f"{lab} stand {s0:g} seed {seed}: held 30 s, roll "
                              f"{max(r[1] for r in rs):.2f}, travel {1000 * max(r[2] for r in rs):.0f} mm, "
                              f"speed rms {max(r[3] for r in rs):.3f}  g {_g(g)}", flush=True)


if __name__ == "__main__":
    main()
