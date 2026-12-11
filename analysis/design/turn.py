"""Level 1 in a turn: can the PD hold a steady circle, and how tight?
(docs/plans/no-diff-bike.md, stage C.)

The straight-line scores reward a flat, wide tyre without limit. A turn is
where the front tyre's profile has to work: the steer cambers it (about
asin(sin rake x sin steer)), its contact moves onto the shoulder, and the
front contact runs faster than the rear (v_rear / cos ground steer).

The command is the REAR WHEEL's speed and a CURVATURE. The rear wheel is the
only thing the drive sets (its ctrl = v / r_rear, held, as in `pid_band`),
and at a fixed speed curvature and yaw rate say the same thing; curvature
maps straight onto the steer angle, which is what the tyre cares about. Here
a turn is named by its kinematic steer angle:

    ground steer  dg = atan(tan(steer) cos(rake))
    curvature     k  = tan(dg) / L                 (the rear contact's path)

and the controller is the straight-line PD about a turning operating point,

    steer = steer_ff - kp (roll - roll_ff - trim) - kd roll_rate
    roll_ff = -atan(a_com / g),  a_com = v^2 sqrt(R^2 + x_c^2) / R^2
    d trim / dt = ki (steer - steer_ff)

(a left turn, steer > 0, leans left, roll < 0). Both feedforwards ramp in
over --ramp from a straight, upright roll. The point-mass lean is short of
what the bike needs by 1-4 deg (the steer itself shifts the front's weight
and contact), and without the trim the PD settles near zero steer: the bike
balances but does not turn. The trim walks the lean target until the steer
is where it was asked to be. It must be SLOW (ki 0.1): its direct path
through kp has the wrong sign, and ki 1 with kp 30 ran away in under a
second even going straight. Nothing closes the loop on the heading or the
radius: the circle the bike settles on is read off against the kinematic one.

12-10, stock no_diff, kp 15 kd 0.1 ki 0.1: holds to 48-50 deg of steer at
0.6 m/s and 60 deg at 0.3 (R 112 mm). THE LIMIT IS CHAOTIC: 50 deg at 0.6
holds or falls (at 11.7 s) on a 1e-9 rad/s change to the start's roll rate,
so a "tightest held" at the edge is good to about one 5 deg step; at 0.3 the lean-to-steer map folds
between 5 and 45 deg, and turns in there limit-cycle (steer +-20).

THE GAINS. kp 30 kd 0.5 (the first set) holds the same turns but rings the
steer loop at 20-25 Hz through the servo's delay: roll rate sd 18.6 deg/s
going straight at 0.3, and the front tyre off the floor 30 % of the steps,
which no tyre mesh or contact stiffness changed (1024 facets: 32 %). kp 15
kd 0.1: 0.5 deg/s, the front never off. Below kp ~15 the 0.3 m/s turns
fall; 0.6 holds them at kp 5.

THE ~2.2 Hz WOBBLE in tight turns (50 deg at 0.6, 60 at 0.3; steer sd
~3.7 deg) is the closed loop, ruled out one by one (12-10): not the
tread/shoulder edge (the contact stays on the shoulder through the cycle,
and smooth 1-deg profiles wobble too); not the front bouncing (it is
unloaded on 39 % of steps at 50 deg, but a 16x softer contact stops that
and not the wobble); not sliding (friction use 0.5-0.65 mean, at the limit
on 1 % of steps); not a lean pendulum (60 g raised 60 mm leaves 2.17 Hz);
not the servo's compliance (x2 stiffer: 1.0 deg; x5 falls; x10 2.9 deg);
not the loop gain's sec^2 rise (`schedule=True`, kp and kd x cos^2 steer,
holds less). What moves its frequency: a 65 mm front wheel (2.8 / 5.7 Hz),
friction 1.0 (2.7), the trim ki 0.03 (2.7), kp 10-25 (2.0-2.5).

    python analysis/design/turn.py --v 0.6 --steers 10,30,50
    python analysis/design/turn.py --v 0.3 --steers 30,60,70 --ramp 4
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plant  # noqa: E402

G = 9.81
T_RAMP, T_RUN, T_JUDGE = 1.5, 15.0, 4.0   # T_RAMP: --ramp
FALL = np.deg2rad(25.0)          # off the feedforward lean
CLIP = np.deg2rad(100.0)


def yaw(d) -> float:
    w, x, y, z = d.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def operating_point(bike, steer):
    """(curvature [1/m], roll_ff [rad]) for a kinematic steer [rad] at v=1;
    roll_ff scales as v^2 inside the atan."""
    b = bike.params["bike"]
    L, rake = b["wheelbase"], np.deg2rad(b["rake_deg"])
    dg = np.arctan(np.tan(steer) * np.cos(rake))
    k = np.tan(dg) / L
    return k, dg


class Probe:
    """Per-step reads: the two tyres' sideways slip and the front contact's
    position across its tyre."""

    def __init__(self, m):
        self.m = m
        self.front = m.body("front_wheel").id
        self.rear = m.body("aow_hub").id
        self.fgeoms = {i for i in range(m.ngeom) if (m.geom(i).name or "").startswith("front_tire")}
        self.v6 = np.zeros(6)

    def slip(self, d, body) -> float:
        """Slip angle [deg] of the wheel centre: its sideways velocity
        (along the spin axis, made level) against its forward one."""
        mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, body, self.v6, 0)
        v = self.v6[3:]
        R = d.xmat[body].reshape(3, 3)
        axle = R[:, 1].copy()
        axle[2] = 0.0
        axle /= np.linalg.norm(axle)
        fwd = np.cross(axle, [0, 0, 1.0])
        return float(np.rad2deg(np.arctan2(v @ axle, abs(v @ fwd) + 1e-9)))

    def front_contact(self, d):
        """(axial offset of the front contact from the wheel's mid-plane [mm],
        wheel camber [deg]) or None when the front is in the air."""
        pts = [d.contact[i].pos for i in range(d.ncon)
               if d.contact[i].geom1 in self.fgeoms or d.contact[i].geom2 in self.fgeoms]
        if not pts:
            return None
        p = np.mean(pts, axis=0)
        R = d.xmat[self.front].reshape(3, 3)
        off = (p - d.xpos[self.front]) @ R[:, 1]
        camber = np.rad2deg(np.arcsin(np.clip(R[2, 1], -1, 1)))
        return 1000 * off, camber


def fly(bike, m, start, v, steer_cmd, kp, kd, ki=0.1, ramp=T_RAMP,
        record=None, after_fall=1.0, schedule=False, lean=None):
    """One steady turn. `record(t, d, ctl)`, if given, is called every
    control step with the controller's own numbers (ctl: steer command,
    lean target, trim, feedforward share s), and the run goes on for
    `after_fall` s past a fall so the fall can be watched. `schedule`: kp
    and kd scaled by cos^2 of the feedforward steer, holding the loop's gain
    as the path's response to steer (sec^2) grows. `lean` [rad, into a
    left turn]: hold that lean instead of a turn, with no steer feedforward
    and no trim, the target ramped in over `ramp` (steer_cmd is ignored).
    Past the rear's grip this is how the bike drifts: 1.2 m/s, 22 deg,
    6 s ramp (docs/plans/no-diff-bike.md, "A drift on purpose")."""
    if lean is not None:
        steer_cmd, ki = 0.0, 0.0
    d = mujoco.MjData(m)
    mujoco.mj_copyData(d, m, start)
    k1, dg = operating_point(bike, steer_cmd)
    x_c = d.subtree_com[1][0] - d.xpos[m.body("aow_hub").id][0]
    R = 1 / k1 if k1 else np.inf
    a = v * v * np.sqrt(R * R + x_c * x_c) / (R * R) if k1 else 0.0
    roll_ff = -np.sign(steer_cmd) * np.arctan(a / G)
    if lean is not None:
        roll_ff = -lean
    st = m.actuator("steer").id
    rate = bike.params["control"]["rate_hz"]
    every = max(1, int(round(1.0 / (rate * m.opt.timestep))))
    n, judge = int(T_RUN / m.opt.timestep), int((T_RUN - T_JUDGE) / m.opt.timestep)
    probe = Probe(m)
    hub = m.joint("hub_spin").dofadr[0]
    r_rear = bike.params["omni_wheel"]["outer_radius"]
    rows, last_yaw, unwrap, trim = [], yaw(d), 0.0, 0.0
    sa = m.joint("steer_joint").qposadr[0]
    dt_c = every * m.opt.timestep
    others = set()
    fell, n_end = None, n
    for i in range(n + int(after_fall / m.opt.timestep)):
        if i >= n_end:
            break
        t = i * m.opt.timestep
        s = min(1.0, t / ramp)
        s = s * s * (3 - 2 * s)
        if i % every == 0:
            # the trim: the lean target walks until the steer is where it
            # was asked to be (lean further into the turn to steer further)
            trim += ki * (d.qpos[sa] - s * steer_cmd) * dt_c
            r_ff = s * roll_ff + trim
            g = np.cos(s * steer_cmd) ** 2 if schedule else 1.0
            u = s * steer_cmd - g * (kp * (plant.roll(d) - r_ff) + kd * plant.roll_rate(d))
            d.ctrl[st] = float(np.clip(u, -CLIP, CLIP))
            if record is not None:
                record(t, d, {"cmd": d.ctrl[st], "ref": r_ff, "trim": trim, "s": s,
                              "steer_ff": s * steer_cmd})
        mujoco.mj_step(m, d)
        if fell is None and abs(plant.roll(d) - s * roll_ff - trim) > FALL:
            fell = t
            if record is None:
                break
            n_end = i + int(after_fall / m.opt.timestep)
        if fell is not None:
            continue
        if i % 20 == 0:
            others.update(x for x in plant.floor_touchers(m, d)
                          if not x.startswith(("front_tire", "rear_tire")))
        y = yaw(d)
        unwrap += (y - last_yaw + np.pi) % (2 * np.pi) - np.pi
        last_yaw = y
        if i >= judge and i % 10 == 0:
            fc = probe.front_contact(d)
            rows.append((t, unwrap, plant.roll(d), d.qpos[m.joint("steer_joint").qposadr[0]],
                         d.qvel[hub] * r_rear, probe.slip(d, probe.front),
                         probe.slip(d, probe.rear),
                         np.nan if fc is None else fc[0], np.nan if fc is None else fc[1],
                         d.qpos[0], d.qpos[1], float(np.hypot(d.qvel[0], d.qvel[1]))))
    if fell is not None:
        return {"fell": fell, "roll_ff": np.rad2deg(roll_ff)}
    a_ = np.array(rows)
    T = a_[-1, 0] - a_[0, 0]
    yaw_rate = (a_[-1, 1] - a_[0, 1]) / T
    v_rear = a_[:, 4].mean()
    off = a_[:, 7]
    return {
        "fell": None,
        "roll_ff": np.rad2deg(roll_ff), "trim": np.rad2deg(trim),
        "roll": np.rad2deg(a_[:, 2].mean()),
        "roll_sd": np.rad2deg(a_[:, 2].std()),
        "steer": np.rad2deg(a_[:, 3].mean()), "steer_sd": np.rad2deg(a_[:, 3].std()),
        "k_cmd": k1, "k": yaw_rate / v_rear if v_rear else np.nan,
        # the path's own curvature: yaw rate over the ground speed (the free
        # joint's horizontal velocity, sideways included), which a
        # sliding rear (wheel faster than the bike) makes differ from k
        "k_ground": yaw_rate / a_[:, 11].mean(),
        "v_rear": v_rear, "slip_f": a_[:, 5].mean(), "slip_r": a_[:, 6].mean(),
        "c_off": np.nanmean(off), "c_jit": np.nanstd(off),
        "c_step": np.nanmax(np.abs(np.diff(off))) if np.isfinite(off).sum() > 1 else np.nan,
        "camber": np.nanmean(a_[:, 8]), "f_air": float(np.isnan(off).mean()),
        "others": sorted(others),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bike", nargs="?", default="config/variants/no_diff.yaml")
    ap.add_argument("--v", type=float, default=0.3)
    ap.add_argument("--steers", default="10,20,30")
    ap.add_argument("--kp", type=float, default=15.0)
    ap.add_argument("--kd", type=float, default=0.1)
    ap.add_argument("--ki", type=float, default=0.1)
    ap.add_argument("--ramp", type=float, default=T_RAMP, help="s, the feedforwards ramp in over this")
    a = ap.parse_args()
    bike = plant.load_bike(a.bike)
    m = bike.model()
    start = plant.rolling(bike, m, a.v)
    print(f"{bike.label}  v_rear {a.v}  kp {a.kp}  kd {a.kd}  ki {a.ki}")
    print(f"{'steer':>6} {'R cmd':>7} {'R got':>7} {'steer got':>10} {'roll ff':>8} "
          f"{'roll got':>9} {'trim':>5} {'slip F/R':>11} {'F contact mm':>13} {'camber':>7} other")
    for s in [float(x) for x in a.steers.split(",")]:
        r = fly(bike, m, start, a.v, np.deg2rad(s), a.kp, a.kd, a.ki, a.ramp)
        if r["fell"] is not None:
            print(f"{s:6.0f}   fell at {r['fell']:.2f} s (roll ff {r['roll_ff']:.1f})")
            continue
        print(f"{s:6.0f} {1000 / r['k_cmd'] if r['k_cmd'] else np.inf:7.0f} {1000 / r['k']:7.0f} "
              f"{r['steer']:6.1f}±{r['steer_sd']:.1f} {r['roll_ff']:8.1f} "
              f"{r['roll']:5.1f}±{r['roll_sd']:.1f} {r['trim']:5.1f} {r['slip_f']:5.1f}/{r['slip_r']:4.1f} "
              f"{r['c_off']:6.1f}±{r['c_jit']:.1f} {r['camber']:7.1f} "
              f"{','.join(r['others']) or '-'}")


if __name__ == "__main__":
    main()
