"""Drive harness: python -m aow_sim.run_drive [--view | --teleop].

Headless (default) -- the envelope report:
  1. Straight sprints (fwd/back, config accel): cruise quality, braking
     distance, cross-track, survival.
  2. Accel sweep at v_max until failure -> max clean accel/decel.
  3. Turn-rate envelope: max clean 90-degree command_heading rate per speed,
     forward and reverse, with the equivalent turn radius.
  4. U-turn swept width at 0.8 m/s (the practical sharpness number).
  5. Binary-search circle envelopes: tightest tracked circle and tightest
     stop-from-circle, both directions, at +-0.5 m/s.
  6. Fastest-circle sweep at the tightest radius (+ margin).
  7. 180-degree flip (crawl front-pivot) and two-arc flick scenarios.

--view: scripted demo (sprint, circle lap, stop, flip, flick).
--teleop (macOS: mjpython): RC-style driving. The general RL policy drives by
  default when moves/<control.general_move> exists and matches the current
  obs spec; `,` toggles down to the analytic controller, which owns the
  one-shot maneuvers instead.

  Arrows throttle and steer; 1/3 crab (general mode only); 5 stop; 2 dial;
  / re-zero; ; ' trail history; \\ camera (incl. rear-wheel);
  - / = slow motion. With --wings: 9 extends the
  righting pair, 4 retracts it, . shoves the bike over. The banner printed at
  startup is the authoritative list, and the README teleop table explains the
  modes.
  Keys avoid A-Z, [ ], `, Space, Tab, Esc and F1-F5 -- all owned by MuJoCo's
  viewer, which sees every keypress before this module does.

--general NAME picks the policy; --ui restores the viewer's side panels.
Use `python -m aow_sim.record` for a headless video of any of this.
"""

from __future__ import annotations

import argparse
import copy
import math
import time
import weakref
from pathlib import Path

import mujoco
import numpy as np
import yaml

from .build_model import (FLOOR_CONAFF, FLOOR_CONTYPE, SWING_LINKAGE_CFG, _FLOOR_ALPHA,
                          build_model, load_params, show_colliders, strip_visuals,
                          tune_lighting)
from .wheel_overlay import STRIPE_RADIUS_TELEOP, add_stripes
from .control import DriveController, run
from .control.balance import extract_state, mix
from .control.linearize import settle_upright
from .hw.ground import CURRENT_STEP as _CURRENT_STEP, RIGHTING_LEAD_DEG
from . import geometry
from .params import params_digest

UPRIGHT_LIMIT_DEG = 60.0


def _fresh(model, eq_qpos):
    data = mujoco.MjData(model)
    data.qpos[:] = eq_qpos
    a = np.deg2rad(0.5)
    data.qpos[3:7] = [np.cos(a / 2), np.sin(a / 2), 0, 0]
    mujoco.mj_forward(model, data)
    return data


class _Roll:
    def __init__(self, c):
        self.c, self.deg = c, []

    def __call__(self, dd):
        self.deg.append(np.degrees(extract_state(dd, self.c._ref_pos).roll))

    @property
    def ok(self):
        r = np.abs(self.deg)
        return bool(np.all(np.isfinite(r)) and r.max() < UPRIGHT_LIMIT_DEG)


def sprint_scenario(model, params, eq_qpos, v_target: float) -> dict:
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    c.set_speed(v_target)
    roll = _Roll(c)
    ys, vs = [], []

    def rec(dd):
        roll(dd)
        s = extract_state(dd, c._ref_pos)
        ys.append(dd.qpos[1])
        vs.append(s.v_lon)

    t_ramp = abs(v_target) / params["control"]["drive"]["accel"]
    run(model, data, c, t_ramp + 2.0, on_step=rec)
    cruise_v = float(vs[-1])          # sampled at end of cruise, pre-brake
    x_brake = data.qpos[0]
    c.command_stop()
    run(model, data, c, t_ramp + 2.5, on_step=rec)
    return {
        "v_target": v_target,
        "cruise v": round(cruise_v, 3),
        "max |roll| [deg]": round(float(np.max(np.abs(roll.deg))), 2),
        "max cross-track [m]": round(float(np.max(np.abs(ys))), 3),
        "brake+settle [m]": round(abs(float(data.qpos[0] - x_brake)), 3),
        "final v": round(float(vs[-1]), 3),
        "survived": roll.ok,
    }


def accel_sweep(model, params, eq_qpos, accels=(1.5, 2.5, 4.0, 6.0, 9.0)):
    print("\naccel sweep (0 -> v_max -> 0):")
    best = 0.0
    for a in accels:
        p = copy.deepcopy(params)
        p["control"]["drive"]["accel"] = a
        res = sprint_scenario(model, p, eq_qpos, p["control"]["drive"]["v_max"])
        ok = res["survived"] and res["max |roll| [deg]"] < 20
        print(f"  {a:4.1f} m/s^2: roll={res['max |roll| [deg]']:5.2f}  "
              f"cross={res['max cross-track [m]']:.3f}  "
              f"brake={res['brake+settle [m]']:.2f} m  {'ok' if ok else 'FAIL'}")
        if ok:
            best = a
        else:
            break
    print(f"  -> max clean accel/decel: {best:.1f} m/s^2")
    return best


def circle_ok(model, params, eq_qpos, radius, direction, v=0.5,
              stop_test=False) -> tuple[bool, float]:
    """One ramped lap on the circle; optionally command a stop mid-circle.
    Returns (success, mean radius error)."""
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    c.command_circle(data, radius, direction)
    c.set_speed(v)
    roll = _Roll(c)
    radii = []

    def rec(dd):
        roll(dd)
        radii.append(float(np.linalg.norm(dd.qpos[:2] - c._center)))

    lap_t = (abs(v) / params["control"]["drive"]["accel"]
             + 2 * np.pi * radius / abs(v))
    run(model, data, c, lap_t, on_step=rec)
    tail = np.array(radii[len(radii) // 3:])
    err = float(np.mean(np.abs(tail - radius)))
    ok = roll.ok and err < max(0.10 * radius, 0.03)
    if ok and stop_test:
        c.command_stop()
        roll2 = _Roll(c)
        run(model, data, c,
            abs(v) / params["control"]["drive"]["accel"] + 3.0,
            on_step=roll2)
        ok = roll2.ok and abs(roll2.deg[-1]) < 5.0
    return ok, err


def tightest_search(model, params, eq_qpos, direction, stop_test=False,
                    lo=0.2, hi=1.0, tol=0.02, v=0.5) -> float:
    """Binary search the smallest radius that succeeds (assumes monotone)."""
    ok, _ = circle_ok(model, params, eq_qpos, hi, direction, v=v,
                      stop_test=stop_test)
    if not ok:
        return float("nan")
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        ok, _ = circle_ok(model, params, eq_qpos, mid, direction, v=v,
                          stop_test=stop_test)
        if ok:
            hi = mid
        else:
            lo = mid
    return hi


def turn_ok(model, params, eq_qpos, v, rate, delta_deg=90.0) -> bool:
    """command_heading turn at a forced slew rate: upright + tracks."""
    p = copy.deepcopy(params)
    p["control"]["drive"]["yaw_slew_sharp"] = rate
    p["control"]["drive"]["turn_rate_margin"] = 10.0   # cap = rate, not margin
    data = _fresh(model, eq_qpos)
    c = DriveController(p, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    c.set_speed(v)
    run(model, data, c, 2.0)
    psi0 = c._psi
    c.command_heading(data, np.deg2rad(delta_deg))
    roll = _Roll(c)
    run(model, data, c, np.deg2rad(abs(delta_deg)) / rate + 3.0, on_step=roll)
    err = abs(np.degrees(c._psi - psi0) - delta_deg)
    return roll.ok and err < 10.0


def turn_rate_envelope(model, params, eq_qpos,
                       speeds=(0.4, 0.8, 1.2, -0.4, -0.6, -1.0, -1.2)):
    """Binary-search the max clean 90-degree turn rate per speed."""
    print("\nturn-rate envelope (90-degree command_heading, tol 0.1 rad/s):")
    for v in speeds:
        lo, hi = 0.3, 4.0
        if not turn_ok(model, params, eq_qpos, v, lo):
            print(f"  v={v:+.1f}: < {lo} rad/s (FAIL at floor)")
            continue
        while hi - lo > 0.1:
            mid = 0.5 * (lo + hi)
            if turn_ok(model, params, eq_qpos, v, mid):
                lo = mid
            else:
                hi = mid
        r_turn = abs(v) / lo
        print(f"  v={v:+.1f}: max rate {lo:.2f} rad/s  (turn radius ~{r_turn:.2f} m)")


def uturn_width(model, params, eq_qpos, v=0.8) -> float:
    """180-degree turn at speed: swept lateral width (practical sharpness)."""
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    c.set_speed(v)
    run(model, data, c, 2.0)
    c.command_heading(data, np.deg2rad(180))
    roll = _Roll(c)
    ys = []

    def rec(dd):
        roll(dd)
        ys.append(dd.qpos[1])

    run(model, data, c, 6.0, on_step=rec)
    return float(np.ptp(ys)) if roll.ok else float("nan")


def flip_scenario(model, params, eq_qpos, direction=1) -> dict:
    """180-degree swap-ends flip from standstill. Reports upright, final yaw
    error, the peak and final center excursion (in wheelbases), and settle."""
    L = params["bike"]["wheelbase"]
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    psi0 = c._psi
    T = c.command_flip(data, direction)
    C0 = c._flip_center.copy()
    roll = _Roll(c)
    devs = []

    def rec(dd):
        roll(dd)
        cc, ss = np.cos(c._psi), np.sin(c._psi)
        devs.append(float(np.linalg.norm(
            dd.qpos[:2] + (L / 2) * np.array([cc, ss]) - C0)))

    run(model, data, c, T + 5.0, on_step=rec)
    tail = np.abs(roll.deg)[-int(0.5 / model.opt.timestep):]  # roll.deg already in deg
    return {
        "direction": direction,
        "duration [s]": round(T, 2),
        "yaw err [deg]": round(np.degrees(c._psi - psi0) - 180 * np.sign(direction), 1),
        "peak excursion [L]": round(max(devs) / L, 2),
        "final excursion [L]": round(devs[-1] / L, 2),
        "max |roll| [deg]": round(float(np.max(np.abs(roll.deg))), 2),
        "settled RMS [deg]": round(float(np.sqrt(np.mean(tail**2))), 2),
        "survived": roll.ok,
    }


def flick_scenario(model, params, eq_qpos, direction=1, name="flick") -> dict:
    """Optimized two-arc 180 flick from standstill. Reports upright, final yaw,
    the side-to-side lateral envelope (the bounded axis; x is free), x-shift,
    and settle. Requires moves/<name>.yaml (run optimize_flick.py first)."""
    L = params["bike"]["wheelbase"]
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    run(model, data, c, 1.0)
    psi0 = c._psi
    p0 = data.qpos[:2].copy()
    yaw0 = psi0
    T = c.command_flick(data, direction, name=name)
    roll = _Roll(c)
    lats = []

    def rec(dd):
        roll(dd)
        d = dd.qpos[:2] - p0
        lats.append(abs(-np.sin(yaw0) * d[0] + np.cos(yaw0) * d[1]))

    run(model, data, c, T + 4.0, on_step=rec)
    d = data.qpos[:2] - p0
    x_shift = float(np.cos(yaw0) * d[0] + np.sin(yaw0) * d[1])
    tail = np.abs(roll.deg)[-int(0.5 / model.opt.timestep):]
    return {
        "move": name,
        "direction": direction,
        "duration [s]": round(T, 2),
        "yaw err [deg]": round(np.degrees(c._psi - psi0) - 180 * np.sign(direction), 1),
        "lateral env [L]": round(max(lats) / L, 2),
        "x shift [L]": round(x_shift / L, 2),
        "max |roll| [deg]": round(float(np.max(np.abs(roll.deg))), 2),
        "settled RMS [deg]": round(float(np.sqrt(np.mean(tail**2))), 2),
        "survived": roll.ok,
    }


def fastest_circle(model, params, eq_qpos, radius,
                   vs=(0.5, 0.75, 1.0, 1.2)) -> float:
    best = 0.0
    for v in vs:
        ok, _ = circle_ok(model, params, eq_qpos, radius, +1, v=v)
        if ok:
            best = v
        else:
            break
    return best


def _ahrs_tau(text: str) -> float:
    """A strictly positive correlation time.

    tau = 0 is the white-noise limit in prose but a ZeroDivisionError in
    `_gm_step`, which computes exp(-dt/tau) in plain floats. Reject it here
    with the workaround rather than special-casing the shared error model.
    """
    tau = float(text)
    if tau <= 0.0:
        raise argparse.ArgumentTypeError(
            f"--ahrs-tau must be > 0, got {tau:g}. For the white-noise limit "
            f"pass something far below the 0.02 s control step, e.g. 1e-5.")
    return tau


# Front tires to A/B against bike_params.yaml's, mm: diameter, width,
# shoulder radius (None: one arc across the whole width), crown radius.
FRONT_WHEEL_PRESETS = {
    "flat": (102.5, 24.0, 7.0, float("inf")),   # the measured tread, rigid
    "old": (100.0, 28.0, None, 14.0),           # the designed wheel before 2026-10-05
}


def _front_wheel_override(params: dict, spec: str) -> dict:
    """`params` with bike.front_wheel's shape replaced from `--front-wheel`."""
    if spec in FRONT_WHEEL_PRESETS:
        mm = FRONT_WHEEL_PRESETS[spec]
    else:
        try:
            mm = tuple(float(x) for x in spec.split(","))
        except ValueError:
            mm = ()
        if len(mm) != 4:
            raise SystemExit(f"--front-wheel takes {' or '.join(FRONT_WHEEL_PRESETS)}"
                             ", or four mm values D,W,SHOULDER,CROWN (CROWN may "
                             "be inf)")
    d, w, sh, rc = (None if x is None else x / 1000 for x in mm)
    try:
        geometry.crowned_wheel_vertices(d / 2, w, rc, shoulder_radius=sh)
    except ValueError as e:
        raise SystemExit(f"--front-wheel {spec}: {e}") from None
    fw = {k: v for k, v in params["bike"]["front_wheel"].items()
          if k != "shoulder_radius"}
    new = {**fw, "radius": d / 2, "width": w, "crown_radius": rc,
           **({} if sh is None else {"shoulder_radius": sh})}
    print(f"FRONT WHEEL -> {spec} (in memory)")
    return {**params, "bike": {**params["bike"], "front_wheel": new}}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--params", default=None)
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--teleop", action="store_true")
    ap.add_argument("--mirror", metavar="HOST", default=None,
                    help="drive the REAL bike at HOST and mirror it in the "
                         "viewer: same keys as --teleop, same UDP protocol as "
                         "hw/ground.py, no physics. Nothing is simulated -- "
                         "every pose comes from telemetry. Needs mjpython.")
    ap.add_argument("--mirror-port", type=int, default=9910)
    ap.add_argument("--heading-offset", type=float, default=0.0, metavar="DEG",
                    help="--mirror: turn the drawn world DEG about vertical "
                         "(CCW from above) -- bike, path, floor dial -- so it "
                         "lines up with a camera. Fixed for the session; what "
                         "is SENT stays in the bike's own frame. In the "
                         "opening view (azimuth 135) a bike facing the viewer "
                         "is drawn at 315: with it facing your camera and the "
                         "HUD reading heading H, use 315 - H")
    ap.add_argument("--no-pad", action="store_true",
                    help="ignore a wired Xbox One pad on USB (--teleop / "
                         "--mirror pick one up by default; "
                         "control/gamepad_usb.py)")
    ap.add_argument("--pad-righting-dps", type=float, default=PAD_RIGHTING_DPS,
                    metavar="DPS",
                    help="the righting crank's slew rate at FULL trigger "
                         "(RT - LT), deg/s; analog below that "
                         f"(default {PAD_RIGHTING_DPS:.0f})")
    ap.add_argument("--righting-lead-deg", type=float,
                    default=RIGHTING_LEAD_DEG, metavar="DEG",
                    help="--mirror / --teleop: how far the righting goal may "
                         "run ahead of the crank's measured angle, deg; 0 = "
                         "no limit. D-pad right (and End in the mirror) steps "
                         "it through 30 / 45 / 60 / off while flying "
                         f"(default {RIGHTING_LEAD_DEG:.0f})")
    ap.add_argument("--record", nargs="?", const="auto", default=None,
                    metavar="PATH",
                    help="log the teleop session to traces/teleop/<stamp>.npz "
                         "(or PATH). Records the operator's INTENT and the "
                         "bike's response at the control rate, plus every key "
                         "press with its timestamp — review it with "
                         "`python analysis/moves/teleop_review.py <path>`")
    ap.add_argument("--rig", nargs="?", const="default", default=None,
                    metavar="CONFIG",
                    help="hold the bike in the FLOOR RIG (aow_sim.floor_rig): "
                         "the full bike, freejoint and all, welded to a "
                         "yaw -> tilt -> slide -> roll -> pitch chain. "
                         "Placeholder physics by default -- massless rig, "
                         "frictionless joints; the config's link_mass_g / "
                         "friction / damping (or --rig-mode guessed_mass) add "
                         "guessed ones. CONFIG defaults to config/bench/floor_rig.yaml, "
                         "where each joint can be locked. The rig's pitch/roll "
                         "motors stay at zero: the controller owns the whole "
                         "ctrl vector. Measured 2026-09-25: the startup policy "
                         "holds on the default rig and FALLS with the slide "
                         "locked.")
    ap.add_argument("--rig-mode", default=None, metavar="NAME",
                    help="a named preset from the rig config's `modes:` "
                         "(implies --rig)")
    ap.add_argument("--rig-lock", default="", metavar="AXES",
                    help="comma list of rig axes to lock (yaw, tilt, slide, "
                         "roll, pitch); applied after --rig-mode. Implies --rig")
    ap.add_argument("--rig-free", default="", metavar="AXES",
                    help="comma list of rig axes to free; applied last")
    ap.add_argument("--rig-heading", choices=("hold", "follow"), default=None,
                    help="on the floor rig: `hold` (default) keeps the policy's "
                         "heading command where the dial put it, so it fights to "
                         "swing the arm back; `follow` re-aims it at the bike's "
                         "own heading every step, so heading error is always "
                         "zero and the policy never tries to hold heading (the "
                         "arrow keys' turn is overridden). General policies only. "
                         "Implies --rig")
    ap.add_argument("--rig-servo", default="", metavar="AXIS=COUNTS",
                    help="hold a rig axis at its reference (roll upright, pitch "
                         "level) with an XC330 in current-based position mode: "
                         "comma list like roll=300 or roll=fixed,pitch=200. "
                         "COUNTS is the Goal Current; max is the Current Limit; "
                         "fixed is the Current Limit plus the top P gain -- "
                         "rigid up to 0.8 N m. Implies --rig")
    ap.add_argument("--hockey", action="store_true",
                    help="add the road-hockey ball (teleop key 1 fires it); "
                         "the ball move's stick panels stay its env's")
    ap.add_argument("--ahrs", choices=("none", "tm151_static", "tm151", "tm171",
                                       "tm151_filter"),
                    nargs="?", const="tm151", default="tm151_filter", metavar="LEVEL",
                    help="TM151 error model on the ATTITUDE the controller "
                         "reads -- roll, roll_rate, yaw_rate, i.e. the fast "
                         "loop. `typical` (the default when the flag is given "
                         "bare) is the datasheet DYNAMIC accuracy, 1.5 deg RMS "
                         "roll/pitch, which is what a moving bike gets; "
                         "`static` is its 0.5 deg bench figure; `tm171` prices "
                         "the better part in the same datasheet at 1.0 deg. "
                         "`tm151_filter` is the MEASURED part instead: its own "
                         "complementary filter on its own gyro and "
                         "accelerometer (sim_ahrs, from the yaw-roll fixture), "
                         "and the default with no flag. "
                         "INDEPENDENT of --odometry: this is the orientation "
                         "path, that is the velocity path, and they can be "
                         "turned on separately. Expect this to be the one you "
                         "feel -- 1.5 deg RMS against a bike that holds 0.2-3.3 "
                         "deg of roll.")
    ap.add_argument("--ahrs-tau", type=_ahrs_tau, default=None, metavar="SECONDS",
                    help="orientation error correlation time [s] under --ahrs. "
                         "Default is the level's own (sim_ahrs."
                         "level_tau_orient_s): the measured 0.19 for the "
                         "noise levels; under tm151_filter, 2.0, the time "
                         "of its 0.1 deg residual wander, as it trains. "
                         "Changes the "
                         "error's TIMESCALE ONLY, never its size -- the "
                         "process is stationary at the level's RMS for every "
                         "tau. Do not expect to FEEL the difference: the "
                         "measured effect is one episode in twenty on the "
                         "eval grid and nothing at all by hand (see "
                         "analysis/sensing/ahrs_tau.py). This exists so the banner "
                         "can tell the truth about what is flying, not "
                         "because tau is a live risk.")
    ap.add_argument("--ahrs-gate", type=float, default=None, metavar="FRACTION",
                    help="tm151_filter only: ignore the accelerometer while "
                         "|acc| is further than this fraction from 1 g (0.1 = "
                         "100 mg). UNMEASURED on the part; default none. The "
                         "sim's accelerometer on a standing bike is violent, "
                         "and ungated the filter reads it as pitch.")
    ap.add_argument("--odometry-encoder", choices=("ideal", "counts"),
                    default="counts", metavar="MODEL",
                    help="how the wheel encoders are read under --odometry. "
                         "`counts` (default) is the HARDWARE PATH: quantise the "
                         "shaft to 4096 counts/rev, difference it, and filter "
                         "through the same RateFilter the Pi runs -- one count "
                         "is 0.236 mm at the wheel. `ideal` reads instantaneous "
                         "joint velocity instead, which is what policies were "
                         "TRAINED on; use it to A/B what quantisation costs. "
                         "Measured 2026-08-27 it costs general_rl_odo nothing "
                         "on the eval grid (0.771 vs 0.766, survival 1.00 "
                         "both), but it is worth ~30 mm/s of extra v_lon error "
                         "at standstill and in crab, where the wheel barely "
                         "turns.")
    ap.add_argument("--odometry", nargs="?", const="front",
                    choices=("front", "blend", "lon_only", "lat_only"),
                    default="front", metavar="MODE",
                    help="drive on the ONBOARD VELOCITY ESTIMATE instead of "
                         "MuJoCo truth: the controller sees what hw/odometry.py "
                         "reconstructs from the simulated encoders and AHRS, "
                         "while physics keeps the truth. This is what the bike "
                         "will actually feel. Expect it to be worse, and note "
                         "the sim sensors are CLEAN (no gyro bias, no encoder "
                         "quantisation), so it is still optimistic. "
                         "`front` (default) is what the Pi runs today; `blend` "
                         "is the experimental speed-aware front+roller mix; "
                         "`lon_only` estimates v_lon and keeps TRUE v_lat; "
                         "`lat_only` is the reverse. The per-channel modes "
                         "isolate the blame -- headless, v_lon alone is nearly "
                         "free and v_lat alone falls every time")
    # MUST BE REGISTERED AFTER `--odometry`, not before. Both actions share
    # dest="odometry", and argparse seeds the namespace from the FIRST action
    # it finds for a dest -- so with this one first its own default (None) won
    # and omitting the flag gave None while passing `--odometry` gave "front".
    # The two spellings silently meant different things.
    ap.add_argument("--no-odometry", action="store_const", const=None,
                    dest="odometry",
                    help="drive on MuJoCo truth instead of the onboard "
                         "estimate (--odometry is ON by default)")
    ap.add_argument("--steer-rate", choices=("auto", "joint", "counts"),
                    default="auto", metavar="SOURCE",
                    help="the steer RATE the controller observes. `counts` is "
                         "the Pi's path (hw/bike_bus.py): servo counts "
                         "differenced per 100 Hz tick through RateFilter, ~8 ms "
                         "of lag. `joint` is MuJoCo's exact velocity, which "
                         "every policy before 2026-10-17 trained on. `auto` "
                         "(default) follows the active policy's own "
                         "`steer_rate_encoder` -- the signal it trained with. "
                         "Force `counts` on an older policy to fly it as the "
                         "bike does (the bench's 5 Hz steer oscillation).")
    ap.add_argument("--style-ungated", action="store_true",
                    help="let the STYLE BIT (Home) act while a speed is "
                         "commanded too. Training only ever sets it at zero "
                         "speed (general_spec.style_active), so this asks a "
                         "trained policy something it never saw -- an "
                         "experiment. The latch is still taken on the bit's "
                         "rising edge.")
    ap.add_argument("--zero-diff", action="store_true",
                    help="start with the general policy's DIFFERENTIAL forced "
                         "to 0 (and fed back to it as 0). Home toggles it on a "
                         "policy without a style bit. An experiment on the v7 "
                         "policies, which pin it while driving.")
    ap.add_argument("--lqr", action="store_true",
                    help="DEPRECATED (2026-10-09). --teleop starts on the "
                         "analytic LQR instead of the "
                         "general policy (same as ', ENTER' at startup); ',' "
                         "still opens the policy menu.")
    ap.add_argument("--general", default=None, metavar="NAME",
                    help="always-on policy to drive with (moves/NAME.{yaml,npz}) "
                         "for this session. Default: `control.general_move` in "
                         "bike_params.yaml, the same pointer record.py and "
                         "hw/run_bike.py read. Repointing that moves neither "
                         "plant_digest nor design_digest.")
    ap.add_argument("--drivetrain", nargs="?", const=True, default=None,
                    metavar="PATH",
                    help="drive the DETAILED drivetrain: the XC430 firmware "
                         "loop fitted to the bench captures, the differential's "
                         "7.5 deg detent, and per-roller slop "
                         "(bike_params.yaml's drivetrain_model block, or PATH). Without it, "
                         "teleop compiles the startup policy's own training "
                         "plant, if it has one. Either way the structure is "
                         "fixed for the session and only the firmware gains "
                         "follow a policy picked from the menu. The analytic "
                         "LQR is still DESIGNED on the ideal plant and flown "
                         "on this one. See docs/plans/drivetrain-model.md")
    ap.add_argument("--drivetrain-without", nargs="+", default=(),
                    choices=("servo", "detent", "roller_slop"), metavar="PART",
                    help="switch parts of --drivetrain off: servo, detent, "
                         "roller_slop -- to feel which one a policy minds")
    ap.add_argument("--servo-gains", default=None, metavar="P:I",
                    help="firmware Velocity P:I gains in TABLE units under "
                         "the detailed drivetrain, PINNED for the session so "
                         "every policy picked from the menu flies on them "
                         "(default: each policy's training gains, else the "
                         "overlay's factory 100:1920). Implies the drivetrain "
                         "if nothing else asks for it. e.g. 400:3840")
    ap.add_argument("--drive-friction", default=None, metavar="A[:B]",
                    help="the drive servos' Coulomb friction in N.m at the "
                         "input shaft, one number for both or A:B per ROLE "
                         "(drive_a : drive_b -- on the assembled bike servo "
                         "102 : 101, the RIGHT then the left; onboard.yaml), "
                         "PINNED for the session over the "
                         "policy's training value (bike_params: 0.15). The "
                         "09-13 bench coast-downs fit 0.16:0.21 as 101:102 "
                         "(docs/plans/drivetrain-model.md). Implies the "
                         "drivetrain if nothing else asks for it. "
                         "e.g. 0.16:0.21")
    ap.add_argument("--crab-max", type=float, default=None, metavar="M/S",
                    help="teleop only: the crab command's clamp (1 / 3 keys, "
                         "left stick X) in m/s. Default: the larger of the "
                         "policy's own envelope (v_lat_frac * v_max -- 0 for "
                         "every policy trained since curriculum2b) and 0.4 * "
                         "v_max, so crab always works; beyond the policy's "
                         "envelope it is off-distribution, the same command "
                         "the eval grid's crab rows ask for, and a note says "
                         "so once per policy.")
    ap.add_argument("--slowmo", type=float, default=1.0, metavar="X",
                    help="run teleop at 1/X speed (2 = half, 10 = a tenth). "
                         "- halves and = doubles it live (shifted _ and + too), "
                         "clamped 1x-64x. "
                         "The trajectory "
                         "is unchanged -- this buys wall-clock time per physics "
                         "step, not resolution; sim.timestep is untouched. "
                         "Pairs with the \\ wheel camera for watching the "
                         "rear contact.")
    ap.add_argument("--frame-stats", nargs="?", type=float, const=5.0,
                    default=None, metavar="SECONDS",
                    help="print where each rendered frame's wall time goes -- "
                         "step, draw, viewer sync, and the sleep that holds "
                         "the frame rate. One line every SECONDS (default 5), "
                         "covering ONLY the frames since the previous line -- "
                         "a rolling window, not a running total, so a spike "
                         "shows up in the line it happened in and `n` is how "
                         "many frames that line saw (~300 at 60 fps over 5 s). "
                         "SYNC is the column a headless profile cannot "
                         "produce, and a healthy loop shows a large sleep. "
                         "Works in --teleop and --mirror")
    ap.add_argument("--look", choices=("full", "bare", "contacts"), default=None,
                    help="bare (the default for --teleop and --mirror): "
                         "draw the floor, the wheels, the wings and the "
                         "rollcage, and hide every mass shape and marker; "
                         "teleop's dial is then only the commanded-heading "
                         "arc, with no dashed rim. full: "
                         "every geom, the default elsewhere. contacts: only "
                         "what can touch the floor, the collision shapes "
                         "themselves (chainstays and hub rims included, which "
                         "full cannot show), righting parts orange. Viewing only: "
                         "the physics and both digests are untouched")
    ap.add_argument("--ui", action="store_true",
                    help="restore the viewer's side panels (off by default: "
                         "teleop is keyboard-driven and Reset is Backspace)")
    ap.add_argument("--linkage-config", default=None, metavar="PATH",
                    help="four-bar geometry for --linkage (default "
                         "config/linkage/wing_linkage_locking.yaml). "
                         "config/linkage/wing_linkage_w75.yaml is the 75 mm-envelope "
                         "variant -- same mechanism, bike_width 120 -> 75, "
                         "which moves the wing panel in to +-37.5 mm and "
                         "lengthens it 84.6 -> 107.1 mm. record.py has had "
                         "this flag; teleop was hardcoded to the 120 mm one.")
    ap.add_argument("--linkage", action="store_true",
                    help="the four-bar wing mechanism instead of the geared "
                         "pair (config/linkage/wing_linkage_locking.yaml); same 9/4 "
                         "keys, but the actuator drives the CRANK")
    ap.add_argument("--swing-linkage", nargs="?", const=True, default=False,
                    metavar="CONFIG",
                    help="a STUDY four-bar instead of the bike's own righting "
                         "module (V2, built by default since 2026-10-09). "
                         "Takes an OPTIONAL config path -- there are fourteen "
                         "swing_linkage*.yaml -- and the bare flag builds V1, "
                         "build_model.SWING_LINKAGE_CFG "
                         "(config/linkage/swing_linkage_smaller.yaml), flat panels.")
    ap.add_argument("--blade", default=None, metavar="YAML",
                    help="another blade on the bike's righting module, in "
                         "memory (bike_params.yaml untouched), e.g. "
                         "config/linkage/righting_blade.yaml (V2; the default is V3): "
                         "its outline, and "
                         "its file's `mass` and `crank_travel_deg` (the wing "
                         "keys' stroke) where it gives them. Moves "
                         "plant_digest, so a policy loaded here warns")
    ap.add_argument("--no-righting", action="store_true",
                    help="the wingless bike: no righting module (what every "
                         "export before 2026-10-09 trained on)")
    ap.add_argument("--play", action="append", default=[], metavar="YAML",
                    help="teleop: a timed command sequence (control/command_play.py, "
                         "config/plays/); End plays the next one, any driving key "
                         "aborts. Repeatable")
    ap.add_argument("--no-auto-up", action="store_true",
                    help="teleop: do NOT stand the bike back up by itself after "
                         "a fall (control/swing_sit.py; PageUp still does)")
    ap.add_argument("--righting-ideal", action="store_true",
                    help="under --swing-linkage, drive the crank with the "
                         "bare PD + torque clip instead of the current-based "
                         "position servo model (righting_servo.py): no duty ceiling, no "
                         "command delay, and the crank can outrun the motor")
    ap.add_argument("--no-linkage-friction", action="store_true",
                    help="teleop: leave the righting module's measured pin "
                         "friction off the crank (bike_params "
                         "righting.module.linkage_friction_*), i.e. the "
                         "frictionless linkage of every run before 2026-10-17. "
                         "For comparing the two at a low Goal Current ([ / ])")
    ap.add_argument("--swing", action="store_true",
                    help="co-rotating wing pair (config/linkage/swing_wings.yaml): one "
                         "side down, other side tucked. 3 teleop positions.")
    ap.add_argument("--wings", action="store_true",
                    help="add the self-righting wing pair (teleop: 9 extends, "
                         "4 retracts). Nothing deploys on its own — the fallen "
                         "state is worth watching")
    ap.add_argument("--slope-bearing", type=float, default=0.0,
                    help="compass bearing the spare floors fall toward, in "
                         "degrees from +X toward +Y. 0 (the default) puts "
                         "downhill ACROSS the fixed camera, which is the only "
                         "way a few degrees of tilt is visible at all -- "
                         "falling away from the viewer reads as flat. 90 is "
                         "downhill to the bike's left. The spawn dial picks "
                         "the MAGNITUDE; direction comes from steering or "
                         "from respawning on a different heading.")
    ap.add_argument("--verbose", "-v", action="store_true",
                    help="teleop: print the full key list and the AHRS / "
                         "odometry model notes at startup. Off, the banner "
                         "is the policy, the sensors, the core keys, and "
                         "anything that needs attention")
    ap.add_argument("--wheelbase", type=float, default=None, metavar="METRES",
                    help="override bike.wheelbase in memory (bike_params.yaml "
                         "untouched). Moves the front end only -- steer body, "
                         "fork, front wheel -- so the chassis mass and its CoM "
                         "stay where they are, measured from the rear axle. "
                         "Moves plant_digest, so a policy loaded here warns "
                         "that it trained on a different bike, which it did; "
                         "the analytic LQR is re-designed for the new plant")
    ap.add_argument("--rake", type=float, default=None, metavar="DEG",
                    help="override bike.rake_deg in memory (bike_params.yaml "
                         "untouched). The steer axis tilts about the front "
                         "axle (fork_offset 0), so the contact stays at the "
                         "wheelbase and the trail is r_front x tan(rake): "
                         "13.7 mm at the stock 15 deg. Moves plant_digest, "
                         "like --wheelbase")
    ap.add_argument("--solref", default=None, metavar="A,B",
                    help="override sim.contact_solref in memory (bike_params.yaml "
                         "untouched), floor and every wheel contact: (timeconst, "
                         "dampratio), or negative (-stiffness, -damping) -- the "
                         "same contact model either way, per unit of the mass "
                         "at each contact (analysis/contact/drop_rig_sim.py). Moves "
                         "plant_digest")
    ap.add_argument("--solimp", default=None, metavar="D0,D1,W,M,P",
                    help="override sim.contact_solimp in memory: dmin, dmax, "
                         "width (m), midpoint, power. Moves plant_digest")
    ap.add_argument("--no-headset", action="store_true",
                    help="drop the steer's headset friction "
                         "(bike.steering.headset_friction_*) in memory, for an "
                         "A/B against the plant without it; the gearbox's "
                         "friction stays. Moves plant_digest")
    ap.add_argument("--wheel-play", default=None, metavar="YAML",
                    help="build_model's optional wheel play, in memory: a file "
                         "holding a `wheel_play:` block (e.g. traces/drivetrain/"
                         "wheel_play_fit_1026.yaml) -- the front axle, headset, "
                         "rear axle and chainstays as limited hinges. Moves "
                         "plant_digest")
    ap.add_argument("--front-wheel", default=None,
                    metavar="flat|old|D,W,SHOULDER,CROWN",
                    help="override the front tire in memory (bike_params.yaml "
                         "untouched). 'flat': the measured wheel's tread as a "
                         "rigid flat; 'old': the designed 100 x 28 mm wheel "
                         "with a round 14 mm crown. Or four mm values: "
                         "diameter, width, shoulder radius, tread crown radius "
                         "(inf = flat). Moves plant_digest")
    ap.add_argument("--floor-mu", type=float, default=None, metavar="MU",
                    help="override sim.friction_sliding in memory, after any "
                         "floor the policy trained on: every geom's, so the "
                         "floor-tyre pair gets it (MuJoCo takes the larger of "
                         "a pair). 0.9 shipped, a GUESS. Standing 90 deg snaps "
                         "start falling near 0.5 for the v4 pointer with the "
                         "axle at 0.03 N m (analysis/policy/axle_friction_"
                         "snaps.py). Moves plant_digest")
    ap.add_argument("--axle-friction", type=float, default=None, metavar="NM",
                    help="bike.front_wheel.axle_friction_nm in memory: dry "
                         "friction on the front wheel's spin [N m]; "
                         "bike_params' 0.015 is the 2026-10-31 hand "
                         "measurement (50 g at 30 mm, wheel in the air, "
                         "loosened; 0.03 before). Moves plant_digest")
    ap.add_argument("--contact-part", nargs=3, action="append", default=None,
                    metavar=("PART", "TIMECONST", "DAMPRATIO"),
                    help="sim.contact_parts.<PART>.solref in memory, after any "
                         "floor the policy trained on; PART is front_tire, "
                         "roller or righting, repeatable. timeconst x dampratio "
                         "sets the stiffness, timeconst alone the damping. The "
                         "2026-10-31 pivot drops (analysis/contact/pivot_drop."
                         "py) at the shipped stiffness: front_tire 0.00847 "
                         "0.59, roller 0.0185 0.27. Moves plant_digest")
    args = ap.parse_args()
    if args.ahrs_gate is not None:
        from . import sim_ahrs
        sim_ahrs.FILTER_ACC_GATE = float(args.ahrs_gate)
    if args.blade and (args.no_righting or args.swing_linkage or args.wings
                       or args.linkage or args.swing):
        ap.error("--blade goes on the righting module; every other mechanism "
                 "flag (and --no-righting) replaces that module")
    params = load_params(args.params, blade=args.blade)
    if args.blade:
        mod = params["righting"]["module"]
        print(f"BLADE {mod['blade_file']} (in memory): stroke "
              f"{mod['linkage']['stroke']['crank_travel_deg']:g} deg, "
              f"{mod['blade']['mass'] * 1000:.1f} g each")
    if args.wheelbase is not None:
        print(f"WHEELBASE {params['bike']['wheelbase'] * 1000:.0f} -> "
              f"{args.wheelbase * 1000:.0f} mm (in memory; chassis CoM held)")
        params = {**params, "bike": {**params["bike"],
                                     "wheelbase": float(args.wheelbase)}}
    if args.rake is not None:
        r_f = params["bike"]["front_wheel"]["radius"]
        print(f"RAKE {params['bike']['rake_deg']:g} -> {args.rake:g} deg (in memory; "
              f"trail {r_f * np.tan(np.deg2rad(args.rake)) * 1000:.1f} mm)")
        params = {**params, "bike": {**params["bike"], "rake_deg": float(args.rake)}}
    for key, flag, n in (("contact_solref", args.solref, 2),
                         ("contact_solimp", args.solimp, 5)):
        if flag is None:
            continue
        value = [float(x) for x in flag.split(",")]
        if len(value) != n:
            raise SystemExit(f"--{key[8:]} takes {n} comma-separated numbers")
        print(f"CONTACT {key[8:]} {list(params['sim'][key])} -> {value} (in memory)")
        if key == "contact_solref":
            from .params import with_contact_solref
            params = with_contact_solref(params, value)   # the wheels' own too
        else:
            params = {**params, "sim": {**params["sim"], key: value}}
    if args.front_wheel is not None:
        params = _front_wheel_override(params, args.front_wheel)
    if args.no_headset:
        print("HEADSET FRICTION off (in memory); the gearbox's stays")
        steering = {k: v for k, v in params["bike"]["steering"].items()
                    if not k.startswith("headset_friction")}
        params = {**params, "bike": {**params["bike"], "steering": steering}}
    if args.wheel_play:
        # with_wheel_play strips the {value:, source:} wrappers, so
        # bike_params.yaml itself works here (a raw read crashed the build).
        from .params import with_wheel_play
        params = with_wheel_play(params, args.wheel_play)
        print(f"WHEEL PLAY from {args.wheel_play} (in memory): "
              f"{params['wheel_play']}")
    # Compile the spare floors so the spawn dial has something to switch to.
    # In-memory only -- `bike_params.yaml` is untouched, so neither digest
    # moves. The extras are inert until `activate_floor` picks one, and the
    # first floor is the same level plane every other entry point builds.
    params = {**params, "sim": {**params["sim"],
                                "floor_tilt_steps": FLOOR_TILT_STEPS,
                                "floor_tilt_bearing_deg": args.slope_bearing}}
    if (args.drivetrain or args.drivetrain_without or args.servo_gains
            or args.drive_friction) and not args.teleop:
        raise SystemExit("--drivetrain is teleop-only: the scripted "
                         "scenarios and --view run the analytic controller "
                         "without the per-step drivetrain hook")
    if args.crab_max is not None and (not args.teleop or args.crab_max < 0):
        raise SystemExit("--crab-max is teleop-only and takes a speed >= 0 "
                         "(m/s)")
    drivetrain_base = servo_gains = None
    drivetrain_source = ""
    swing_tip_mass = 0.0
    if args.teleop:
        # The plant is COMPILED here, once; see drivetrain_model.teleop_base.
        # Only the firmware gains can follow a policy picked later from the menu.
        from . import drivetrain_model
        servo_gains = (tuple(int(x) for x in args.servo_gains.split(":"))
                       if args.servo_gains else None)
        startup = args.general or params["control"].get("general_move",
                                                        "general_rl")
        record = drivetrain_model.policy_record(startup)
        # A policy trained on the FOUR-BAR swing wings flies on the four-bar,
        # with the tip masses it trained with: build that bike here, since
        # engage_general refuses any other (drive.py, the swing guard).
        import yaml
        from .control.flick import move_path
        try:
            _mv = yaml.safe_load(move_path(startup).read_text()) or {}
        except FileNotFoundError:
            _mv = {}
        if _mv.get("swing_linkage"):
            # A policy that DRIVES the crank flies the four-bar it trained on:
            # V1 (before 2026-10-09, no `righting_module` key) needs the study
            # config; V2 is the default bike.
            swing_tip_mass = float(_mv.get("swing_tip_mass_kg", 0.0))
            mod = str(_mv.get("righting_module", "v1"))
            if mod == "v1" and not args.swing_linkage:
                args.swing_linkage = True
            print(f"{startup}: drives the {mod.upper()} four-bar, "
                  f"{swing_tip_mass*1e3:g} g at each tip, as trained")
        # A policy trained with wheel play flies with its own, unless
        # --wheel-play names another. Compiled once, like the drivetrain.
        if _mv.get("wheel_play") and not args.wheel_play:
            params = {**params, "wheel_play": _mv["wheel_play"]}
            print(f"WHEEL PLAY from {startup}'s training record: {_mv['wheel_play']}")
        if _mv.get("floor"):
            from .params import with_floor
            params = with_floor(params, _mv["floor"])
            print(f"FLOOR from {startup}'s training record: {_mv['floor']}")
        drive_friction = None
        if args.drive_friction:
            fc = [float(x) for x in args.drive_friction.split(":")]
            if len(fc) not in (1, 2) or min(fc) < 0:
                raise SystemExit("--drive-friction takes A or A:B, N.m >= 0")
            drive_friction = fc[0] if len(fc) == 1 else fc
        # A variant (config/variants/) is a different drive: fly ITS overlay,
        # not the startup policy's record of the bike it trained on.
        own = None
        if args.params and "variant_of" in (yaml.safe_load(
                Path(args.params).read_text()) or {}):
            own = params.get(drivetrain_model.KEY)
            if own is not None and args.drivetrain is None:
                args.drivetrain = True
                print(f"DRIVETRAIN from {args.params} (a variant), not the "
                      "policy's training record")
            # Its firmware gains too: they are its servo's (the XC430's
            # P 100 / I 1920 chatter on an M077; mini-bike.md), so they do
            # not follow the policy unless --servo-gains says otherwise.
            if own is not None and servo_gains is None:
                servo_gains = (int(own["servo"]["velocity_p_gain"]),
                               int(own["servo"]["velocity_i_gain"]))
        drivetrain_base = drivetrain_model.teleop_base(
            record, args.drivetrain, args.drivetrain_without, servo_gains,
            friction=drive_friction, own=own)
        # No base (a startup policy exported without a drivetrain record, and
        # no flag) is the IDEAL drive it trained on -- not bike_params'
        # default detailed one, which load_params() carries.
        params = drivetrain_model.base_params(params)
        if drivetrain_base is not None:
            overlay, _notes = drivetrain_model.teleop_overlay(
                drivetrain_base, record, servo_gains)
            params = {**params, drivetrain_model.KEY: overlay}
            drivetrain_source = (
                "from --drivetrain" if args.drivetrain or args.drivetrain_without
                else f"from {startup}'s training record" if record
                else "from bike_params.yaml (--servo-gains / --drive-friction)")
            if drive_friction is not None:
                drivetrain_source += f", friction PINNED at {args.drive_friction}"
    # After the policy's own floor, so the flag wins over its training record.
    if args.floor_mu is not None:
        from .params import with_floor
        print(f"FLOOR friction_sliding {params['sim']['friction_sliding']:g} -> "
              f"{args.floor_mu:g} (in memory)")
        params = with_floor(params, {"friction_sliding": float(args.floor_mu)})
    if args.axle_friction is not None:
        print(f"FRONT AXLE friction {args.axle_friction:g} N m (in memory)")
        params = {**params, "bike": {**params["bike"], "front_wheel": {
            **params["bike"]["front_wheel"],
            "axle_friction_nm": float(args.axle_friction)}}}
    if args.contact_part:
        from .build_model import CONTACT_PARTS
        parts = dict(params["sim"].get("contact_parts") or {})
        for name, tc, dr in args.contact_part:
            if name not in CONTACT_PARTS:
                raise SystemExit(f"--contact-part: {name!r} is not one of {CONTACT_PARTS}")
            parts[name] = {**parts.get(name, {}), "solref": [float(tc), float(dr)]}
            print(f"CONTACT {name} solref [{float(tc):g}, {float(dr):g}] (in memory)")
        params = {**params, "sim": {**params["sim"], "contact_parts": parts}}
    rig_cfg = None
    if (args.rig or args.rig_mode or args.rig_lock or args.rig_free or args.rig_servo
            or args.rig_heading):
        from .floor_rig import apply_mode, describe_rig, load_rig_cfg, resolve
        axes = lambda s: [a.strip() for a in s.split(",") if a.strip()]
        rig_cfg = apply_mode(
            load_rig_cfg(None if args.rig in (None, "default") else args.rig),
            args.rig_mode, lock=axes(args.rig_lock), free=axes(args.rig_free))
        for item in axes(args.rig_servo):
            axis, _, counts = item.partition("=")
            counts = counts.strip() or "fixed"
            rig_cfg.setdefault("servos", {})[axis.strip()] = (
                counts if counts in ("max", "fixed") else int(counts))
        if args.rig_heading:
            rig_cfg["heading"] = args.rig_heading
        rig_cfg = resolve(rig_cfg, params)
        print(describe_rig(rig_cfg))
    # The bike's righting module (V2) unless another mechanism, a study
    # four-bar (--swing-linkage) or none (--no-righting) is asked for.
    righting_module = not (args.wings or args.linkage or args.swing
                           or args.swing_linkage or args.no_righting)
    # --hockey here is the ball alone: the ball move's stick panels are its
    # env's (control/ball_env.py), not the bike's.
    build_kw = dict(variant="full", hockey="ball" if args.hockey else False,
                    righting=(args.wings or args.linkage or args.swing
                              or bool(args.swing_linkage)),
                    wings=args.wings and not args.linkage,
                    swing=args.swing,
                    swing_linkage=(True if args.swing_linkage
                                   else False if args.no_righting else None),
                    swing_linkage_cfg=(args.swing_linkage
                                       if isinstance(args.swing_linkage, str)
                                       else str(SWING_LINKAGE_CFG)
                                       if args.swing_linkage else None),
                    linkage=args.linkage,
                    linkage_cfg=args.linkage_config,
                    swing_tip_mass=swing_tip_mass)
    model = build_model(params, rig=rig_cfg, **build_kw)
    _enlarge_drawn_floor(model, TELEOP_FLOOR_M)
    design = None
    # On the floor rig too: the LQR identifies the plant by driving it, and
    # that must be the FREE bike, not the bike held by the rig.
    if "drivetrain_model" in params or rig_cfg is not None:
        # The analytic LQR identifies the plant by driving the native drive
        # actuators, which the detailed drivetrain turns into command holders.
        # So design on the ideal plant -- same mechanisms, same floors -- and
        # fly those gains on the detailed one, which is the hardware situation
        # anyway.
        from .control.linearize import design_all
        from .drivetrain_model import base_params
        design = design_all(base_params(params),
                            build_model(base_params(params), **build_kw))
    # Same lighting the recorder applies, so a teleop session and a video of
    # the same thing do not look like two different simulators.
    tune_lighting(model)
    if args.look is None:
        args.look = "bare" if (args.teleop or args.mirror) else "full"
    if args.look == "bare":
        print(f"look bare: {len(strip_visuals(model))} shapes and markers "
              "hidden (--look full shows them)")
    elif args.look == "contacts":
        print(f"look contacts: {len(show_colliders(model))} collision shapes drawn, "
              "everything else hidden")
    eq = settle_upright(model)

    if args.mirror:
        # `v_max` is assigned further down for the scripted scenarios; read it
        # here rather than moving that line, which several of them anchor on.
        _mirror(model, params, eq.qpos, args.mirror, port=args.mirror_port,
                v_max=params["control"]["drive"]["v_max"], show_ui=args.ui,
                travel_deg=getattr(args, "travel_deg", None),
                swing_cfg=(args.swing_linkage
                           if isinstance(args.swing_linkage, str)
                           else params["righting"]["module"]["linkage"]
                           if righting_module else None),
                frame_stats=args.frame_stats, pad=not args.no_pad,
                pad_righting_dps=args.pad_righting_dps,
                righting_lead_deg=(None if args.righting_lead_deg <= 0
                                   else args.righting_lead_deg),
                heading_offset_deg=args.heading_offset)
        return
    if args.teleop:
        _teleop(model, params, eq.qpos, frame_stats=args.frame_stats,
                hockey=args.hockey,
                general=args.general, show_ui=args.ui,
                wings=args.wings, linkage=args.linkage,
                swing=bool(args.swing or args.swing_linkage or righting_module),
                righting_ideal=args.righting_ideal,
                linkage_friction=not args.no_linkage_friction,
                record=args.record,
                slowmo_x=args.slowmo, odometry=args.odometry,
                odometry_encoder=args.odometry_encoder, ahrs=args.ahrs,
                ahrs_tau=args.ahrs_tau, steer_rate=args.steer_rate, design=design,
                drivetrain_base=drivetrain_base, servo_gains=servo_gains,
                drivetrain_source=drivetrain_source, start_lqr=args.lqr,
                crab_max_override=args.crab_max, verbose=args.verbose,
                rig=rig_cfg, auto_up=not args.no_auto_up, plays=args.play,
                style_ungated=args.style_ungated, zero_diff=args.zero_diff,
                pad=not args.no_pad,
                pad_righting_dps=args.pad_righting_dps, bare=args.look == "bare",
                righting_lead_deg=(None if args.righting_lead_deg <= 0
                                   else args.righting_lead_deg))
        return
    if args.view:
        _view_demo(model, params, eq.qpos, hockey=args.hockey,
                   show_ui=args.ui)
        return

    v_max = params["control"]["drive"]["v_max"]
    print("straight sprints:")
    for vt in (0.8, v_max, -0.5, -v_max):
        res = sprint_scenario(model, params, eq.qpos, vt)
        print("  " + "  ".join(f"{k}={v}" for k, v in res.items()))
    max_acc = accel_sweep(model, params, eq.qpos)

    turn_rate_envelope(model, params, eq.qpos)
    w = uturn_width(model, params, eq.qpos)
    print(f"\nU-turn at 0.8 m/s: swept width {w:.2f} m")

    print("\ncircle envelopes at 0.5 m/s (binary search, tol 2 cm):")
    for direction, tag in ((+1, "CCW"), (-1, "CW")):
        r_track = tightest_search(model, params, eq.qpos, direction)
        r_stop = tightest_search(model, params, eq.qpos, direction,
                                 stop_test=True)
        print(f"  {tag}: tightest tracked R = {r_track:.2f} m; "
              f"tightest stop-from-circle R = {r_stop:.2f} m")
    print("\nreverse circle envelopes at -0.5 m/s:")
    for direction, tag in ((+1, "CCW"), (-1, "CW")):
        r_track = tightest_search(model, params, eq.qpos, direction, v=-0.5)
        print(f"  {tag}: tightest tracked R = {r_track:.2f} m")
    r_ref = 0.5 if np.isnan(r_track) else max(r_track + 0.1, 0.4)
    v_best = fastest_circle(model, params, eq.qpos, r_ref)
    print(f"\nfastest circle at R = {r_ref:.2f} m: {v_best:.2f} m/s")

    print("\n180-degree swap-ends flip (standstill, crawl front-pivot):")
    for direction in (+1, -1):
        res = flip_scenario(model, params, eq.qpos, direction)
        print("  " + "  ".join(f"{k}={v}" for k, v in res.items()))
    print("  (peak excursion ~1 L is intrinsic: exact center-spin is a delta=90"
          " singularity)")

    from .control.flick import MOVES_DIR
    print("\n180-degree two-arc flick (lateral bounded, x free):")
    variants = (("flick", "trajopt reverse-first"),
                ("flick_fwd", "trajopt forward-first"),
                ("flick_rl", "RL policy (closed-loop)"))
    for move, label in variants:
        if (MOVES_DIR / f"{move}.yaml").exists():
            try:
                res = flick_scenario(model, params, eq.qpos, +1, name=move)
            except ValueError as e:      # stale RL move (obs spec changed)
                print(f"  [{label}] {e}")
                continue
            print(f"  [{label}] " + "  ".join(f"{k}={v}" for k, v in res.items()))
        else:
            how = ("python -m aow_sim.train_flick_rl" if move == "flick_rl"
                   else f"python -m aow_sim.optimize_flick"
                        f"{' --reverse-first' if move == 'flick' else f' --name {move}'}")
            print(f"  [{label}] no moves/{move}.yaml — run `{how}`")
    print(f"\nsummary: v_max ±{v_max} m/s straight OK, max accel {max_acc:.1f} m/s^2")


def _view_demo(model, params, eq_qpos, hockey=False, show_ui=False):
    # Uses the passive viewer (launch_passive via teleop_loop), not the managed
    # mujoco.viewer.launch app — the latter spins up its own _Simulate and is
    # unreliable under mjpython on macOS ("_Simulate ... unknown exception").
    from .interactive import teleop_loop
    from .control.flick import MOVES_DIR
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    if hockey:
        if not (MOVES_DIR / "ball_rl.yaml").exists():
            raise SystemExit("no moves/ball_rl.yaml — run "
                             "`python -m aow_sim.train_ball_rl`")
        # Ball-shot-only demo: fire the RL ball move from standstill.
        plan = [(1.0, lambda d: (_reset_ball(model, d, params),
                                 c.command_ball(d, name="ball_rl")))]
        intro = "viewer demo: ball-shot (RL) from standstill"
    else:
        plan = [
            (1.0, lambda d: c.set_speed(0.8)),
            (4.0, lambda d: c.command_circle(d, 0.8, +1)),
            (14.0, lambda d: c.command_stop()),
            (17.0, lambda d: c.command_flip(d, +1)),
        ]
        if (MOVES_DIR / "flick.yaml").exists():
            plan.append((22.0, lambda d: c.command_flick(d, +1)))
        intro = "viewer demo: sprint 0.8 m/s, circle R=0.8, stop, flip, flick"

    stage = {"i": 0}
    overlay_on = [True]

    def step(m, d):
        if stage["i"] < len(plan) and d.time >= plan[stage["i"]][0]:
            plan[stage["i"]][1](d)
            stage["i"] += 1
        c.step(m, d)

    teleop_loop(model, data, step, lambda k: None, intro, "aow_sim.run_drive",
                draw=lambda scn, m, d: _overlay(scn, m, d, c, overlay_on),
                show_ui=show_ui)


_DIAL_R = 0.30      # m, ground-dial radius — the rim carries heading ticks
_VEL_R = 0.20       # m, full-scale radius of the inner velocity gauge (= v_max).
                    #   Strictly inside the heading ticks (which start at
                    #   0.80*_DIAL_R = 0.24 m) so a commanded course pointing
                    #   along the commanded heading can never bury one in the
                    #   other — that is what made the orange arrow invisible.
_DIAL_Z = 0.004     # m, just above the floor so the dial isn't z-fighting
_SPAWN_Z = 0.13     # m. The spawn arrow marks the RESPAWN POINT rather than
                    #   a patch of ground, and it does not follow the bike --
                    #   so it is lifted clear instead of lying in the surface,
                    #   where it competed with the dial and the checker.
_CMD = (0.25, 1.0, 0.35, 1.0)      # green  — commanded
# The commanded heading is an ARC riding the rim (user, 2026-10-10: it was a
# big arrow across it, beside a cyan tick for the actual heading, now gone --
# the bike itself shows where it points). Half-width and thickness:
_CMD_ARC_DEG = 14.0
_CMD_ARC_W = 0.008                 # m, capsule radius
# The velocity gauge (orange commanded, yellow actual, centre-out arrows):
# hidden for now (user, 2026-10-10); flip to bring it back.
_SHOW_VELOCITY = False
# The magenta DOWNHILL ray on a tilted floor: hidden with the rest
# (user, 2026-10-10). The tilt still shows in the grid riding the slope.
_SHOW_DOWNHILL = False
_CMD_V = (1.0, 0.55, 0.1, 1.0)     # orange — commanded velocity
_ACT_V = (1.0, 0.92, 0.35, 1.0)    # yellow — actual velocity
_RING = (0.65, 0.65, 0.62, 0.35)   # grey   — dial rim
_TRAIL = (0.90, 0.10, 0.10)        # red    — where the bike has actually been
_TRAIL_SOLID_S = 2.0               # s of history drawn at full opacity
_TRAIL_FADE_S = 0.5                # s of older history fading to clear
_GRID_PITCH = 0.5                  # m between floor grid lines
_GRID_HALF = 3.0                   # m, grid extent either side of the bike
_GRID_RGBA = (0.55, 0.55, 0.55, 0.28)
_SLOPE = (0.85, 0.25, 0.85, 1.0)   # magenta — downhill, when the floor is tilted
_SPAWN_RGBA = (0.15, 0.85, 0.45, 1.0)  # green — heading the respawn will use


def _wrap(a):
    """Angle into (-pi, pi]."""
    return float(np.arctan2(np.sin(a), np.cos(a)))

_SLOPE_G = 9.81

# A SLOPING FLOOR IS TILTED GRAVITY, NOT A TILTED PLANE. For a plane the two
# are exactly equivalent -- the bike cannot tell them apart, only the camera
# can -- and gravity lives in mjModel.opt, which the running viewer re-reads
# every step. So this can be changed mid-session with the bike still balancing,
# where rotating the floor geom would need a rebuild AND would invalidate every
# height in bike_params.yaml that is measured from a level floor
# (`stand_clearance`, the wings' `clearance`, the righting reach numbers).
#
# Lives here rather than in the analysis script so the teleop feel and
# analysis/policy/pen_slope.py's numbers cannot drift apart.
def tilt_gravity(model, along_deg: float, across_deg: float):
    """Point gravity down a plane sloping `along` toward +X, `across` toward +Y.

    +X is the bike's initial facing, so a positive `along` is DOWNHILL AHEAD
    and a positive `across` is downhill to the bike's left. The magnitude is
    held at exactly g -- a tilt redirects weight, it does not add any -- which
    is why the z term is the residual rather than -g*cos of either angle.
    """
    sx = np.sin(np.deg2rad(along_deg))
    sy = np.sin(np.deg2rad(across_deg))
    sz = np.sqrt(max(0.0, 1.0 - sx * sx - sy * sy))
    model.opt.gravity[:] = _SLOPE_G * np.array([sx, sy, -sz])
    return model.opt.gravity.copy()


def slope_components(tilt_deg: float, bearing_deg: float):
    """(along, across) angles for a slope of `tilt_deg` running to `bearing_deg`.

    Bearing is measured from +X toward +Y, so 0 is downhill straight ahead and
    90 is downhill to the bike's left.

    THE POINT IS THAT THE TOTAL TILT STAYS CONSTANT. Setting along and across
    to the same angle does NOT give a 45-degree slope of that steepness -- it
    gives one about sqrt(2) times steeper, because the two sines add in
    quadrature. A compass rose built that way would put its diagonals on a
    different hill from its edges and every diagonal-vs-edge comparison in it
    would be wrong. Going through the sines keeps
    arcsin(hypot(sx, sy)) == tilt_deg for every bearing.
    """
    s = np.sin(np.deg2rad(tilt_deg))
    sx = s * np.cos(np.deg2rad(bearing_deg))
    sy = s * np.sin(np.deg2rad(bearing_deg))
    return float(np.degrees(np.arcsin(sx))), float(np.degrees(np.arcsin(sy)))


def tilt_floor(model, tilt_deg: float, bearing_deg: float,
               geom: str = "floor"):
    """Rotate the FLOOR GEOM instead of gravity. Gravity is left nominal.

    The honest version, and the expensive one. Tilting gravity gets the
    mechanics exactly right but leaves world Z equal to the floor normal, so
    `extract_state`'s roll (balance.py:77, arctan2 off the body quaternion
    against world Z) is measured against the FLOOR -- while a real AHRS
    measures against GRAVITY and would carry a standing offset of the slope
    angle. Rotating the floor keeps world Z vertical, so that offset appears
    the way it does on a real slope.

    What it costs: every height in bike_params.yaml is measured from a LEVEL
    floor, and they are all now wrong away from the origin. The plane still
    passes through the origin, so a bike spawned there is fine and the error
    grows with distance -- tan(tilt) per metre. Fine for a short rollout from
    the origin, not a general-purpose slope.

    Returns the plane normal, so a caller can put a trail bead on the surface.
    """
    d = np.array([np.cos(np.deg2rad(bearing_deg)),
                  np.sin(np.deg2rad(bearing_deg))])
    th = np.deg2rad(tilt_deg)
    # Normal tilted TOWARD the downhill direction: check by substitution --
    # z on the plane is -(n_x x + n_y y)/n_z, so this gives z = -tan(th)*s
    # going a distance s along d, i.e. descending. The opposite sign climbs,
    # which is the easy mistake and is silent.
    n = np.array([np.sin(th) * d[0], np.sin(th) * d[1], np.cos(th)])
    gid = model.geom(geom).id
    if abs(th) < 1e-12:
        model.geom_quat[gid] = [1.0, 0.0, 0.0, 0.0]
    else:
        axis = np.array([-d[1], d[0], 0.0])      # z x n, normalized
        model.geom_quat[gid] = [np.cos(th / 2), *(np.sin(th / 2) * axis)]
    return n


def floor_height(n, xy):
    """z of the tilted plane through the origin at world `xy`."""
    xy = np.asarray(xy, float)
    return -(n[0] * xy[..., 0] + n[1] * xy[..., 1]) / n[2]


# (label, along_deg, across_deg). 0.57 deg is a 1% garage slab, 1.15 deg is 2%
# -- DEGREES AND PERCENT DIFFER BY ~2x here, so both are spelled out. Cross
# slopes come second because they are the ones that cost: a cross slope is a
# standing roll disturbance, while a downhill one is almost entirely rejected.
# YOU CANNOT OUT-GHOST THE VIEWER'S OWN KEYS. `key_callback` is typed
# Callable[[int], None] -- it returns nothing, so there is no "I handled this"
# signal and MuJoCo's built-in action fires as well as ours.
#
# WHICH IS WHY THE SLOPE IS NOT ON ITS OWN KEY. An earlier version put it on
# the backtick; the comment fifteen lines into `on_key` already said the
# viewer owns that one (bounding boxes), along with [ ] Esc Space Tab +/-
# F1-F5 and every letter. Almost nothing is free, so the slope and the spawn
# heading share ONE key and a modal layer, the way the policy menu already
# does: ENTER opens the spawn dial and every key inside it is borrowed.
_SPAWN_KEY = 257            # GLFW ENTER. policy_menu.KEY_ENTER is the same
                            #   code, but only while that menu is open.

# Floor tilts compiled into the model, in degrees. These are SEPARATE GEOMS
# (build_model emits one plane per entry) because a tilt is baked at compile
# and cannot be changed on a live model -- but `geom_contype`/`conaffinity`
# and `geom_rgba` CAN, so switching which floor is solid and visible is free
# and works mid-rollout, with the bike still balancing.
#
# 0.57 deg is a 1% garage slab and 1.15 deg is 2%; DEGREES AND PERCENT DIFFER
# BY ~2x, so both are spelled. 5 and 10 are where this actually bites: at 2%
# a trained policy rejects essentially all of it, at 10 deg a left turn falls
# in five of eight downhill directions (analysis/policy/pen_slope.py --rose).
FLOOR_TILT_STEPS = [0.0, 2.0, 5.0, 10.0]
# What main() adds to params["sim"] for the spawn dial. They change which spare
# floors get COMPILED, not the bike, so a policy's digest check must not see
# them: hashed in, every policy -- one trained on today's exact plant
# included -- read as "an artifact of a DIFFERENT machine".
SPAWN_DIAL_KEYS = ("floor_tilt_steps", "floor_tilt_bearing_deg")


def without_spawn_dial(params: dict) -> dict:
    """`params` minus the spawn dial's floors: the plant a policy is judged on."""
    sim = {k: v for k, v in params["sim"].items() if k not in SPAWN_DIAL_KEYS}
    return {**params, "sim": sim}


# MEMOISED, and it matters more than it looks. `floor_geoms` walks every geom
# building a named accessor per geom, and `_overlay`'s reference grid used to
# reach it TWICE PER GRID POINT -- once through `active_floor_normal` and once
# through `visible_floor_index`. Measured at 208 calls and 8132 `str.startswith`
# per rendered frame, which was the single largest cost in the overlay.
#
# Sound because the set is fixed at compile time: geoms cannot be added to a
# compiled model, `show_floor` only touches `geom_rgba` and `activate_floor`
# only `geom_contype`. Neither changes which geoms are named `floor*`, which is
# the only thing cached here -- the ACTIVE floor is still looked up live.
#
# Weak keys so a model built and dropped by a test does not pin its arrays.
_FLOOR_IDS: "weakref.WeakKeyDictionary" = weakref.WeakKeyDictionary()


def floor_geoms(model):
    """Every compiled floor plane, in `FLOOR_TILT_STEPS` order."""
    hit = _FLOOR_IDS.get(model)
    if hit is not None:
        return hit
    out = []
    for i in range(model.ngeom):
        n = model.geom(i).name
        if n == "floor" or n.startswith("floor_tilt"):
            out.append((0 if n == "floor" else int(n[len("floor_tilt"):]), i))
    ids = [i for _, i in sorted(out)]
    _FLOOR_IDS[model] = ids
    return ids


def show_floor(model, idx: int):
    """Make floor `idx` the visible one. Collision is NOT touched.

    Split from `activate_floor` so the spawn dial can PREVIEW a slope while
    the sim is paused: nothing is colliding at that moment, so swapping the
    picture is free and instant, and the real floor only changes when the
    respawn commits. The overlay reads the VISIBLE floor, so the downhill ray
    and the reference grid follow the preview rather than the old surface.
    """
    ids = floor_geoms(model)
    idx = int(np.clip(idx, 0, len(ids) - 1))
    for k, gid in enumerate(ids):
        model.geom_rgba[gid][3] = _FLOOR_ALPHA if k == idx else 0.0
    return idx


def visible_floor_index(model):
    for k, gid in enumerate(floor_geoms(model)):
        if model.geom_rgba[gid][3] > 0.0:
            return k
    return 0


def collidable_floor_index(model):
    for k, gid in enumerate(floor_geoms(model)):
        if model.geom_contype[gid]:
            return k
    return 0


def activate_floor(model, idx: int):
    """Make floor `idx` the solid, visible one and the rest inert.

    Collision filtering reads contype/conaffinity every step -- unlike
    geom_quat, which is compile-time -- so this takes effect immediately.
    Verified: toggling mid-rollout drops the bike through (z +0.051 -> -1.716).
    """
    ids = floor_geoms(model)
    idx = int(np.clip(idx, 0, len(ids) - 1))
    for k, gid in enumerate(ids):
        live = k == idx
        model.geom_contype[gid] = FLOOR_CONTYPE if live else 0
        model.geom_conaffinity[gid] = FLOOR_CONAFF if live else 0
    show_floor(model, idx)
    return ids[idx]


def floor_normal_of(model, idx: int):
    """World normal of floor `idx`, straight from the model.

    From `geom_quat` rather than `data.geom_xmat` because the caller needs it
    around a `mj_resetData`, which leaves the world-body geom frames zeroed
    until something repopulates them -- reading the data array there returns a
    null normal and silently spawns the bike vertical.
    """
    gid = floor_geoms(model)[int(np.clip(idx, 0, len(floor_geoms(model)) - 1))]
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, model.geom_quat[gid])
    return R.reshape(3, 3)[:, 2]


def active_floor_normal(model, data):
    """World normal of the floor currently being DRAWN.

    Visible rather than solid on purpose: while the spawn dial previews a
    slope the two differ, and an overlay that tracked the solid one would
    draw its grid and downhill ray on a surface nobody can see.
    """
    gid = floor_geoms(model)[visible_floor_index(model)]
    return np.array(data.geom_xmat[gid]).reshape(3, 3)[:, 2]
# The `wheel` camera stands 0.45 m off a 0.05 m wheel, so the 0.5 m grid puts
# at most one line in frame and reads as no reference at all. 25 mm is fine
# enough that ground scrolling past is obvious at crawl speed -- which is the
# measurement the view exists for: stripes say how far the wheel turned, the
# grid says how far the ground actually went, and slip is the difference.
# Extent shrinks with it so the line COUNT stays sane.
_WHEEL_GRID_PITCH = 0.025
# Half-width of the floor teleop DRAWS (`_enlarge_drawn_floor`). 30 m: a
# session drives further than a recording (record.py draws 20).
TELEOP_FLOOR_M = 30.0


def _enlarge_drawn_floor(model, half_m: float) -> None:
    """Draw every floor plane out to `half_m` on the COMPILED model.

    A MuJoCo plane collides everywhere but is drawn only out to its size,
    `sim.floor_size` (3 m), so the tracked cameras followed the bike off the
    edge "into nothingness" while it was still, physically, on the ground
    (user, 2026-10-10; record.py's _RENDER_FLOOR is the same fix).

    Here rather than in bike_params (hashed into plant_digest: a cosmetic
    edit would mark every policy stale) or in a params copy passed to the
    builder (the compiler sizes `stat.extent` from the floor, 0.6 -> 6.0 m at
    30, and the viewer's opening camera distance and near clip scale with
    it -- the opening view would have moved 9 m out). Measured identical
    physics: 4000 steps from a nudge, qpos bit-equal at 3 and 30 m.
    tune_lighting, called after this, widens the shadows to match."""
    for gid in floor_geoms(model):
        model.geom_size[gid, :2] = np.maximum(model.geom_size[gid, :2], half_m)
_WHEEL_GRID_HALF = 0.30
_WHEEL_GRID_RGBA = (0.42, 0.60, 0.78, 0.55)


def _command_ref(c, data):
    """(commanded heading [rad], commanded world velocity [m/s]) for the
    current mode. The general policy carries a full velocity VECTOR (it can
    crab), so read it directly; the analytic modes expose a heading plus a
    speed along it via viz_reference."""
    if c.mode == "general":
        return float(c._gen_psi_cmd), np.asarray(c._gen_v_cmd, float)[:2]
    h, s = c.viz_reference(data)
    return float(h), float(s) * np.array([np.cos(h), np.sin(h)])


def _draw_slowmo_badge(view, factor, shown) -> None:
    """`8x slow` in the top-left, and nothing at all at 1x.

    Real time is the normal case, so it gets no chrome: a badge that is always
    up stops being read, and this one only matters when it contradicts what
    the motion looks like.

    Pushed only when the value CHANGES (`shown` carries the last one). The
    viewer keeps overlay text until it is replaced or cleared, so re-sending an
    identical string every frame is pure overhead -- and `clear_texts` wipes
    every overlay, not just ours, so it is worth calling exactly once per
    transition rather than continuously.
    """
    if view is None or factor == shown[0]:
        return
    shown[0] = factor
    if factor == 1.0:
        view.clear_texts()
    else:
        view.set_texts((mujoco.mjtFontScale.mjFONTSCALE_200,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        f"{factor:g}x slow", ""))


def _overlay(scn, model, data, c, on, v_max=1.2, reset=True,
             command=None, trail=None, grid=False, trail_level=None,
             stripes=None, wheel_view=False, spawn=None, rim=True):
    """Ground dial under the bike showing the teleop command against reality.

    The commanded heading is a green arc ON the rim; velocities (hidden while
    `_SHOW_VELOCITY` is off) are arrows from the centre, scaled so the rim
    means v_max, on a smaller radius so the two never bury each other.

      green arc   = commanded heading
      orange ray  = commanded velocity     yellow ray  = actual velocity

    The rear rollers' spin reads from the model itself, which paints each
    cone in blue/orange quarters (build_model._add_roller_quarters).
    `stripes` (hairline capsules, wheel_slowmo's) is no longer passed by
    teleop: they stood proud of the surface.
    """
    # reset=True for the viewer's user_scn (ours alone, cleared each frame);
    # reset=False to append onto an mjvScene that already holds the model
    # geoms, as the offscreen recorder does.
    if reset:
        scn.ngeom = 0
    p = data.body("chassis").xpos
    # HOISTED OUT OF `floor_z`. The normal is one plane's orientation and does
    # not vary over the grid, but it was being recomputed at every grid point
    # -- and each call walks the geom list. One lookup per overlay instead of
    # one per point took the overlay from 4.0 ms a frame to well under one,
    # which at 60 fps is a quarter of the frame budget handed back.
    _n = active_floor_normal(model, data)
    _tilted = not (abs(_n[2]) < 1e-9 or float(np.linalg.norm(_n[:2])) < 1e-9)

    def floor_z(xy):
        """Height of the live floor at world xy -- 0 when it is the level one.

        The reference grid is drawn at a fixed z, which on a tilted floor
        floats or buries itself: at 10 deg it is 0.18 m out per metre, so the
        grid ends up in the air on the uphill side and under the surface on
        the downhill one. Projecting it onto the plane is what makes a slope
        READ as a slope in a plan view, where perspective gives almost nothing
        and 2 deg of checker rotation is invisible.
        """
        if not _tilted:
            return 0.0
        return -(_n[0] * xy[0] + _n[1] * xy[1]) / _n[2]

    # The dial RIDES the floor under the bike. Pinned at a fixed world z it
    # stayed at the origin's height while the bike drove up or down a slope,
    # so at 2 m out on 10 deg it floated a third of a metre clear of the
    # ground it is supposed to be drawn on. Flat, not tilted -- it only needs
    # to be at the right height to read as attached.
    base = np.array([p[0], p[1], floor_z(p[:2]) + _DIAL_Z])

    def seg(a, b, kind, width, rgba):
        if scn.ngeom >= scn.maxgeom:
            return
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, kind, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.asarray(rgba, np.float32))
        mujoco.mjv_connector(g, kind, width, a, b)
        scn.ngeom += 1

    def at(heading, radius):
        """A point on the dial, ON the floor surface.

        Tracking only the bike's own floor height was not enough once the
        floor became opaque: the dial is 0.30 m across, so at 10 deg its far
        rim sits 53 mm out of plane and half the ring disappears into the
        ground. Every rim point is put at its own floor height instead, which
        lays the dial on the slope."""
        xy = base[:2] + radius * np.array([np.cos(heading), np.sin(heading)])
        return np.array([xy[0], xy[1], floor_z(xy) + _DIAL_Z])

    def ray(heading, length, width, rgba):
        seg(base, at(heading, length), mujoco.mjtGeom.mjGEOM_ARROW, width, rgba)

    def floor_grid(pitch, half, rgba, width, centre):
        """A world-FIXED reference. Without it a tracking camera keeps the
        bike centred and stationary-looking, so translation is invisible --
        the same trap the recorder hit. Snapped to the pitch so it reads as
        fixed ground while only ever spanning the area around `centre`."""
        cx = round(float(centre[0]) / pitch) * pitch
        cy = round(float(centre[1]) / pitch) * pitch
        n = int(half / pitch)
        for i in range(-n, n + 1):
            u = i * pitch
            a = np.array([cx + u, cy - half]); b = np.array([cx + u, cy + half])
            seg(np.array([*a, floor_z(a) + 0.001]),
                np.array([*b, floor_z(b) + 0.001]),
                mujoco.mjtGeom.mjGEOM_LINE, width, rgba)
            a = np.array([cx - half, cy + u]); b = np.array([cx + half, cy + u])
            seg(np.array([*a, floor_z(a) + 0.001]),
                np.array([*b, floor_z(b) + 0.001]),
                mujoco.mjtGeom.mjGEOM_LINE, width, rgba)

    # The wheel view's stripes and fine grid are the SUBSTANCE of that view,
    # not a reference laid over it, so key 2 -- which hides the command dial --
    # must not take them away. Drawn before the toggle for exactly that reason.
    # The grid centres on the REAR HUB rather than the chassis origin: at 25 mm
    # pitch, snapping to a point 0.2 m away walks it out of frame on a turn.
    if wheel_view:
        if stripes is not None:
            add_stripes(scn, data, stripes,
                        radius=STRIPE_RADIUS_TELEOP)
        if grid:
            floor_grid(_WHEEL_GRID_PITCH, _WHEEL_GRID_HALF, _WHEEL_GRID_RGBA,
                       1.0, data.body("aow_hub").xpos)

    # DOWNHILL, when the floor is tilted. Read straight off model.opt.gravity,
    # so it needs no plumbing and can never disagree with the physics. Drawn
    # ABOVE the `on[0]` gate -- unlike the command dial this is not a reference
    # you might want out of the way, it is a MODE, and an operator who forgets
    # the floor is tilted will read the resulting drift as the controller.
    # One downhill ray. A rank of fall lines was tried here and read as
    # visual noise; the slope is made legible instead by pointing it ACROSS
    # the fixed camera (see --slope-bearing) and by the reference grid, which
    # rides the tilted plane a few lines above.
    n = active_floor_normal(model, data)
    if _SHOW_DOWNHILL and float(np.linalg.norm(n[:2])) > 1e-9:
        ray(float(np.arctan2(n[1], n[0])), _DIAL_R * 1.25, 0.006, _SLOPE)

    # The spawn dial: where the bike will be facing after the next respawn.
    # Drawn from the ORIGIN rather than under the bike, because that is where
    # it will reappear -- and because every compiled floor passes through the
    # origin and nowhere else, which is the whole reason a floor change is
    # paired with a respawn.
    if spawn is not None and spawn["open"]:
        o = np.array([0.0, 0.0, _SPAWN_Z])
        h = spawn["heading"]
        # Fatter and higher than the other overlay rays. Seen through a
        # translucent floor a thin line loses most of its contrast, and this
        # one is the readout for a mode you are sitting in -- it has to be
        # findable at a glance rather than merely present.
        seg(o, o + _DIAL_R * 1.5 * np.array([np.cos(h), np.sin(h), 0.0]),
            mujoco.mjtGeom.mjGEOM_ARROW, 0.022, _SPAWN_RGBA)

    if not on[0]:
        return

    # rim: a dashed circle, the reference dial the ticks sit on (off in the
    # bare look, which keeps only the commanded-heading arc)
    n = 48
    for i in range(0, n, 2) if rim else ():
        a0, a1 = 2 * np.pi * i / n, 2 * np.pi * (i + 1) / n
        seg(at(a0, _DIAL_R), at(a1, _DIAL_R),
            mujoco.mjtGeom.mjGEOM_LINE, 4.0, _RING)

    # The coarse grid is for the follow/overhead framings; the wheel view drew
    # its own fine one above.
    if grid and not wheel_view:
        floor_grid(_GRID_PITCH, _GRID_HALF, _GRID_RGBA, 1.5, p)

    # Path history: solid red for the recent _TRAIL_SOLID_S, then fading to
    # clear over _TRAIL_FADE_S. The dial travels with the bike and so cannot
    # show displacement; this can.
    if trail is not None:
        now = float(data.time)
        solid = _TRAIL_SOLID_S if trail_level is None else float(trail_level)
        if trail and now < trail[-1][0]:
            trail.clear()          # viewer reset rewound the clock
        # level 0 is PEN UP, not erase: stop laying down new points but keep
        # (and keep drawing) everything already drawn. That is what lets a
        # disconnected shape -- the crossbar and stem of a T -- be drawn
        # without retracing.
        # ONLY WHEN THE CLOCK HAS MOVED. Paused, `data.time` is frozen, so
        # every frame appended another point at the same time and the same
        # place while the age-out below (`now - trail[0][0] > horizon`) could
        # never fire -- the list grew without bound and the per-frame copy and
        # stride over it got slower the longer the pause lasted. That is the
        # lag that built up on ENTER -> ENTER and not on ENTER -> BACKSPACE,
        # because the respawn path clears the trail on its way through.
        if solid > 0.0 and (not trail or now > trail[-1][0]):
            trail.append((now, float(p[0]), float(p[1])))
        horizon = solid + _TRAIL_FADE_S
        if np.isfinite(solid) and solid > 0.0:
            while trail and now - trail[0][0] > horizon:
                trail.pop(0)
        # An unbounded (or merely long) trail would exhaust scn.maxgeom and
        # silently truncate whatever is drawn after it -- including the dial.
        # Stride down to a budget instead, keeping both endpoints.
        pts = list(trail)
        budget = max(64, (scn.maxgeom - scn.ngeom) - 64)
        if len(pts) > budget:
            idx = np.linspace(0, len(pts) - 1, budget).astype(int)
            pts = [pts[i] for i in idx]
        for (t0, x0, y0), (t1, x1, y1) in zip(pts, pts[1:]):
            age = now - t0
            if not np.isfinite(solid) or solid == 0.0:
                a = 1.0                      # inf / pen-up: never fades
            else:
                a = 1.0 if age <= solid else max(
                    0.0, (horizon - age) / _TRAIL_FADE_S)
            if a > 0.01:
                # ON THE FLOOR, like the dial and the grid. At a fixed world
                # z the pen dived under the surface downhill and floated
                # above it uphill -- the drawn line stopped being where the
                # bike had been, which is the one thing it is for.
                seg(np.array([x0, y0, floor_z((x0, y0)) + 0.002]),
                    np.array([x1, y1, floor_z((x1, y1)) + 0.002]),
                    mujoco.mjtGeom.mjGEOM_LINE, 5.0, (*_TRAIL, a))

    v = np.asarray(data.qvel[:2], float)
    vscale = _VEL_R / max(v_max, 1e-6)      # inner gauge full scale == v_max
    # `command` lets a recorder replay the (heading, velocity) that was
    # live at each stored frame; without it the dial would show the
    # controller's FINAL command on every frame of the playback.
    h_cmd, v_cmd = _command_ref(c, data) if command is None else command

    # velocities: centre-out arrows inside the gauge, actual under commanded
    if _SHOW_VELOCITY:
        speed = float(np.linalg.norm(v))
        if speed > 1e-3:
            ray(float(np.arctan2(v[1], v[0])),
                min(vscale * speed, _VEL_R), 0.010, _ACT_V)
        cmd_speed = float(np.linalg.norm(v_cmd))
        if cmd_speed > 1e-3:
            ray(float(np.arctan2(v_cmd[1], v_cmd[0])),
                min(vscale * cmd_speed, _VEL_R), 0.020, _CMD_V)

    # the commanded heading: an arc along the rim, centred on it
    arc = np.deg2rad(_CMD_ARC_DEG)
    hs = np.linspace(h_cmd - arc, h_cmd + arc, 9)
    for h0, h1 in zip(hs, hs[1:]):
        seg(at(h0, _DIAL_R), at(h1, _DIAL_R),
            mujoco.mjtGeom.mjGEOM_CAPSULE, _CMD_ARC_W, _CMD)


# -- teleop input model ---------------------------------------------------
#
# MuJoCo's viewer key callback is Callable[[int], None]: it reports a key
# going down, never coming up, and in practice does NOT deliver OS
# auto-repeat while a key is held. So a purely hold-based model degenerates
# to a single event per press — which is exactly the "arrows don't do much"
# failure: one short ramp, then the coast-down eats it again.
#
# The model below therefore works under either behavior:
#   * a FRESH press applies a discrete step immediately. This is the only
#     thing that can work when auto-repeat is absent, and it makes holding a
#     key degrade gracefully into "tap it a few times".
#   * an event arriving within _REPEAT_GAP of the previous one proves auto-
#     repeat is live and the key is genuinely held, which switches on the
#     continuous ramp.
#   * after _COAST_DELAY with no events the axis counts as released, and the
#     speed target coasts to zero (heading, being a setpoint, just stays).
# Splitting machine repeat from human tapping: OS auto-repeat runs ~25-33 Hz
# (0.03-0.04 s apart) and bottoms out near 8 Hz; sustained human tapping is
# slower than that. 0.12 s sits in the gap, so repeats ramp and taps step.
_REPEAT_GAP = 0.12     # s, an event this soon after the last is auto-repeat
_GRACE_REPEAT = 0.18   # s, ramp runs this long past the last repeat (must
                       #   exceed the slowest repeat interval or it stutters)
_COAST_DELAY = 0.50    # s of silence before the speed target coasts down

# Slow-motion divisor, shared with teleop_loop's pacing. The three constants
# above describe a HUMAN -- OS auto-repeat rate, how long a finger rests
# between taps -- but they are compared against `d.time`, which slow motion
# stretches. Left alone at 10x, a 0.12 s wall gap becomes 0.012 s of sim, two
# deliberate taps read as one auto-repeat, and the coast-down takes five
# seconds of wall clock to notice you let go. So the _Axis comparisons divide
# by this: the thresholds stay fixed in WALL time, which is where the hand is.
#
# Only the auto-repeat FALLBACK needs it. `_KeyState.physical_hold` asks the OS
# whether the key is down right now and carries no timing at all, so on a
# machine with the `teleop` extra installed slow motion needs no input work
# whatsoever -- this is for the degraded path.
_TIME_SCALE = [1.0]

# Slow motion goes on +/-, which is ALSO MuJoCo's own "Speed Up / Down".
# That is deliberate, and the reasoning is worth keeping because the note
# beside the arrow handling below is easy to over-read.
#
# The viewer's full binding table, read out of _simulate's help strings:
#   [ ]  cycle cameras      Space  play/pause      arrows  step back/forward
#   + -  speed up/down      Tab    toggle UI       PageUp  select parent
#   Esc  free camera        F1-F5  help/info/profiler/sensors/fullscreen
#
# The rule is not "these keys are taken". Under launch_passive our loop owns
# the stepping, so every binding that drives the SIMULATION is inert: teleop
# has always used the arrows for turning even though they are listed as step
# back/forward, and it has never conflicted. Speed is simulation state, so +/-
# is inert too -- and it is the key every MuJoCo user already reaches for.
# ([ ] are also effectively free, because apply_camera reasserts the camera
# every frame; see the note further down. +/- wins on meaning, not on
# availability.)
#
# F6/F7 were tried first and are NOT free; the F-row keeps toggling viewer
# panels past F5. If +/- ever stops reaching this callback, the symptom is
# silence: the console line below is what says the key arrived.
_KEYS_SLOWER = (ord("-"), ord("_"))
_KEYS_FASTER = (ord("="), ord("+"))

# Driving-game longitudinal feel. These set the TARGET; SpeedProfile still
# rate-limits the actual command at control.drive.accel (1.5 m/s^2), so the
# ramp rates sit at or above it — otherwise the teleop double-limits and
# everything feels sluggish.
_STEP_V = 0.25         # m/s applied instantly on a fresh press
_ACCEL = 1.5           # m/s^2 while a held key streams repeats
_ACCEL_REV = 1.1       # m/s^2 while building reverse speed
_BRAKE = 2.5           # m/s^2 when the opposite key is held
_DECAY = 0.6           # m/s^2 coast-down once released

_STEP_PSI = np.deg2rad(10.0)   # heading nudge on a fresh press
_TURN_RATE = 1.2               # rad/s continuous slew while held
# How far the commanded heading may lead the actual heading. Without this a
# held turn key winds the command far past anything the bike can follow, and
# it keeps spinning long after you let go. Snaps deliberately bypass it.
_LEAD_MAX = np.deg2rad(35.0)

# GLFW keycode -> the key name `hw.ground.OperatorState` understands. Module
# level so a test can walk it: the claim being made is that the viewer and the
# terminal station drive ONE command model, and that is only true if every code
# here lands on an action `OperatorState.key` implements.
#
# The arrows and `/` are the primary binding, matching teleop. The letters are
# the terminal's fallback (an escape sequence has more ways to go missing over
# ssh than a letter does) and are accepted here too, so muscle memory carries
# in both directions. GLFW reports LETTERS UPPERCASE regardless of shift.
#
# DIGITS 0-5 ARE NOT FREE. MuJoCo's viewer binds them to geom-group
# visibility, and group 0 holds almost every geom -- pressing `0` blanks the
# window. The binding table quoted above does not list them because it is the
# SIMULATION table, and those bindings are inert under launch_passive since
# our loop owns the stepping; a group toggle is view state and stays live.
# Measured on the real viewer: letters work, `0` hides everything.
class _LinkStats:
    """What the WIRE is doing, on the same cadence as the frame stats.

    A MIRROR CAN CHUG WITH A PERFECTLY HEALTHY LOOP, and that is the case
    `FrameStats` structurally cannot see. If telemetry stalls for 150 ms the
    viewer redraws the SAME pose at a flawless 60 fps -- every frame inside
    budget, sync free, headroom untouched -- while the bike on screen freezes
    and then jumps. The stutter is in the DATA, not the drawing, so timing the
    drawing reports that everything is fine.

    So this measures arrival instead:

      rx      packets actually received per second. The bike sends at the
              control rate (100 Hz); well under that is loss, not jitter.
      gap     wall time between consecutive packets. `max` is the freeze the
              eye actually sees -- at 60 fps anything past ~33 ms is a visibly
              held frame.
      stale   fraction of rendered frames that got NO new packet and therefore
              redrew the previous pose. A few percent is normal when the link
              runs near the frame rate; a large number IS the chugging.
      age     how old the newest packet was when the frame was drawn.
    """

    def __init__(self, every: float = 5.0):
        self.every = float(every)
        self.t0 = time.perf_counter()
        self.t_last = None
        self.gaps: list = []
        self.ages: list = []
        self.frames = 0
        self.repeats = 0
        self.said = False

    def packet(self, now: float) -> None:
        if self.t_last is not None:
            self.gaps.append(now - self.t_last)
        self.t_last = now

    def frame(self, now: float, fresh: bool, t_tel: float) -> None:
        self.frames += 1
        if not fresh:
            self.repeats += 1
        if t_tel:
            self.ages.append(now - t_tel)
        if now - self.t0 < self.every:
            return
        g = np.array(self.gaps) * 1e3 if self.gaps else np.zeros(1)
        a = np.array(self.ages) * 1e3 if self.ages else np.zeros(1)
        if not self.said:
            self.said = True
            print("  link stats: rx = packets/s off the wire; gap = time "
                  "between them; stale = frames\n  that redrew the previous "
                  "pose. A big gap or a high stale IS the chugging.")
        window = now - self.t0
        print(f"  rx {len(self.gaps) / max(window, 1e-9):5.1f}/s | gap p50 "
              f"{np.percentile(g, 50):5.1f} p99 {np.percentile(g, 99):6.1f} "
              f"MAX {g.max():7.1f} ms | stale "
              f"{100.0 * self.repeats / max(self.frames, 1):4.1f}% "
              f"({self.repeats}/{self.frames}) | age p50 "
              f"{np.percentile(a, 50):5.1f} max {a.max():6.1f} ms")
        self.gaps.clear()
        self.ages.clear()
        self.frames = self.repeats = 0
        self.t0 = now


def lead_blocks(delta: float, lead: float, armed: bool,
                limit: float = _LEAD_MAX) -> bool:
    """Should the lead clamp refuse this heading nudge?

    ONLY THE DIRECTION THAT GROWS THE LEAD. Module level and pure because the
    mirror's first version got this wrong in a way that is invisible reading
    it: it blocked BOTH directions once outside the band, so the heading
    command froze with no way back -- and the band can be left with no key
    pressed at all, because the BIKE moves. The symptom was "the heading
    command does nothing", a long way from the line responsible.

    `armed` is False after a snap, which is meant to lead until the bike
    catches up.
    """
    if not armed:
        return False
    return (delta > 0 and lead >= limit) or (delta < 0 and lead <= -limit)


MIRROR_KEYS = {265: "UP", 264: "DOWN", 263: "LEFT", 262: "RIGHT",
               ord("W"): "UP", ord("S"): "DOWN", ord("A"): "LEFT",
               ord("D"): "RIGHT", ord("/"): "/", ord(" "): " ",
               ord("9"): "9", ord("4"): "4", ord("["): "[", ord("]"): "]",
               ord("R"): "r", ord("Q"): "q",
               # ENGAGE / DISENGAGE (2026-10-20). Enter engages from standby
               # and re-arms after a cut (`r` still does); Backspace stands
               # the bike down. The viewer also resets its sim on Backspace,
               # which in the mirror only redraws one frame from qpos0 before
               # telemetry overwrites it.
               257: "ENTER", 259: "BACKSPACE",
               # LIE DOWN / GET UP: PageDown / PageUp, teleop's keys
               # (_KEY_LIE_DOWN, _KEY_GET_UP). The sequence runs on the bike.
               # PARK: Home (fn+left), the lie-down stopped propped on the
               # blade. Teleop's Home is its style bit; the mirror has none.
               267: "LIE_DOWN", 266: "GET_UP", 268: "PARK",
               # End (fn+right): step how far the righting goal may lead the
               # crank (ground.RIGHTING_LEAD_STEPS).
               269: "LEAD"}


# macOS virtual keycodes for the arrows (Carbon kVK_* constants).
# macOS virtual keycodes for the keys hold-detection tracks. These are
# POSITIONAL, not character codes: 18/20 are the ANSI-1 and ANSI-3 key
# positions, so on a non-US layout the keys printing "1"/"3" may sit
# elsewhere and disagree with the GLFW side (ord("1")). Harmless if so --
# the crab axis just falls back to auto-repeat inference, the same path used
# when Input Monitoring is denied.
_MAC_KEYS = {"left": 123, "right": 124, "down": 125, "up": 126,
             "crab_left": 18, "crab_right": 20}


class _KeyState:
    """True physical key up/down, when the OS can supply it.

    MuJoCo's viewer callback (Callable[[int], None]) reports only a key going
    DOWN — never up, and in practice not auto-repeat either — so
    hold-to-drive cannot come from the viewer at all. Two macOS routes are
    tried, and whichever proves itself first wins:

      "monitor" — an NSEvent local monitor. Sees keyDown/keyUp delivered to
                  our OWN process, needs NO permission, and is inherently
                  focus-scoped. Requires an NSApplication event loop, which
                  the viewer window provides.
      "quartz"  — polling CGEventSourceKeyState. Works without a window but
                  needs Input Monitoring permission; without it the call does
                  not fail, it just reports every key as up forever.

    Both degrade silently: until one has actually observed a key going down
    (`confirmed`), the caller keeps using the tap-to-step model, so a missing
    permission can never make things worse than tapping.
    See `python -m aow_sim.check_input` to diagnose which routes work."""

    POLL_HZ = 120.0          # plenty for input; the caller runs at 5 kHz

    def __init__(self):
        self.source = None       # None | "monitor" | "quartz"
        self.confirmed = False   # True once a key has actually read as down
        self._down = {}          # name -> bool, from the NSEvent monitor
        self._cache = {}         # name -> bool, from Quartz polling
        self._t = -1e9
        self._monitor = None
        self._handler = None     # kept alive; the monitor does not retain it
        self._quartz = None
        try:
            import platform
            if platform.system() == "Darwin":
                self._install_monitor()
                self._init_quartz()
        except Exception:
            pass
        self.available = self._monitor is not None or self._quartz is not None

    def _install_monitor(self):
        try:
            from AppKit import (  # type: ignore[import-not-found]
                NSEvent, NSEventMaskKeyDown, NSEventMaskKeyUp,
                NSEventTypeKeyDown)
        except Exception:
            return
        codes = {kc: name for name, kc in _MAC_KEYS.items()}

        def handler(event):
            try:
                name = codes.get(int(event.keyCode()))
                if name is not None:
                    is_down = int(event.type()) == int(NSEventTypeKeyDown)
                    self._down[name] = is_down
                    if is_down:
                        self.confirmed = True
                        self.source = "monitor"
            except Exception:
                pass
            return event          # pass it through; never swallow input

        try:
            self._handler = handler
            self._monitor = (
                NSEvent.addLocalMonitorForEventsMatchingMask_handler_(
                    NSEventMaskKeyDown | NSEventMaskKeyUp, handler))
        except Exception:
            self._monitor = self._handler = None

    def _init_quartz(self):
        try:
            from Quartz import (  # type: ignore[import-not-found]
                CGEventSourceKeyState,
                kCGEventSourceStateHIDSystemState as _HID)
            self._quartz = lambda kc: bool(CGEventSourceKeyState(_HID, kc))
        except Exception:
            self._quartz = None

    @property
    def routes(self) -> list:
        """Backends that installed OK (not proof any of them will report)."""
        return ([] if self._monitor is None else ["NSEvent monitor"]) + \
               ([] if self._quartz is None else ["Quartz polling"])

    def down(self, name) -> bool:
        if self.source == "monitor":
            return bool(self._down.get(name, False))
        if self.source == "quartz":
            return bool(self._cache.get(name, False))
        return False

    def poll(self, now) -> None:
        """Refresh Quartz state at POLL_HZ. The monitor is event-driven, so
        once it has proven itself there is nothing to poll."""
        if self.source == "monitor" or self._quartz is None:
            return
        if (now - self._t) < 1.0 / self.POLL_HZ:
            return
        self._t = now
        for name, kc in _MAC_KEYS.items():
            try:
                v = self._quartz(kc)
            except Exception:        # never let input polling kill the sim
                self._quartz = None
                self.available = self._monitor is not None
                return
            self._cache[name] = v
            if v:
                self.confirmed = True
                self.source = "quartz"


class _Axis:
    """One bidirectional teleop input.

    Two hold-detection paths, in preference order:
      * real key state (`physical_hold`) when _KeyState can supply it —
        proper hold-to-accelerate with an instant release;
      * otherwise auto-repeat inference: `press` returns True on a fresh
        press (apply the discrete step), and `ramping` turns on only once a
        repeat has proven the key is held.

    `armed` gates the physical path on the viewer having actually delivered a
    keydown, so keys pressed while another window has focus can never drive
    the bike."""

    def __init__(self):
        self.last = -1e9
        self.dir = 0
        self.repeating = False
        self.armed = False

    def press(self, now, direction) -> bool:
        fresh = ((now - self.last) > _REPEAT_GAP / _TIME_SCALE[0]
                 or direction != self.dir)
        self.dir = direction
        self.repeating = not fresh      # a repeat proves the key is held
        self.last = now
        self.armed = True
        return fresh

    def physical_hold(self, down_pos, down_neg) -> int:
        """Ramp direction from true key state; 0 when released."""
        if not self.armed:
            return 0
        if self.dir > 0 and down_pos:
            return 1
        if self.dir < 0 and down_neg:
            return -1
        self.armed = False              # observed physically released
        return 0

    def ramping(self, now) -> bool:
        return self.repeating and (now - self.last) < _GRACE_REPEAT / _TIME_SCALE[0]

    def released(self, now) -> bool:
        return (now - self.last) > _COAST_DELAY / _TIME_SCALE[0]

    def clear(self):
        self.last = -1e9
        self.dir = 0
        self.repeating = False
        self.armed = False


# Ball-throw defaults for the teleop disturbance. NOT in bike_params.yaml on
# purpose: the ball's mass and radius are properties of a physical object and
# already live there, but how hard you choose to throw it is an experiment
# setting, and adding it to the params would move `params_digest` -- and so
# invalidate the deploy bundle and every trained policy -- for a diagnostic.
# Rolled-ball speed. 4.0 m/s (14 km/h) is the measured knee: it disturbs
# without toppling. general_rl_smooth_diff_pi holding station, ball rolled into
# a random point along the flank, 8 seeds per speed, alternating sides:
#
#     speed   impulse   roll peak   survived
#     3.0     0.180      3.9 deg      8/8
#     3.5     0.210      4.5          8/8
#     4.0     0.240      6.2          8/8   <- 2.6x the 2.4 deg undisturbed baseline
#     4.5     0.270     60.1          7/8
#
# The cliff is steep -- 4.5 topples one in eight and 5.0 topples one in four --
# so do not nudge this up without re-running the sweep. Below 3.0 the roll peak
# is indistinguishable from the undisturbed bike, i.e. nothing happened.
_PELT_SPEED = 4.0
_PELT_STANDOFF = 0.45  # m from the aim point; enough that the roll is visible
_PELT_STEP = 0.5       # m/s per [ or ] press
_PELT_MAX = 8.0        # m/s; well past the topple threshold, which is ~4.5
# [ and ] adjust the throw. They ARE MuJoCo's "cycle cameras", and that is
# survivable here for the reason in the key-table note below: apply_camera
# reasserts type, trackbodyid and the angles every frame in follow/overhead/
# wheel, so the viewer's cycle is overwritten before it is ever drawn. In FREE
# camera mode apply_camera returns early, so there a press will also nudge the
# viewer's camera -- switch to a tracked mode if that gets annoying.
_KEY_PELT_DOWN, _KEY_PELT_UP = ord("["), ord("]")
# GLFW PageDown / PageUp: fn+down / fn+up on a Mac keyboard. Every digit and
# letter is taken (by teleop or the viewer); these two are free and read as
# "go down" / "get up".
_KEY_LIE_DOWN, _KEY_GET_UP = 267, 266
# GLFW End (fn+right on a Mac): play the next --play. The driving keys --
# arrows, crab 1/3, stop 5, re-zero / -- take the command back mid-play.
_KEY_PLAY = 269
# GLFW Home (fn+left on a Mac): toggle the STYLE BIT for a policy that takes
# one (general_spec.wheel_err) -- in-place turns go around a held front
# wheel. Active only at a zero speed command, as in training.
_KEY_STYLE = 268
# GLFW Delete (fn+Backspace on a Mac), the pad's d-pad left: teleop's STANDBY
# toggle -- policy off, steer held straight, drives torque off -- for righting
# by hand on the triggers. Not the mirror's (Backspace there is the bike's
# own DISENGAGE, whose steer goes limp too); here Backspace is the viewer's.
_KEY_STANDBY = 261
# Teleop's step of the crank's lead (ground.RIGHTING_LEAD_STEPS): the pad's
# d-pad right only. Not a GLFW code -- the viewer owns F1-F5 and every letter,
# and End is the plays' -- so no keyboard key reaches it.
_KEY_LEAD = 1001
_PLAY_ABORT_KEYS = (265, 264, 263, 262, ord("1"), ord("3"), ord("5"), ord("/"))
# The same two keys step the righting servo's Goal Current under
# --swing-linkage, in counts, by the ground station's step (_CURRENT_STEP).
# --hockey wins if both are on.


# --- a physical gamepad ------------------------------------------------------
# Buttons -> each station's own key codes, so a pad press goes through exactly
# the handler a keypress does (control/gamepad.BUTTON_MAP is the intent).
# GLFW code 92 is backslash. A is `/`, not `5`: releasing the sticks already
# zeroes the velocity, but the HEADING is a setpoint that holds, so re-aiming
# it at the bike is the reset a pad actually needs.
TELEOP_PAD_KEYS = {"A": ord("/"), "LB": ord("6"), "RB": ord("7"),
                   "BACK": ord("8"), "X": _KEY_LIE_DOWN, "B": _KEY_GET_UP,
                   "START": 92, "Y": 259,      # BACKSPACE: reset / respawn
                   "DPAD_UP": _KEY_PELT_UP, "DPAD_DOWN": _KEY_PELT_DOWN,
                   "DPAD_LEFT": _KEY_STANDBY, "DPAD_RIGHT": _KEY_LEAD}
MIRROR_PAD_KEYS = {"A": ord("/"), "LB": ord("6"), "RB": ord("7"),
                   "BACK": ord("8"), "Y": 257, "B": 259,   # engage / disengage
                   # X lies down as in teleop; B is taken (disengage), so
                   # get-up is START. The d-pad doubles them as the keyboard
                   # has them (PageUp / PageDown / Home, fn+up/down/left on
                   # a Mac); the righting current stays on `]` / `[`.
                   "X": _KEY_LIE_DOWN, "START": _KEY_GET_UP,
                   "DPAD_UP": _KEY_GET_UP, "DPAD_DOWN": _KEY_LIE_DOWN,
                   "DPAD_LEFT": 268,                       # PARK
                   "DPAD_RIGHT": 269}                      # the crank's LEAD
_TRIGGER_DEAD = 0.05
# Full trigger, deg/s: twice swing_sit's lift rate (user, 2026-10-19). Analog,
# so a light pull is as slow as you like; this is only the ceiling.
PAD_RIGHTING_DPS = 240.0


class _PadInput:
    """A physical pad, driving a station alongside the keyboard.

    STICKS ARE ABSOLUTE, `gamepad.apply`'s law: left stick deflection is the
    velocity command as a fraction of the envelope, right stick X a heading
    RATE. The pad owns the velocity only while a stick is out of the deadzone
    -- plus the one tick it comes back, which zeroes the command -- so the
    keyboard's hold-to-ramp still works with a pad plugged in and idle.

    BUTTONS go through the station's `on_key`, called from the loop thread.

    A PAD THAT DROPS is reopened, tried once a second. Seen 2026-10-27: the
    Mac idle-slept on battery mid-session (the pad over raw USB is not user
    activity to macOS), the read ended, and the pad stayed dead until the
    station was restarted. `_keep_awake` stops the sleep; this is for the
    rest -- a cable knocked out, a wake from a sleep that happened anyway.
    """

    REOPEN_S = 1.0

    def __init__(self, pad, keys: dict):
        self.pad, self.keys = pad, keys
        self._owned = False
        self._t_try = 0.0

    def _reconnect(self) -> None:
        if self.pad.connected:
            return
        now = time.perf_counter()
        if now - self._t_try < self.REOPEN_S:
            return
        from .control.gamepad_usb import NoPad, open_gamepad
        if not self._t_try and not isinstance(self.pad, NoPad):
            print("gamepad: lost -- trying to reopen it once a second")
        self._t_try = now
        self.pad.close()
        new = open_gamepad(verbose=False)
        if new is not None:
            self.pad, self._t_try, self._owned = new, 0.0, False
            print(f"gamepad: back ({new.name})")

    def dispatch(self, on_key) -> None:
        self._reconnect()
        for name in self.pad.presses():
            k = self.keys.get(name)
            if k is not None:
                on_key(k)

    def drive(self):
        """-> (v_frac, lat_frac) while the pad owns the velocity, else None;
        and the heading-rate fraction (0 when centred). Bike convention: +lat
        LEFT, +turn CCW."""
        from .control import gamepad as gp
        p = gp.from_state(self.pad.state())
        fv, fl, ft = gp._dz(p.ly), gp._dz(p.lx), gp._dz(p.rx)
        if fv or fl:
            self._owned = True
            return (fv, fl), ft
        if self._owned:                 # released: one zero, then hand back
            self._owned = False
            return (0.0, 0.0), ft
        return None, ft

    def triggers(self) -> float:
        """RT - LT in [-1, 1], with a small deadzone. Both pulled is their
        DIFFERENCE: equal pulls cancel and the goal holds."""
        s = self.pad.state()
        d = float(s.rt) - float(s.lt)
        return 0.0 if abs(d) < _TRIGGER_DEAD else d


def _keep_awake():
    """Hold the Mac -- display included -- awake while the station runs, by
    `caffeinate -di -w <our pid>`, which ends with us. -> the process, or None
    off macOS.

    Measured 2026-10-27, from pmset's log against the bike's link_age: every
    unexplained link loss that afternoon was the Mac going to Idle Sleep on
    battery (display off at 2 min, sleep 1 min later), to the second. Driving
    from the pad is not user activity to macOS, and the heartbeat is tied to
    the rendered frame, so the bike cut and the pad's read died with it."""
    import shutil
    import subprocess
    import sys
    exe = shutil.which("caffeinate") if sys.platform == "darwin" else None
    if exe is None:
        return None
    import os
    return subprocess.Popen([exe, "-di", "-w", str(os.getpid())])


def _open_pad(keys: dict, enabled: bool = True):
    """A `_PadInput`, or None. Never fatal: a station without a pad is the
    keyboard station it always was."""
    if not enabled:
        return None
    from .control.gamepad_usb import NoPad, open_gamepad, usb_usable
    pad = open_gamepad()
    if pad is None and usb_usable():
        # Plugged in later, or replugged: `_PadInput` reopens a pad that is
        # not connected, and NoPad is one.
        print("gamepad: none yet -- one plugged in later is picked up")
        pad = NoPad()
    return None if pad is None else _PadInput(pad, keys)


def _pelt_ball(model, data, params, speed=_PELT_SPEED, side=1.0, rng=None):
    """Roll the hockey ball into the side of the bike. Returns its momentum.

    A REAL disturbance rather than a synthetic one: momentum arrives through
    the contact solver over the few ms the ball is touching, instead of as a
    force held on the chassis for a third of a second. That difference is the
    whole point -- an 0.30 N.s impact at 20 ms upset the bike where an 2.80 N.s
    push over 350 ms did not, because the controller gets ~4 control periods
    during the first and ~70 during the second.

    ROLLED, not thrown. It starts on the floor and travels horizontally, which
    is what a ball actually does when it comes at you across a room, and it
    keeps the strike low on the case side rather than lobbing into the
    mechanism. The aim point is drawn at random along the bike's flank so
    repeated hits are not all the same experiment.
    """
    try:
        jid = int(model.body("ball").jntadr[0])
    except Exception:
        return None
    q, v = int(model.jnt_qposadr[jid]), int(model.jnt_dofadr[jid])
    r = params["hockey"]["ball"]["radius"]
    rng = rng or np.random

    cid = model.body("chassis").id
    origin = np.array(data.xpos[cid], float)
    R = data.body("chassis").xmat.reshape(3, 3)
    fwd = R @ np.array([1.0, 0.0, 0.0])
    lat = R @ np.array([0.0, side, 0.0])
    for u in (fwd, lat):
        u[2] = 0.0
        u /= max(np.linalg.norm(u), 1e-9)

    # Anywhere along the flank, from just behind the rear axle to the fork.
    along = float(rng.uniform(-0.02, 0.18))
    target = origin + along * fwd
    target[2] = r                                   # rolling, so ball-centre high
    start = target + _PELT_STANDOFF * lat
    start[2] = r

    data.qpos[q:q + 3] = start
    data.qpos[q + 3:q + 7] = [1, 0, 0, 0]
    data.qvel[v:v + 3] = -speed * lat               # straight in, no arc
    data.qvel[v + 3:v + 6] = 0.0
    return float(params["hockey"]["ball"]["mass"] * speed)


def _reset_ball(model, data, params, xy=None):
    """Re-park the ball at its bike-frame start pose (hockey model only), so a
    fresh shot can be attempted -- or at world `xy` (a play's own ball). No-op
    if the model has no ball."""
    try:
        jid = int(model.body("ball").jntadr[0])
    except Exception:
        return
    q, v = int(model.jnt_qposadr[jid]), int(model.jnt_dofadr[jid])
    ball = params["hockey"]["ball"]
    data.qpos[q:q + 2] = ball["start"] if xy is None else xy
    data.qpos[q + 2] = ball["radius"]
    data.qpos[q + 3:q + 7] = [1, 0, 0, 0]
    data.qvel[v:v + 6] = 0.0


# -- teleop session recording ----------------------------------------------

from .control.general_spec import OBS_NAMES_BASE as _OBS_NAMES_BASE  # noqa: E402
from .control.linearize import STATE_NAMES as _LQR_STATE_NAMES      # noqa: E402

_RL_VIEW_NAMES = _OBS_NAMES_BASE + ("pitch", "pitch_rate")

# Column order for the recorded row stream. Written into the npz as `columns`
# so the reader never has to hard-code it -- add a column here and old traces
# still load, because they carry their own header.
_REC_COLUMNS = (
    "t",
    "cmd_v", "cmd_v_lat", "cmd_psi",      # what the operator asked for
    "psi_sent",                            # what has actually been handed over
    "x", "y", "yaw", "roll", "pitch",      # where the bike is
    "v_lon", "v_lat", "speed",             # what it is doing
    "steer", "hub_rate", "ctrl_a", "ctrl_b",
) + tuple(f"rl_{n}" for n in _RL_VIEW_NAMES
        # What the general policy would observe -- whichever controller is
        # flying, from the SAME sensor estimate the controller read
        # (DriveController._rl_view; prev_* in physical units).
        ) + tuple(f"lqr_{n}" for n in _LQR_STATE_NAMES
        # The analytic LQR's error state as it fed the gains; NaN whenever
        # the analytic line/arc/circle law is not flying.
        )
_REC_HZ = 50.0        # sample rate; the policy's own control rate


def _rec_sample(rec, m, d, c, state, gen_name, params):
    """One row, at _REC_HZ. Called every physics step, so it self-decimates.

    Deliberately records the operator's INTENT (`state`) rather than the
    controller's internal command: the question a review answers is "what did
    I ask for and what did it do", and the controller's rate limiter sits
    between those two by design.
    """
    t = float(d.time)
    if t - rec["t_last"] < 1.0 / _REC_HZ:
        return
    rec["t_last"] = t
    R = d.body("chassis").xmat.reshape(3, 3)
    yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    pitch = float(-np.arcsin(np.clip(R[2, 0], -1.0, 1.0)))
    roll = float(np.arctan2(R[2, 1], R[2, 2]))
    v = np.asarray(d.qvel[:2], float)
    cy, sy = np.cos(yaw), np.sin(yaw)
    aid = {n: m.actuator(n).id for n in ("drive_a", "drive_b")}
    try:
        steer = float(d.qpos[m.joint("steer_joint").qposadr[0]])
    except Exception:
        steer = float("nan")
    hub = float(d.qvel[m.joint("hub_spin").dofadr[0]])
    rec["rows"].append((
        t,
        float(state["v"]), float(state["v_lat"]), float(state["psi"]),
        float(state["psi_sent"]),
        float(d.qpos[0]), float(d.qpos[1]), yaw, roll, pitch,
        float(v[0] * cy + v[1] * sy), float(-v[0] * sy + v[1] * cy),
        float(np.linalg.norm(v)),
        steer, hub,
        float(d.ctrl[aid["drive_a"]]), float(d.ctrl[aid["drive_b"]]),
        *(c.rl_view if getattr(c, "rl_view", None) is not None
          else np.full(len(_RL_VIEW_NAMES), np.nan)),
        *(c._lqr_x if getattr(c, "_lqr_x", None) is not None
          else np.full(len(_LQR_STATE_NAMES), np.nan)),
    ))


# What each key MEANS in general mode, for the event stream. Arrows and the
# analytic-only bindings differ per mode, so this is best-effort: an unmapped
# key records its character, which is still reviewable.
_REC_KEY_LABELS = {
    ord("6"): "snap +90", ord("7"): "snap -90", ord("8"): "snap 180",
    ord("1"): "crab left", ord("3"): "crab right", ord("5"): "stop",
    # 9/4 extend/retract the mirrored --wings/--linkage, or step right/left
    # through the three positions of the co-rotating --swing/--swing-linkage.
    ord("2"): "overlay", ord("9"): "wing extend / step right",
    ord("4"): "wing retract / step left",
    ord("."): "shove", ord("/"): "re-zero", ord(","): "policy menu",
    265: "throttle up", 264: "brake/reverse", 263: "turn left", 262: "turn right",
    259: "reset", 267: "lie down", 266: "get up", 269: "play",
}


def _rec_key(rec, key, t, label):
    """One discrete operator action. `label` is what the key MEANS, not its
    code -- a trace is unreadable a week later if it says 56 instead of
    'snap 180'."""
    if rec is not None:
        rec["events"].append((float(t), int(key), str(label)))


def _rec_write(rec, path, params, gen_name, mode):
    """Flush to npz. traces/ is gitignored but Dropbox-synced, which is the
    right home: a session is worth keeping and not worth committing."""
    import datetime
    if rec is None or not rec["rows"]:
        return None
    if path == "auto":
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        path = Path("traces/teleop") / f"teleop_{stamp}.npz"
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    ev = rec["events"]
    np.savez_compressed(
        path,
        rows=np.asarray(rec["rows"], float),
        columns=np.asarray(_REC_COLUMNS),
        event_t=np.asarray([e[0] for e in ev], float),
        event_key=np.asarray([e[1] for e in ev], int),
        event_label=np.asarray([e[2] for e in ev]),
        policy=np.asarray(gen_name), mode=np.asarray(mode),
        rate_hz=np.asarray(_REC_HZ),
        params_digest=np.asarray(params_digest(params)),
    )
    dur = rec["rows"][-1][0] - rec["rows"][0][0]
    print(f"\nwrote {path}  ({len(rec['rows'])} rows, {len(ev)} key events, "
          f"{dur:.1f} s)")
    print(f"  review it:  python analysis/moves/teleop_review.py {path}")
    return path


def _mirror(model, params, eq_qpos, host: str, port: int = 9910,
            v_max: float = 1.2, show_ui: bool = False, travel_deg=None,
            swing_cfg=None, frame_stats=None, pad: bool = False,
            pad_righting_dps: float = PAD_RIGHTING_DPS,
            righting_lead_deg=RIGHTING_LEAD_DEG,
            heading_offset_deg: float = 0.0) -> None:
    """Drive the REAL bike, and watch a MuJoCo bike mirror it.

    Not a simulation. Nothing is stepped: each frame writes the latest
    telemetry into `data`, calls `mj_forward` for kinematics, and renders. The
    command goes out over the same UDP protocol `hw/ground.py` speaks, so the
    bike cannot tell the two stations apart -- which is the point of
    `OperatorState` living in `hw/ground.py` and being imported here rather
    than reimplemented.

    WHAT THIS BUYS OVER THE TERMINAL STATION, in order of how much it matters:

      1. `_overlay`'s ground dial -- commanded heading against actual, and
         commanded velocity against actual, which is the question a terminal
         line of numbers cannot answer at a glance.
      2. HOLD-TO-DRIVE, with the same `_KeyState`/`_Axis` machinery and the
         same ramp constants teleop uses. A terminal physically cannot know a
         key is held; it only ever sees auto-repeat events, so the station
         steps 0.1 m/s per repeat and reaches v_max in under half a second.
      3. One key map for both. The arrows and `/` are teleop's, and this is
         literally teleop's handler.

    WHAT IT IS NOT: a shadow controller. There is no local policy running
    alongside the bike's, so nothing here predicts or second-guesses what the
    bike does -- the dial shows the command the BIKE says it received, not the
    one this process last sent, and those differ exactly when a packet was
    dropped.

    See `hw/telemetry.py` for which parts of the rendered pose are measured and
    which are drawn. The short version: attitude, steer and wheel spin are
    real; ride height, the front wheel and world position are not.

    THE RIGHTING MECHANISM, under `--swing-linkage`, is a fourth case and its
    own kind: the ANGLE is measured (the righting servo's encoder, in every
    packet) and the LINKAGE hanging off it is drawn from the config. The
    mechanism is built, so this is a real thing being watched -- but the render
    is only as good as `righting_stow_deg` and `righting_sign`, which are still
    GUESSes and can be wrong by a rotation and a mirror. Confirm them against
    the bike before reading anything into which wing is down.
    """
    import json
    import socket

    import yaml

    from .build_model import SWING_LINKAGE_CFG, SwingLinkageSolver
    from .hw import telemetry as T
    from .hw.ground import BikeAddress, OperatorState, linkage_travel_deg
    from .interactive import FrameStats, mirror_loop

    data = mujoco.MjData(model)
    data.qpos[:] = eq_qpos                  # a settled pose to start from
    mujoco.mj_forward(model, data)
    adr = T.PoseAdr(model)
    rest_z = float(eq_qpos[2])              # NOT sent by the bike; see telemetry

    # THE STROKE COMES FROM THE CONFIG THE MODEL WAS BUILT WITH, not from
    # ground.py's fixed default. There are fourteen swing_linkage*.yaml and
    # their travels differ (136.6 vs 132.1 deg between the two `_smaller`
    # ones), so a station reading a different file than the builder did would
    # command a stroke the rendered mechanism cannot reach -- and `pose` would
    # return None at the ends, which reads as the wings freezing.
    # A path, or the righting module's resolved linkage (a dict: V2 has no
    # single file -- params.resolve_righting_module scales the CAD's).
    cfg_path = swing_cfg or SWING_LINKAGE_CFG
    travel = None if travel_deg is None else np.deg2rad(float(travel_deg))
    if travel is None:
        got = (float(cfg_path["stroke"]["crank_travel_deg"])
               if isinstance(cfg_path, dict) else linkage_travel_deg(cfg_path))
        travel = None if got is None else np.deg2rad(got)
    onb = params["control"].get("onboard", {})
    stow = np.deg2rad(float(onb.get("righting_stow_deg", 180.0)))
    r_sign = float(onb.get("righting_sign", 1))
    op = OperatorState(v_max=v_max, stow_rad=stow, travel_rad=travel,
                       lead_deg=righting_lead_deg)

    # The four-bar solver, only when the model actually has the mechanism.
    # `apply_pose` is handed a callable rather than a config path so that
    # `hw/telemetry.py` stays free of geometry -- it knows how to write joints,
    # not where the links are.
    swing_pose = None
    if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                         "swing_crank_joint") >= 0:
        if isinstance(cfg_path, dict):
            solver = SwingLinkageSolver(cfg_path,
                                        params["omni_wheel"]["outer_radius"])
        else:
            with open(cfg_path) as fh:
                solver = SwingLinkageSolver(yaml.safe_load(fh),
                                            params["omni_wheel"]["outer_radius"])

        def swing_pose(servo_rad, _s=solver, _z=stow, _g=r_sign):
            """Servo angle -> every joint in the loop.

            SAYS SO WHEN THE SERVO IS OUTSIDE THE DESIGN STROKE, because this
            crank turns all the way round: a servo sitting at 0 instead of the
            180 stow is -180 deg of travel, the loop still closes there, and
            what gets drawn is a real pose of a mechanism that can never be
            COMMANDED to it. It reads as a different machine -- which is
            exactly how it was first reported. Warned once per excursion
            rather than per frame, and still drawn, because hiding it would
            replace a confusing picture with a frozen one.
            """
            t = (float(servo_rad) - _z) * _g
            over = abs(t) > _s.travel_max > 0
            if over != box["off_stroke"]:
                box["off_stroke"] = over
                if over:
                    print(f"  servo {np.rad2deg(float(servo_rad)):.1f}° is "
                          f"{np.rad2deg(abs(t)):.1f}° from stow, past the "
                          f"±{np.rad2deg(_s.travel_max):.1f}° stroke — the "
                          "linkage is drawn in a pose it cannot be driven to")
                else:
                    print("  servo back inside the stroke")
            return _s.pose(t)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    # Resolved off the frame loop: sendto((name, port)) resolved the name
    # every frame, 5 s each for a .local name nobody answers (BikeAddress).
    addr = BikeAddress(host, port)
    link = None if frame_stats is None else _LinkStats(frame_stats)

    tel: dict = {}
    # --heading-offset: the DRAWN world turned, nothing sent. Fixed for the
    # session -- turning it mid-run would swing the floor and the path under
    # a bike that had not moved.
    heading_off = float(np.deg2rad(heading_offset_deg))
    if heading_off:
        print(f"heading offset {heading_offset_deg:+.1f} deg: the bike's yaw "
              f"0 is drawn at {heading_offset_deg:+.1f} deg")
    box = {"t_tel": 0.0, "shaft": (0.0, 0.0), "t_tx": 0.0, "t_frame": 0.0,
           "checked": False, "seen": 0, "said": False,
           "off_stroke": False, "fresh": False,
           "t_hud": 0.0, "hud": None, "log_seq": 0}
    # WHERE THE RENDER CALLS (0, 0). `pos` in the packet is the bike's own
    # dead-reckoned position and drifts without bound, which is worth WATCHING
    # -- the drift IS the odometry error, made visible -- right up until the
    # bike has wandered out of frame. `0` re-centres once; `p` pins it there
    # every frame.
    origin = [0.0, 0.0]
    pinned = [False]
    m_ref = [model]

    floor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    floor_was = (int(model.geom_matid[floor_id]),
                 model.geom_rgba[floor_id].copy()) if floor_id >= 0 else None

    def set_floor_plain(m, plain: bool) -> None:
        """Drop the floor's CHECKERBOARD in pinned mode, not just the overlay
        grid.

        Two different grids sit on that floor and only one of them was being
        hidden: `_overlay`'s faint drawn grid, and the plane's own checker
        TEXTURE, which comes from its material. Hiding the fainter one and
        leaving the loud one made `p` look like it barely did anything.

        The texture is the whole point in free mode -- it is what makes the
        drift legible as motion. Pinned, it is a moving reference under a
        bike that cannot move, which is actively misleading, so the floor goes
        flat rather than invisible: a bike over nothing reads as floating.
        """
        if floor_was is None:
            return
        m.geom_matid[floor_id] = -1 if plain else floor_was[0]
        m.geom_rgba[floor_id] = ([0.32, 0.34, 0.36, 1.0] if plain
                                 else floor_was[1])
    keys = _KeyState()
    cam_dirty = [False]          # set by the zoom keys; see apply_camera
    ax_v, ax_psi, ax_lat = _Axis(), _Axis(), _Axis()
    v_lat = [0.0]
    announced = [False]
    lead_armed = [True]

    def lead_now():
        """Signed lead of the commanded heading over the BIKE's, +-180.

        The mirror can compute this for real, which the terminal station never
        could: `psi` is measured on the bike and arrives in every packet.
        Falls back to zero lead before the first packet, which leaves the clamp
        inert rather than blocking a command against a heading we do not know.
        """
        actual = tel.get("psi")
        if actual is None or op.psi is None:
            return 0.0
        d = op.psi - float(actual)
        return float(np.arctan2(np.sin(d), np.cos(d)))

    def turn(delta, clamp=True):
        """Teleop's `turn`, verbatim in behaviour -- see its docstring there.

        THE PART THAT WAS WRONG HERE FIRST TIME: the clamp must only block the
        direction that GROWS the lead. Blocking both freezes the heading
        command as soon as it leaves the band, with no way back, which is
        exactly the "heading command does nothing" symptom -- and it can leave
        the band without any key being pressed at all, because the BIKE moves.
        A snap disarms the clamp until the bike catches up, since a commanded
        90/180 is meant to lead.
        """
        if op.psi is None:                  # the bike has not said where it points
            return
        if clamp and lead_blocks(delta, lead_now(), lead_armed[0]):
            return
        if not clamp:
            lead_armed[0] = False
        op.psi = _wrap(op.psi + delta)

    def on_key(k):
        now = time.perf_counter()
        if k in (265, 264):
            ax_v.press(now, 1 if k == 265 else -1)
        elif k in (263, 262):
            ax_psi.press(now, 1 if k == 263 else -1)
        elif k in (ord("1"), ord("3")):
            ax_lat.press(now, 1 if k == ord("1") else -1)
        elif k == ord("O"):
            # `o` for origin, NOT `0`. THE DIGITS ARE NOT FREE: MuJoCo's viewer
            # binds 0-5 to geom-group visibility, and group 0 is where almost
            # every geom lives -- so `0` blanked the window. The binding table
            # quoted further up does not list them, which is why this looked
            # safe; it lists the SIMULATION bindings, and a group toggle is
            # view state, so it stays live under launch_passive. Letters do
            # work (verified on the real viewer), digits 0-5 do not.
            got = T.turned_for_display(tel, heading_off).get("pos")
            if got:
                origin[0], origin[1] = float(got[0]), float(got[1])
            return
        elif k == ord("P"):
            pinned[0] = not pinned[0]
            set_floor_plain(m_ref[0], pinned[0])
            print("position: " + ("PINNED at the origin — the odometry drift "
                                  "is no longer visible"
                                  if pinned[0] else
                                  "free — the bike walks by its own odometry, "
                                  "drift included"))
            return
        elif k in _KEYS_SLOWER or k in _KEYS_FASTER:
            # Reuse teleop's zoom keys rather than inventing a pair: `-`/`_`
            # out, `=`/`+` in. The viewer owns the scroll wheel and [ ] cycle
            # its cameras, so these are what is left.
            cam_dist[0] = float(np.clip(
                cam_dist[0] * (1.25 if k in _KEYS_SLOWER else 0.8), 0.25, 6.0))
            cam_dirty[0] = True
            return
        elif k in (ord("6"), ord("7"), ord("8")):
            # Heading snaps, teleop's own bindings: +90 / -90 / 180. They pass
            # clamp=False because a snap is MEANT to lead -- that is the whole
            # gesture -- and `turn` disarms the lead clamp until the bike has
            # caught up.
            turn({ord("6"): np.pi / 2, ord("7"): -np.pi / 2,
                  ord("8"): np.pi}[k], clamp=False)
            return
        name = MIRROR_KEYS.get(k)
        if name in ("UP", "DOWN", "LEFT", "RIGHT"):
            return          # the ramps own these; a discrete step is applied below
        if name is not None:
            if name in ("9", "4") and op.sitting:
                print("  busy: the bike's lie-down / get-up owns the wings")
            op.key(name)
            if name in ("LIE_DOWN", "GET_UP", "PARK"):
                # The bike says what it did (or why not) in its event log.
                v_lat[0] = 0.0
                ax_v.clear()
                ax_lat.clear()
                print("lie down sent — the bike runs it; 9/4 / triggers take "
                      "the wings back once it is lying"
                      if name == "LIE_DOWN" else
                      "park sent — the bike stops PROPPED on the blade, drives "
                      "limp; Enter / Y hands it back (within 15°)"
                      if name == "PARK" else
                      "get up sent — the bike stops PROPPED on a blade, drives "
                      "limp; Enter / Y hands it to the policy")
            if name == "LEAD":
                print("righting goal lead: " + (
                    "no limit" if op.lead is None
                    else f"{np.degrees(op.lead):.0f}° ahead of the crank"))
            if name == "BACKSPACE":
                print("DISENGAGE sent — policy out, its servos limp, righting "
                      "servo holding; Enter / Y engages again")
            if name in ("r", "ENTER"):
                # CONSENT IS STICKY, and that is the part worth saying out
                # loud: `FallGuard` stores it and spends it the moment the
                # bike is back inside the window, so pressing r while it is
                # still on its side is not wasted -- it just does not look
                # like it did anything. The bike must be under REARM_ROLL_DEG
                # (12) and settled for the dwell before the policy comes back.
                print("engage requested — the bike takes it when it is "
                      "under 12° and still for 0.2 s")
            if name in (" ", "/"):
                v_lat[0] = 0.0
                ax_v.clear()
                ax_lat.clear()

    def drain():
        """Take the NEWEST telemetry waiting and throw the rest away.

        A mirror that worked through a backlog would render the past. Same
        argument as `ahrs.parse_frame` returning the newest frame in the
        buffer rather than the oldest.
        """
        nonlocal tel
        got = None
        while True:
            try:
                got = sock.recv(65535)
            except BlockingIOError:
                break
            except OSError:
                break
        if got is None:
            return
        try:
            new = json.loads(got.decode())
        except ValueError:
            return
        if not new:
            return                          # the bike is up, the loop is not
        if not box["checked"]:
            T.check_version(new)            # raises on a stale deploy
            box["checked"] = True
        tel = new
        box["fresh"] = True
        if link is not None:
            link.packet(time.perf_counter())
        # WHAT THE BIKE SAYS, printed once each (telemetry.EventLog). This used
        # to watch `state` change and compose its own message -- a second copy
        # of a decision the bike already made. The bike is the authority; the
        # station repeats it.
        msgs, box["log_seq"] = T.new_messages(tel, box["log_seq"])
        for _seq, kind, text in msgs:
            print(f"bike [{kind}]: {text}")
        op.sync(tel)
        box["t_tel"] = time.perf_counter()
        box["seen"] += 1
        if not box["said"]:
            box["said"] = True
            print(f"telemetry up: schema v{tel.get('v')}, "
                  f"state {tel.get('state')}, qos {tel.get('qos')}")

    def ramps(dt):
        """teleop's `apply`, on a WALL clock and without a local controller.

        The constants are teleop's own -- imported by being in this module --
        so "the same as the simulator" is true by construction rather than by
        two lists agreeing.
        """
        now = time.perf_counter()
        keys.poll(now)
        if keys.confirmed and not announced[0]:
            announced[0] = True
            print(f"hold-to-drive active (via {keys.source})")
        if keys.available and keys.confirmed:
            ramp_v = ax_v.physical_hold(keys.down("up"), keys.down("down"))
            ramp_psi = ax_psi.physical_hold(keys.down("left"), keys.down("right"))
            ramp_lat = ax_lat.physical_hold(keys.down("crab_left"),
                                            keys.down("crab_right"))
            coasting, coasting_lat = ramp_v == 0, ramp_lat == 0
        else:
            ramp_v = ax_v.dir if ax_v.ramping(now) else 0
            ramp_psi = ax_psi.dir if ax_psi.ramping(now) else 0
            ramp_lat = ax_lat.dir if ax_lat.ramping(now) else 0
            coasting = ramp_v == 0 and ax_v.released(now)
            coasting_lat = ramp_lat == 0 and ax_lat.released(now)

        if ramp_v:
            v = op.v
            v += (ramp_v * (_BRAKE if v * ramp_v < -1e-9
                            else (_ACCEL if ramp_v > 0 else _ACCEL_REV))) * dt
            op.v = float(np.clip(v, -v_max, v_max))
        elif coasting:
            op.v = float(op.v - np.sign(op.v) * min(abs(op.v), _DECAY * dt))

        lat_max = 0.4 * v_max
        if ramp_lat:
            rate = _BRAKE if v_lat[0] * ramp_lat < -1e-9 else _ACCEL
            v_lat[0] = float(np.clip(v_lat[0] + ramp_lat * rate * dt,
                                     -lat_max, lat_max))
        elif coasting_lat:
            v_lat[0] = float(v_lat[0] - np.sign(v_lat[0])
                             * min(abs(v_lat[0]), _DECAY * dt))

        # Re-arm the clamp once the bike has caught up, exactly as teleop's
        # `apply` does -- so a snap's deliberate lead stops being special the
        # moment it is no longer a lead.
        if not lead_armed[0] and abs(lead_now()) <= _LEAD_MAX:
            lead_armed[0] = True
        if ramp_psi:
            turn(ramp_psi * _TURN_RATE * dt)

    padin = _open_pad(MIRROR_PAD_KEYS, pad)
    awake = _keep_awake()
    if awake is not None:
        print("keeping the Mac and its display awake while the mirror runs "
              "(caffeinate)")
    pad_rate = np.deg2rad(float(pad_righting_dps))

    def pad_frame(dt):
        """The pad, after the keyboard's ramps: buttons through `on_key`,
        sticks as absolute commands while deflected, and the triggers as the
        righting servo's DIRECT control -- RT - LT slews its goal at up to
        `pad_righting_dps`, starting from where the servo IS (its encoder),
        and stops where it is the moment they are released. The servo is in
        current-based position mode, so `[` / `]` (LB / RB) still cap how
        hard it pushes on the way."""
        padin.dispatch(on_key)
        vel, ft = padin.drive()
        if vel is not None:
            op.v = float(np.clip(vel[0] * v_max, -v_max, v_max))
            v_lat[0] = float(vel[1] * 0.4 * v_max)
        if ft:
            turn(ft * _TURN_RATE * dt)
        tr = padin.triggers()
        if tr:
            got = tel.get("righting_pos")
            op.slew_righting(tr * pad_rate * dt,
                             measured=None if got is None else float(got))

    def frame(m, d):
        wall = time.perf_counter()
        dt = min(0.1, wall - box["t_frame"]) if box["t_frame"] else 1 / 60.0
        box["t_frame"] = wall
        box["fresh"] = False
        drain()
        if link is not None:
            link.frame(time.perf_counter(), box["fresh"], box["t_tel"])
        if tel:
            shown = T.turned_for_display(tel, heading_off)
            box["shaft"] = T.apply_pose(m, d, shown, adr, params,
                                        shaft_angle=box["shaft"], rest_z=rest_z,
                                        dt=dt, swing_pose=swing_pose)
            # AFTER apply_pose and before mj_forward. Only x/y move, so the
            # wheel grounding it just did is untouched.
            got = shown.get("pos")
            if got:
                if pinned[0]:
                    origin[0], origin[1] = float(got[0]), float(got[1])
                d.qpos[0] = float(got[0]) - origin[0]
                d.qpos[1] = float(got[1]) - origin[1]
        mujoco.mj_forward(m, d)
        apply_camera()
        hud(wall)
        ramps(dt)
        if padin is not None:
            pad_frame(dt)
        # EVERY RENDERED FRAME, capped at 100 Hz. The gate used to be 50 Hz,
        # and against 60 fps frames that meant EVERY OTHER frame -- 16.7 ms
        # is short of 20 ms -- so the bike saw 30.0 commands/s (measured from
        # the record's link_age), not the 50 this said. Tied to the frame on
        # purpose: a window that stops rendering is an operator who has
        # stopped seeing, and the heartbeat should stop with it.
        if wall - box["t_tx"] >= 1.0 / 100.0:
            box["t_tx"] = wall
            pkt = op.packet()
            # The velocity command is a world-frame VECTOR, so a crab is just a
            # course off the commanded heading -- the same resolution
            # `set_command_polar` does in the simulator.
            speed, course = float(np.hypot(op.v, v_lat[0])), float(
                np.arctan2(v_lat[0], op.v))
            th = (op.psi or 0.0) + course
            pkt["v_cmd_world"] = [speed * np.cos(th), speed * np.sin(th)]
            try:
                if addr.dest is not None:
                    sock.sendto(T.encode_command(pkt), addr.dest)
            except OSError:
                pass
        if op.quit:
            raise SystemExit("q — station stopped; the bike torques off in ~1 s")

    def hud(wall):
        """The readout (`telemetry.status_text`), at most 4 Hz and only when
        it CHANGED. `set_texts` hands the text to the render thread, so it is
        the same kind of cost `apply_camera` documents: not free, and there is
        nothing a human reads at 60 Hz. Hardware errors reach the terminal
        through the bike's own log (see `drain`), not from here."""
        v = view[0]
        if v is None or wall - box["t_hud"] < 0.25:
            return
        box["t_hud"] = wall
        # Before telemetry, and once it stops: a link line that moves and
        # the command being sent, so the window visibly takes input.
        lk = T.link_text(host, addr.dest,
                         wall - box["t_tel"] if box["seen"] else None, wall,
                         (op.v, v_lat[0], op.psi))
        st = T.status_text(tel, (stow, r_sign)) if tel else ("", "")
        text = tuple("\n".join(x for x in pair if x) for pair in zip(lk, st))
        if text != box["hud"]:
            box["hud"] = text
            v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_100,
                         mujoco.mjtGridPos.mjGRID_TOPLEFT, *text))

    def draw(scn, m, d):
        shown = T.turned_for_display(tel, heading_off)
        cmd = (float(shown.get("cmd_psi", 0.0)),
               np.asarray(shown.get("cmd_v_world", (0.0, 0.0)), float))
        # `on` is a one-element list in teleop so a key can toggle it; the
        # mirror has no reason to hide the dial, which is the whole point.
        # The floor grid is a WORLD reference, and in pinned mode there is no
        # world motion left for it to reference -- it would sit still under a
        # bike that is also sitting still and read as though nothing worked.
        _overlay(scn, m, d, None, [True], v_max, grid=not pinned[0], command=cmd)

    intro = (f"\n  MIRRORING {host}:{port} — this is the real bike, not a "
             "simulation. Nothing here\n  is stepped: every pose comes off "
             "the wire, and what the bike does not\n  know (ride height, the "
             "front wheel, world position) is DRAWN.\n"
             "  arrows drive (hold to ramp) · 1/3 crab · / stop and re-aim\n"
             "  6/7/8 snap heading +90/-90/180 · -/= zoom out/in\n"
             "  o re-centre · p pin at centre (and flatten the floor)\n"
             "  9/4 righting servo · [ ] its current · End its lead · q quit\n"
             "  ENTER engage (and re-arm) · BACKSPACE disengage — the bike "
             "starts in STANDBY\n"
             "  PageDown lie down · PageUp get up (fn+down / fn+up on a Mac)\n"
             + ("  PAD: left stick drive/crab · right stick turn · LB/RB snap "
                "L/R · Back 180\n       A re-aim · Y engage · B disengage · "
                "X lie down · Start get up · RT-LT slew the "
                "righting servo\n       d-pad up get up · down lie down · "
                "left park · right step the crank's lead\n"
                if padin else "")
             + ("  wings DRAWN from the servo's measured angle — check "
                "against the real\n  mechanism: righting_sign is still TBD "
                "(which wing drops)\n" if swing_pose else "") +
             "  green tick = commanded heading · cyan = actual")
    started = [False]
    view = [None]
    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    cam_dist = [0.9]

    def on_start(v):
        started[0] = True
        view[0] = v
        # TRACKING, and closer than teleop's 1.6. The mirror's bike barely
        # travels -- and what travel it has is `pos`, dead-reckoned from
        # odometry, which drifts -- so a world-fixed camera would either be
        # zoomed out to nothing or lose the bike entirely. Tracking makes the
        # tight framing safe either way, and 0.9 m fills the window with the
        # thing being watched. `-` / `=` zoom, since the mouse wheel belongs to
        # the viewer.
        with v.lock():
            v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            v.cam.trackbodyid = chassis_id
            v.cam.azimuth, v.cam.elevation = 135.0, -20.0
            v.cam.distance = cam_dist[0]

    def apply_camera():
        """Push a ZOOM CHANGE to the camera. Nothing to do on a normal frame.

        THE FLAG IS THE WHOLE POINT, and it is not a micro-optimisation.
        `v.lock()` is the viewer's own mutex, held by the render thread while
        it renders; taking it costs a wait, not a few instructions. This used
        to be unconditional, so every mirror frame took that mutex TWICE --
        here and inside `viewer.sync()` -- merely to compare one float that
        changes only when someone presses `-` or `=`.

        Teleop does not do this: its camera defaults to `free`, whose
        `apply_camera` returns before any lock, which is why chugging was
        reported in the mirror and not in teleop. (Teleop's follow/overhead
        modes DO lock every frame, and have to -- they recompute azimuth from
        the bike's yaw. This camera is fixed-azimuth tracking, set once in
        `on_start`, so there is genuinely nothing to push.)
        """
        v = view[0]
        if v is None or not cam_dirty[0]:
            return
        cam_dirty[0] = False
        with v.lock():
            v.cam.distance = cam_dist[0]

    try:
        mirror_loop(model, data, frame, on_key, intro, "aow_sim.run_drive",
                    draw=draw, show_ui=show_ui, on_start=on_start,
                    stats=None if frame_stats is None
                    else FrameStats(frame_stats))
    finally:
        sock.close()
        addr.close()
        if padin is not None:
            padin.pad.close()
        if awake is not None:
            awake.terminate()
        # Only when the viewer actually came up. Printing "mirror stopped" after
        # launch_passive refused (the mjpython hint) reads as though it ran and
        # buries the one line that says what to do.
        if started[0]:
            print(f"\nmirror stopped after {box['seen']} telemetry packets")


def _teleop(model, params, eq_qpos, hockey=False, general=None,
            show_ui=False, wings=False, linkage=False, swing=False,
            righting_ideal=False, linkage_friction=True, record=None,
            slowmo_x=1.0, odometry=False, odometry_encoder="counts",
            ahrs="none", ahrs_tau=None, steer_rate="auto", design=None,
            drivetrain_base=None,
            servo_gains=None, drivetrain_source="", frame_stats=None,
            start_lqr=False, rig=None, crab_max_override=None,
            verbose=False, auto_up=True, plays=(), style_ungated=False,
            zero_diff=False, pad=False, pad_righting_dps=PAD_RIGHTING_DPS, bare=False,
            righting_lead_deg=RIGHTING_LEAD_DEG):
    from .interactive import FrameStats, teleop_loop

    from . import policy_menu

    # Which always-on policy to drive with: --general wins, else the config's
    # control.general_move, else the trainer's default export name. A LIST
    # because the TAB menu rebinds it live — this is the startup choice, not
    # the session's.
    gen_name = [general or params["control"].get("general_move", "general_rl")]
    # cursor/entries are rebuilt on every open, so a policy exported from
    # another terminal mid-session shows up without restarting teleop.
    # ONBOARD ESTIMATE INSTEAD OF TRUTH. Off by default: every controller in
    # sim has always read MuJoCo ground truth, and silently changing that would
    # make every recorded comparison incomparable.
    ahrs_model = None
    if ahrs != "none":
        from .sim_ahrs import (FILTER_ACC_D0_G, FILTER_TAU_MOTION_S, FILTER_TAU_REST_S,
                               ORIENT_RMS_DEG, SimAhrs, level_tau_orient_s)
        tau = level_tau_orient_s(ahrs) if ahrs_tau is None else ahrs_tau
        ahrs_model = SimAhrs(model, params, level=ahrs, tau_orient_s=tau)
        r, _p, y = ORIENT_RMS_DEG[ahrs]
        # Print the tau ACTUALLY IN FORCE and call it a guess only when it is
        # the default: a policy trained at one tau and flown at another gives
        # back gain, and a banner that names the wrong one hides exactly that.
        why = ("the level's own, measured on the part"
               if ahrs_tau is None else "from --ahrs-tau")
        if not verbose:
            pass
        elif ahrs == "tm151_filter":
            print(f"AHRS MODEL (tm151_filter): the part's own complementary "
                  f"filter on its own gyro and\n  accelerometer (the chip, ~1 cm "
                  f"off the site), tau {FILTER_TAU_REST_S:g} s still -> "
                  f"{FILTER_TAU_MOTION_S:g} s turning, the accelerometer weighted down off 1 g "
                  f"(half at {FILTER_ACC_D0_G:g} g),\n  plus {r} deg RMS of "
                  f"wander at {tau:g} s ({why}); yaw {y} deg. Error grows with "
                  f"what the\n  sensor FEELS -- hard turns and sustained "
                  f"acceleration read as lean.")
        else:
            print(f"AHRS ERROR MODEL ({ahrs}): roll/pitch {r} deg RMS, yaw {y} deg,"
                  f"\n  on the ATTITUDE the controller reads. The bike holds "
                  f"0.2-3.3 deg of roll, so this is the same size as the signal.\n"
                  f"  Orientation error correlation time is {tau:g} s ({why}) -- "
                  f"the RMS above\n  is what you will feel; the correlation time "
                  f"measurably is not.")
    odo = None
    if odometry:
        from .sim_odometry import SimOdometry
        odo = SimOdometry(model, params, mode=odometry,
                          encoder=odometry_encoder, ahrs=ahrs_model)
        which = {
            "front": "hw/odometry.py's estimate as the Pi runs it today",
            "blend": "the EXPERIMENTAL speed-aware front+roller blend",
            "lon_only": "an ESTIMATED v_lon with TRUE v_lat (expect it to feel "
                        "close to normal)",
            "lat_only": "a TRUE v_lon with ESTIMATED v_lat (expect it to fall)",
        }[odometry]
        enc = {
            "counts": (f"quantised to 4096 counts/rev and filtered through "
                       f"RateFilter at {odo.odo_hz:g} Hz, as the Pi reads them "
                       f"-- one count is 0.236 mm at the wheel"),
            "ideal": ("INSTANTANEOUS joint velocity -- no quantisation, no "
                      "lag. Optimistic, and what the policies trained on"),
        }[odometry_encoder]
        if verbose:
            print(f"ODOMETRY IN THE LOOP ({odometry}, encoder={odometry_encoder}): "
                  f"driving on {which},\n  rebuilt from the simulated encoders and "
                  f"AHRS. Physics still uses the truth.\n  Encoders: {enc}.\n"
                  "  Still no gyro bias and no accelerometer noise, so this remains "
                  "kinder than the real bike.")

    # THE STEER RATE, as the Pi forms it. Always ticking, so switching it on
    # mid-session (a policy swap under `auto`) does not difference against a
    # stale count; it only REPLACES the controller's qvel when active.
    from contextlib import ExitStack

    from .sim_odometry import SimSteerRate
    steer_est = SimSteerRate(model, params, encoder="counts")
    steer_shown = [None]

    def steer_rate_source():
        if steer_rate != "auto":
            return steer_rate
        if c.mode == "general" and getattr(c, "_gen", None) is not None:
            return str(getattr(c._gen, "steer_rate_encoder", "joint"))
        return "joint"

    menu = {"open": False, "cursor": 0, "entries": []}
    data = _fresh(model, eq_qpos)
    c = DriveController(params, model, design=design)
    c.reset(model, data)
    c.style_ungated = bool(style_ungated)
    c.zero_diff = bool(zero_diff)
    from .drivetrain_model import (KEY, DrivetrainSim, base_params, describe,
                                   teleop_overlay)
    # Lists because a menu swap REPLACES them: the model stays, the firmware
    # numbers follow the policy (drivetrain_model.teleop_overlay). `plant` is
    # what the digest check judges a policy against.
    drive_sim = [DrivetrainSim.attach(model, params)]
    plant = [params]
    drivetrain_said = [None]
    if KEY in params:
        gains_rule = ("PINNED by --servo-gains or the --params variant"
                      if servo_gains else
                      "follow the policy picked from the menu")
        print(f"DETAILED DRIVETRAIN {drivetrain_source}: {describe(params)}.\n"
              f"  Structure is compiled for the session; firmware gains "
              f"{gains_rule}.")
    c._odometry_active = odo is not None
    c._ahrs_active = ahrs_model is not None
    c._drivetrain_active = "drivetrain_model" in params
    pending = []
    # `v` is the operator's speed INTENT and `psi` the absolute commanded
    # heading; the controller (or policy) still rate-limits how it gets there.
    # `want_general` is the operator's intent, not the controller's state:
    # the viewer's reset (and any auto-reset on time rewind) drops
    # DriveController back to line mode, so the intent has to live out here
    # to be re-applied. See `ensure_mode`.
    # `v` is the operator's longitudinal speed INTENT, `v_lat` the sideways
    # (crab) one -- the rear omni decouples travel direction from heading, and
    # the general policy takes a velocity VECTOR, so crab is a first-class
    # command rather than a maneuver.
    state = {"v": 0.0, "v_lat": 0.0, "psi": c._psi, "psi_sent": c._psi,
             "want_general": not start_lqr}
    overlay_on = [True]
    trail = []                 # (t, x, y) history for the red path trace
    # -- session recorder ---------------------------------------------------
    # Two streams, because a teleop session is two different things. `rows` is
    # the CONTINUOUS one, sampled at the control rate: what was asked for and
    # what the bike did. `events` is the DISCRETE one: every key, with the time
    # it landed. Reviewing "180 flips faster than the heading can settle" needs
    # both -- the row stream shows the heading never converging, and only the
    # event stream shows that is because another snap arrived first.
    rec = {"rows": [], "events": [], "t_last": -1.0} if record else None
    # Seconds of SOLID history; 0 = pen up (stop drawing, keep what is drawn),
    # inf = never expires. [ and ] step through it.
    trail_levels = [0.0, 2.0, 4.0, 10.0, float("inf")]
    trail_level = [1]          # index; default 2 s
    # The spawn dial. ENTER opens it; inside, the arrows and 6/7/8 set the
    # heading the bike will respawn facing, - and = pick the floor tilt, and
    # BACKSPACE commits. Modal because almost no key is free (the viewer owns
    # the letters, the brackets, the backtick, Esc, Space, Tab and F1-F5), and
    # because picking a spawn is a different activity from driving -- the same
    # argument the policy menu already makes for swallowing the keyboard.
    # The UNTOUCHED spawn pose, so the tilt lift below is always computed from
    # the original height rather than compounding on itself.
    qpos0_base = model.qpos0.copy()

    def sync_spawn_qpos0(m, heading, floor_idx):
        """Write the chosen spawn pose into `model.qpos0`.

        STOP CORRECTING THE VIEWER'S RESET, CHANGE WHAT IT RESETS TO. Backspace
        is MuJoCo's own key and `key_callback` returns None, so there is no way
        to consume it -- the viewer resets to `qpos0` on its own thread and can
        DRAW that frame before our physics thread has run at all. Every earlier
        attempt here was a faster correction after the fact (a re-assert
        window, a draw-time re-assert, applying in the same step, restoring
        from the rewind detector) and each only narrowed the window.

        `mj_resetData` copies `qpos0`, so putting the heading THERE means the
        viewer's own reset produces the pose we want. There is nothing left to
        race: the first frame after backspace is already correct.
        """
        if rig is not None:
            # On the floor rig the dial's heading is the ARM's yaw: the whole
            # rig swings round its yaw axis and the chassis goes where the rig
            # then holds it. Turning the chassis alone would leave the weld
            # hundreds of mm out and the solver resetting itself every step.
            from .floor_rig import qpos_for
            m.qpos0[:] = qpos_for(m, heading, base=qpos0_base)
            return
        m.qpos0[:7] = qpos0_base[:7]
        q = np.array([np.cos(heading / 2), 0.0, 0.0, np.sin(heading / 2)])
        n = floor_normal_of(m, floor_idx)
        if float(np.linalg.norm(n[:2])) > 1e-9:
            ang = float(np.arccos(float(np.clip(n[2], -1.0, 1.0))))
            axis = np.array([-n[1], n[0], 0.0])
            axis /= np.linalg.norm(axis)
            q_tilt = np.array([np.cos(ang / 2), *(np.sin(ang / 2) * axis)])
            out = np.zeros(4)
            mujoco.mju_mulQuat(out, q_tilt, q)
            q = out
            m.qpos0[2] = float(qpos0_base[2]) / max(np.cos(ang), 1e-6)
        m.qpos0[3:7] = q

    spawn = {"open": False, "heading": 0.0, "floor": 0}
    pending_respawn = [None]
    last_floor = [0]           # so only a CHANGE of tilt prints
    paused = [False]           # read live by teleop_loop; ENTER toggles it
    spawn_clock = [time.perf_counter()]
    # free = the viewer's own mouse camera; follow = chase from behind;
    # overhead = plan view; wheel = broadside on the rear wheel, with roller
    # stripes and a 25 mm ground grid, for reading what the rear contact is
    # actually doing (the same framing wheel_slowmo.py renders offline).
    # Every tracked mode needs a floor grid to be legible, since a tracked
    # camera holds the bike still in frame.
    slowmo = [max(1e-3, float(slowmo_x))]
    _TIME_SCALE[0] = slowmo[0]
    slowmo_shown = [None]        # last value pushed to the viewer overlay
    pelt_speed, pelt_side = [_PELT_SPEED], [1.0]   # ball throw, alternating sides
    cam_mode = ["free"]
    cam_free_pending = [False]   # re-frame free view on the switch INTO it
    lead_armed = [True]          # heading lead clamp; a snap disarms it
    # Viewer-reset (backspace) detection, the same rewind test the trail
    # uses. Acted on IMMEDIATELY -- see `ensure_mode` for why not deferred.
    t_prev = [0.0]
    view = [None]              # the viewer handle, once teleop_loop hands it over
    home_cam = [None]          # the camera the viewer OPENED with; free mode returns to it

    def on_view(v):
        """teleop_loop's handoff: keep the handle, and snapshot the viewer's
        opening camera -- MuJoCo's default free camera on the model, aimed at
        the spawn point -- so cycling back to `free` restores exactly it."""
        with v.lock():
            home_cam[0] = (v.cam.lookat.copy(), float(v.cam.distance),
                           float(v.cam.azimuth), float(v.cam.elevation))
        view[0] = v
    chassis_id = model.body("chassis").id
    hub_id = model.body("aow_hub").id
    ax_v, ax_psi, ax_lat = _Axis(), _Axis(), _Axis()
    # The spawn dial gets its OWN axis so its heading ramps exactly like
    # teleop's turn keys -- tap to nudge, hold to sweep -- without sharing
    # hold state with the one that steers the bike.
    ax_spawn = _Axis()
    keys = _KeyState()
    announced = [False]
    v_max = c.profile.v_max
    # Crab is clamped to the envelope THIS policy trained on (moves/<name>.yaml
    # carries v_lat_frac); asking for more is off-distribution. Resolved lazily
    # in apply() because the policy is not loaded until engage().
    crab_max = [0.4 * v_max if crab_max_override is None
                else crab_max_override]
    crab_warned = [None]   # policy last warned about (--crab-max), per TAB

    # -- the righting wings, when --wings built them ------------------------
    # Deliberately MANUAL and one-shot: 9 latches a target of full deploy, 0 a
    # target of stow, and the pair slews there. No auto-deploy and no auto
    # hand-off, because the whole point of driving this by hand is to watch
    # what a fallen bike actually does before deciding what should trigger.
    # The viewer only ever reports a key going DOWN, so latch-a-target is the
    # only thing that can work here -- hold-to-move would need key-up.
    # The LINKAGE drives a different joint through a different range, and the
    # units are not comparable: the geared pair is commanded in WING degrees
    # (0..deploy_deg) while the four-bar is commanded in CRANK degrees
    # (0..servo_travel_deg), with a ratio that varies 0.17..0.70 through the
    # stroke instead of being fixed. A schedule tuned for one is meaningless
    # for the other -- see the rate note below.
    wing = None
    if swing:
        # THREE positions, not two. The co-rotating pair has a signed range
        # (+-deploy about a symmetric centre), so "extend/retract" is not the
        # right verb -- 9 puts the RIGHT wing down, 7 the LEFT, 4 returns to
        # the centre V. See config/linkage/swing_wings.yaml.
        import yaml as _yaml
        from .build_model import SWING_CFG, SWING_LINKAGE_CFG, swing_poses
        # The FOUR-BAR and the geared pair are both driven by a `swing`
        # actuator through three positions, but their configs differ in shape:
        # the linkage is commanded in CRANK degrees over a signed
        # `crank_travel_deg`, the geared pair in WING degrees over `deploy_deg`
        # with a fixed reduction. Reading the wrong one silently commands the
        # wrong range.
        linkage_form = any(model.joint(j).name == "swing_crank_joint"
                           for j in range(model.njnt))
        if linkage_form:
            # The stroke the model was BUILT with: the crank actuator's range
            # is exactly `crank_travel_deg` of whichever four-bar that is (V2
            # 129.3, V1 136.6) -- reading one fixed file here commanded V1's
            # stroke on every four-bar.
            dep = float(model.actuator_ctrlrange[model.actuator("swing").id, 1])
            ratio = 1.0
            poses = None
        else:
            scfg = _yaml.safe_load(SWING_CFG.read_text())
            dep = np.deg2rad(float(scfg["deploy_deg"]))
            ratio = float(scfg["gear_ratio"])
        if not linkage_form:
            poses = swing_poses(scfg, params["omni_wheel"]["outer_radius"])
        print("swing wings: 9 steps RIGHT, 4 steps LEFT "
              "(left <-> centre <-> right; double-tap to cross)")
        for nm in (() if poses is None else ("left", "centre", "right")):
            v = poses[nm]
            print(f"   {nm:6s} {v['theta_deg']:+5.0f} deg at the wing"
                  f"   down foot {v['down_foot_z'] * 1000:5.1f} mm"
                  f"   up foot {v['up_foot_z'] * 1000:5.1f} mm")
        wing = {"aid": model.actuator("swing").id,
                "jadr": model.joint("swing_crank_joint" if linkage_form
                                    else "swing_right_joint").qposadr[0],
                "stow": 0.0, "deploy": dep, "deploy_left": -dep,
                # NO SLEW LIMIT, for either form: the step goes straight to the
                # servo, as a current-based position servo receives it (Profile
                # Velocity does not apply in mode 5). What throttles the stroke
                # is the servo itself -- Goal Current and the duty ceiling --
                # which `righting_servo.CurrentBasedPositionServo` models for the four-bar.
                "rate": float("inf"), "gear": ratio, "linkage": False,
                "swing": True, "cmd": 0.0, "target": 0.0, "pos": 0,
                "manual": False,
                "push_n": 0, "push_dir": 1.0, "push_force": 8.0,
                "push_s": 0.35, "body": model.body("chassis").id}
    elif wings or linkage:
        if linkage:
            import yaml as _yaml
            from .build_model import LINKAGE_CFG
            lcfg = _yaml.safe_load(LINKAGE_CFG.read_text())
            joint = "wing_crank_joint"
            stow_rad = 0.0
            deploy_rad = np.deg2rad(float(lcfg["stroke"]["servo_travel_deg"]))
            # CURRENT-BASED POSITION MODE, which is how the XC330 will actually
            # be driven: a position setpoint plus a goal current, moving as
            # fast as it can under that cap. There is no commanded trajectory,
            # so `rate` is effectively infinite and the current limit is the
            # only throttle. Ramping it was my invention and it was slow --
            # measured 5.2 s for a stroke the mechanism does in ~0.3 s.
            #
            # Safe here only because the four-bar SELF-LIMITS: near full
            # deployment its ratio collapses toward zero, so the wing
            # decelerates into the end pose however hard the crank is driven.
            # The geared pair has no such property and somersaults the bike
            # under the same command (0/8 falls recovered), which is why this
            # is not shared with it.
            rate, gear = float("inf"), 1.0
        else:
            wcfg = params["righting"]["wings"]
            joint = "wing_right_joint"
            stow_rad = np.deg2rad(wcfg["stow_deg"])
            deploy_rad = np.deg2rad(wcfg["deploy_deg"])
            rate, gear = 0.7, wcfg["gear_ratio"]
        if linkage:
            # Goal current, from the linkage config rather than a literal --
            # it is the only throttle on the stroke, and it moved once already
            # (0.40 -> 0.66) when the roof derivation was fixed. A number that
            # tracks a measurement belongs next to the measurement.
            cap = float(lcfg["stroke"]["goal_current_nm"])
            model.actuator_forcerange[model.actuator("wings").id] = [-cap, cap]
        wing = {"aid": model.actuator("wings").id,
                "jadr": model.joint(joint).qposadr[0],
                "stow": stow_rad, "deploy": deploy_rad,
                "rate": rate, "gear": gear, "linkage": linkage,
                "cmd": stow_rad, "target": stow_rad,
                # A repeatable shove, so knocking the bike over is one key
                # rather than a mouse gesture. Same lateral force pulse
                # analysis/mechanism/self_righting.py falls the bike with; 8 N for 0.35 s
                # is comfortably past the recoverable set at any speed.
                # Set the moment 9 or 4 is pressed: the operator has taken
                # the wings back from a policy that drives them. Without this
                # a wing-driving policy owns the channel unconditionally, so
                # the manual keys do nothing -- and a bike that has flipped
                # cannot be righted by hand, because the policy has never seen
                # a fallen state and just holds whatever it holds.
                "manual": False,
                "push_n": 0, "push_dir": 1.0, "push_force": 8.0,
                "push_s": 0.35, "body": model.body("chassis").id}

    # THE FOUR-BAR'S SERVO FIRMWARE: current-based position mode with its duty
    # ceiling, instead of the bare PD + clip (see righting_servo.py). Starts at
    # the cap the linkage config specifies, which `_add_swing_linkage` has
    # already put in the actuator's forcerange -- not at the bike's
    # `righting_current`, which is untuned and too low to lift. [ and ] move it
    # in Goal Current counts, as the ground station does.
    crank_servo = None
    if wing is not None and wing.get("swing") and not righting_ideal:
        from .righting_servo import CurrentBasedPositionServo
        crank_servo = CurrentBasedPositionServo.attach(
            model, params,
            torque_nm=float(model.actuator_forcerange[wing["aid"], 1]),
            at_output=True, linkage_friction=linkage_friction)
        if crank_servo is not None:
            fr = crank_servo.friction
            print("linkage friction: " + (
                f"ON, {fr.base * 1e3:.0f} + {fr.base_q2 * 1e3:.1f} theta^2 mN.m at the "
                f"crank ({(fr.base + fr.base_q2 * np.radians(129.3) ** 2) * 1e3:.0f} "
                f"at 129.3 deg), under the gearbox's"
                if fr.base or fr.base_q2 else
                "OFF (--no-linkage-friction): gearbox friction only"))
            print(f"righting servo: current-based position (mode 5), "
                  f"Goal Current {crank_servo.goal_current} "
                  f"counts ({crank_servo.cap_nm:.2f} N.m motor at stall, "
                  f"{crank_servo.output_nm:.2f} at the crank moving), 12 V   "
                  f"[ / ] +-{_CURRENT_STEP} counts"
                  f"   (the bike's righting_current is "
                  f"{params['control']['onboard']['righting_current']})")

    # LIE DOWN / GET UP on the swing module (control/swing_sit.py). Only with
    # the servo model: the sequence leans on its Goal Current (limp at the end
    # of the lie-down) and was tuned against it (analysis/moves/swing_sit.py).
    # PageDown lies down, PageUp gets up; after a fall it gets up by itself
    # unless --no-auto-up. A deliberate lie-down stays down until PageUp.
    sit = None
    sit_ctx = {"gc": None, "steer": None, "off": False, "said": "riding"}
    if crank_servo is not None:
        from .control.swing_sit import SwingSit
        sit = SwingSit(wing["deploy"])
        print("lie down / get up: PageDown / PageUp (fn+down / fn+up on a Mac)"
              + ("; gets up by itself after a fall" if auto_up else
                 "; auto-up OFF (--no-auto-up)"))
        print("standby (policy off, steer straight, drives torque off; get "
              "up by hand on RT-LT): Delete (fn+Backspace) / d-pad left")

    # TIMED COMMAND PLAYS (control/command_play.py): End plays the next one,
    # general mode only; any driving key hands the command back.
    from .control.command_play import load_play
    play = {"list": [load_play(f) for f in plays], "i": 0, "cur": None,
            "t0": 0.0, "psi0": 0.0}
    m_play = [model]
    for pl in play["list"]:
        top = float(np.max(np.abs(pl.cmd[:, 0])))
        print(f"play {pl.name}: {pl.duration:.2f} s, {len(pl.t)} keys"
              + (f"  (peak {top:.2f} m/s, CLIPPED to v_max {v_max:.2f})"
                 if top > v_max + 1e-9 else ""))
    if play["list"]:
        print("  End (fn+right on a Mac) plays the next; a driving key aborts")

    def play_start(d):
        if c.mode != "general":
            print("plays drive the general policy; engage it first")
            return
        pl = play["list"][play["i"] % len(play["list"])]
        play["i"] += 1
        play.update(cur=pl, t0=float(d.time), psi0=float(c._psi))
        ax_v.clear()
        ax_psi.clear()
        ax_lat.clear()
        msg = f"PLAY {pl.name}"
        if pl.ball is not None and hockey:
            _reset_ball(m_play[0], d, params,
                        xy=pl.ball_world(d.qpos[:2], c._psi))
            msg += f" (ball parked {pl.ball[0]:+.2f} ahead, {pl.ball[1]:+.2f} left)"
        elif pl.ball is not None:
            msg += " (it has a ball; run with --hockey to get one)"
        if pl.crank is not None and wing is None:
            msg += " (it drives the crank; this bike has no righting module)"
        print(msg)

    def play_step(d):
        """Overwrite the command state from the running play, if any."""
        pl = play["cur"]
        if pl is None:
            return
        t = float(d.time) - play["t0"]
        v, vl, dpsi = pl.at(t)
        crank = pl.crank_at(t)
        if crank is not None and wing is not None:
            wing["manual"] = True       # the play owns the crank now
            wing["cmd"] = wing["target"] = float(np.clip(
                crank, -wing["deploy"], wing["deploy"]))
        state["v"] = float(np.clip(v, -v_max, v_max))
        state["v_lat"] = float(np.clip(vl, -crab_max[0], crab_max[0]))
        state["psi"] = play["psi0"] + dpsi
        if t >= pl.duration:
            play["cur"] = None
            print(f"  {pl.name} done (its last command stands)")

    def sit_reset():
        """Back to riding with the operator's Goal Current: any reset."""
        if sit is None:
            return
        if sit_ctx["gc"] is not None:
            crank_servo.set_goal_current(sit_ctx["gc"])
        sit.phase = "riding"
        sit._down_since = None
        if sit_ctx["gc"] is not None:
            wing["manual"] = False      # a wing-driving policy gets them back
        sit_ctx.update(gc=None, steer=None, off=False, said="riding")

    def sit_start(d, what):
        """Begin lying down or getting up, from the controller's own view of
        roll (the estimate under --ahrs/--odometry, as on the bike)."""
        if sit is None or c.rl_view is None:
            return
        roll = float(c.rl_view[0])
        if standby[0]:
            standby_set(d, False, reengage=False)   # the sequence owns it now
        crank_stall_off(d)
        if sit_ctx["gc"] is None:
            sit_ctx["gc"] = crank_servo.goal_current
        wing["manual"] = True           # the sequence owns the crank now
        if what == "down":
            zero_command(d)
            sit.lie_down(d.time, roll)
        else:
            sit.get_up(d.time, roll)

    def sit_command(m, d):
        """This step's Command while the sequence owns the bike, else None.
        Runs BEFORE c.step; `sit_override` applies the policy-off half after."""
        if sit is None or c.rl_view is None:
            return None
        roll, rate = float(c.rl_view[0]), float(c.rl_view[1])
        crank = float(d.qpos[wing["jadr"]])
        if (auto_up and c.mode == "general" and sit.phase == "riding"
                and not standby[0] and sit.fallen(d.time, roll, rate)):
            print("fallen -> getting up")
            sit_start(d, "up")
        if not (sit.active or sit.phase == "lying"):
            if sit_ctx["gc"] is not None:           # just finished
                sit_reset()
            return None
        speed = float(np.hypot(c.rl_view[6], c.rl_view[7]))   # v_lon, v_lat
        cmd = sit.step(d.time, roll, rate, crank, speed)
        if sit.phase != sit_ctx["said"]:
            sit_ctx["said"] = sit.phase
            print(f"  {sit.phase}" + ("  (lie-down ABORTED: it went over "
                                      "the other way; try again)"
                                      if sit.phase == "retract" and sit.aborted
                                      else ""))
        if cmd.policy and sit_ctx["off"]:
            # Policy back on: re-engage from a clean slate. While it was off
            # it kept stepping on a bike lying on its side, so its memory and
            # its command are both garbage.
            import contextlib
            import io
            with contextlib.redirect_stdout(io.StringIO()):
                engage(d, quiet=True)   # its NOTEs were said at startup
            wing["manual"] = True       # engage() hands the wings back
        sit_ctx["off"] = not cmd.policy
        wing["cmd"] = wing["target"] = cmd.crank
        crank_servo.set_goal_current(round(sit_ctx["gc"] * cmd.current))
        return cmd

    def sit_override(m, d, cmd):
        """Policy off: drives held at zero speed plus the sequence's diff, the
        steer held where it was when the policy let go. After c.step, which
        writes the whole ctrl vector."""
        if cmd is None or cmd.policy:
            sit_ctx["steer"] = None
            return
        if sit_ctx["steer"] is None:
            sit_ctx["steer"] = float(d.ctrl[c.aid["steer"]])
        a, b = mix(0.0, cmd.diff)
        d.ctrl[c.aid["drive_a"]], d.ctrl[c.aid["drive_b"]] = a, b
        d.ctrl[c.aid["steer"]] = sit_ctx["steer"]

    # STANDBY (Delete / d-pad left): the bike as it waits for a manual get-up
    # -- policy off, steer held STRAIGHT, both drives TORQUE OFF (coasting on
    # their friction and detent, as the bike's limp drives do) -- with the
    # crank the operator's on the triggers and 9/4, under the bike's own
    # lead and stall rules. The policy keeps stepping underneath, unheard;
    # leaving standby re-engages it from a clean slate, as a get-up does.
    standby = [False]

    def standby_set(d, on: bool, reengage: bool = True) -> None:
        if on == standby[0]:
            return
        standby[0] = on
        if on:
            zero_command(d)
            if wing is not None and not wing["manual"]:
                wing["manual"] = True          # the crank is the operator's
                wing["cmd"] = wing["target"] = float(d.qpos[wing["jadr"]])
            print("STANDBY: policy off, steer straight, drives torque off"
                  + (" -- RT-LT / 9 4 move the crank" if wing is not None
                     and wing.get("swing") else "")
                  + "; Delete / d-pad left again re-engages")
            return
        if drive_sim[0] is not None:
            drive_sim[0].limp = False
        if reengage:
            if c.mode == "general":
                import contextlib
                import io
                with contextlib.redirect_stdout(io.StringIO()):
                    engage(d, quiet=True)
                if wing is not None:
                    wing["manual"] = True      # engage() hands the wings back
                    wing["cmd"] = wing["target"] = float(d.qpos[wing["jadr"]])
            else:
                zero_command(d)
            print("STANDBY off: policy engaged")

    def standby_override(m, d) -> None:
        """After c.step, which writes the whole ctrl vector."""
        if not standby[0]:
            return
        d.ctrl[c.aid["steer"]] = 0.0
        ds = drive_sim[0]
        if ds is not None and ds.servo:
            ds.limp = True
        else:
            # The ideal plant's velocity actuators: a goal equal to the
            # shaft's own speed gives no force.
            for k in ("drive_a", "drive_b"):
                a = c.aid[k]
                d.ctrl[a] = (m.actuator_gear[a, 0]
                             * d.qvel[m.jnt_dofadr[m.actuator_trnid[a, 0]]])

    def policy_owns_wings() -> bool:
        """True when the engaged general policy is DRIVING the wings itself.

        A policy trained with `act_wings` commands the wing channel from its
        4th action. Stamping the teleop target over it every step leaves the
        wings stowed no matter what the policy asks for -- and a policy that
        learned to ride on them then falls over instantly, which is exactly
        what happened the first time this was driven.

        `act_swing` MUST be checked here too. It is the same 4th channel on the
        co-rotating mechanism, and omitting it reproduces the bug above
        silently: wing_step runs after c.step and rewrites the whole ctrl
        vector, so the policy's command is discarded and the pair sits at the
        centre V while the policy believes it is deploying."""
        return (c.mode == "general"
                and bool(getattr(c._gen, "act_wings", False)
                         or getattr(c._gen, "act_swing", False))
                and not wing["manual"])

    def wing_step(m, d):
        """Slew the pair toward its latched target and hold it there.

        MUST run after `c.step`: the balance controllers write the WHOLE ctrl
        vector (`data.ctrl[:] = self._u`), so anything written before them is
        overwritten every step. The exception is a wing-driving policy, which
        writes that channel itself inside `c.step` and must not be clobbered
        here -- see policy_owns_wings."""
        if wing is None:
            return
        # ANY RESET rewinds the clock (Backspace's respawn, the viewer's own).
        # The stall rule's timers and any hold it was in belong to the run
        # before: a let-go carried across left the respawned bike's crank at
        # Goal Current 0, and its timers, set in the old clock, never fired
        # again until the new one caught up.
        if crank_servo is not None:
            if d.time < crank_t[0]:
                crank_stall_off(d)
            crank_t[0] = float(d.time)
        if policy_owns_wings():
            # Keep the latched target tracking the policy so that handing
            # control back (engage the analytic controller, or load a policy
            # without act_wings) does not snap the wings to a stale setpoint.
            wing["cmd"] = wing["target"] = float(d.qpos[wing["jadr"]])
        else:
            t, cmd = wing["target"], wing["cmd"]
            step = wing["rate"] * m.opt.timestep
            wing["cmd"] = (min(cmd + step, t) if t > cmd else max(cmd - step, t))
            out = wing["cmd"]
            if crank_rules():
                q = float(d.qpos[wing["jadr"]])
                out = lead_goal(out, q, crank_lead[0])
                roll = None if c.rl_view is None else float(c.rl_view[0])
                what = crank_stall.step(d.time, out, q, roll)
                if what == "idle":
                    crank_gc[0] = crank_servo.goal_current
                    crank_servo.set_goal_current(
                        crank_stall.current(d.time, crank_gc[0]))
                    print(f"crank idle {crank_stall.idle_s:g} s (no input, "
                          f"not moving): Goal Current to 0 over "
                          f"{crank_stall.let_go_s:g} s until the goal moves")
                elif what == "hold":
                    crank_gc[0] = crank_servo.goal_current
                    crank_servo.set_goal_current(
                        crank_stall.current(d.time, crank_gc[0]))
                    print(f"crank stalled {np.degrees(out - q):+.0f}° short of "
                          f"its goal for {crank_stall.stall_s:g} s: Goal Current "
                          f"{crank_servo.goal_current}"
                          + (f", to 0 over {crank_stall.let_go_s:g} s"
                             if crank_stall.letting_go else "")
                          + " until the goal moves")
                elif what is None:
                    gc = crank_stall.current(d.time, crank_gc[0] or 0)
                    if gc is not None:
                        crank_servo.set_goal_current(gc)
                    if crank_stall.holding and crank_stall.gc == 0:
                        # LET GO: the target follows the crank, as the
                        # station's does (telemetry `righting_let_go`), so
                        # the next input starts from where the crank is.
                        wing["cmd"] = wing["target"] = q
                        wing["pos"] = q / wing["deploy"]
                elif what is not None:
                    crank_servo.set_goal_current(crank_gc[0])
                    print(f"crank stall hold off ({what}): Goal Current "
                          f"{crank_servo.goal_current}")
            elif crank_stall.holding:
                crank_stall_off(d)
            d.ctrl[wing["aid"]] = out
        # The shove, if one is running. xfrc_applied PERSISTS, so it has to be
        # cleared on the step the pulse ends or the bike gets pushed forever.
        if wing["push_n"] > 0:
            wing["push_n"] -= 1
            d.xfrc_applied[wing["body"], 1] = (
                wing["push_dir"] * wing["push_force"] if wing["push_n"] else 0.0)

    # The floor rig's axis servos (--rig-servo / `servos:`), same model.
    rig_servos = {}
    if rig is not None:
        from .floor_rig import attach_servos, describe_servos
        rig_servos = attach_servos(model, params, rig)
        if rig_servos:
            print(describe_servos(rig_servos, model))

    # The XC330s' measured gearbox friction, load-proportional: the steer
    # always, the swing crank only when no servo model owns it (that one
    # carries its own). See gearbox_friction.py.
    from . import gearbox_friction
    gearbox = [g for g in (gearbox_friction.attach_steer(model, params),
                           None if crank_servo is not None else
                           gearbox_friction.attach(model, params, "swing_crank_joint"))
               if g is not None]

    def pre_step(d):
        """Everything that must run immediately before each mj_step. Through
        the list, not a bound method: a menu swap replaces the DrivetrainSim
        and the loop has to step the new one."""
        if drive_sim[0] is not None:
            drive_sim[0].pre_step(d)
        if crank_servo is not None:
            crank_servo.pre_step(d)
        for srv in rig_servos.values():
            srv.pre_step(d)
        for g in gearbox:
            g.pre_step(d)

    def on_key(keycode):
        pending.append(keycode)

    pad_rate = np.deg2rad(float(pad_righting_dps))

    def pad_crank(d, delta):
        """The triggers on the swing crank: its goal moves by `delta` [rad],
        clamped to the stroke, and holds when they are released -- the same
        latched target 9/4 set, so those step on from wherever this left it.
        Takes the crank back from a policy that drives it, and from a
        lie-down that has finished (`lying` holds the crank limp); does
        nothing while a lie-down or get-up is still running."""
        if sit is not None and sit.active:
            return
        if sit is not None and sit.phase == "lying":
            sit_reset()                 # its Goal Current back, riding again
        if not wing["manual"]:
            wing["manual"] = True
            wing["cmd"] = wing["target"] = float(d.qpos[wing["jadr"]])
        t = float(np.clip(lead_goal(wing["target"] + delta,
                                    float(d.qpos[wing["jadr"]]), crank_lead[0]),
                          -wing["deploy"], wing["deploy"]))
        wing["target"] = t
        wing["pos"] = t / wing["deploy"]

    # THE BIKE'S MANUAL-CRANK LIMITS (control/crank_lead.py), the same code
    # the station and run_bike fly: the goal held within `crank_lead` of the
    # crank, and a stalled crank dropped to HOLD_CURRENT until the goal moves
    # (ramped on to 0).
    # Only while the operator has it -- 9/4, the triggers -- not a sequence
    # or a play.
    from .control.crank_lead import StallHold, lead_goal
    crank_lead = [None if righting_lead_deg is None
                  else np.deg2rad(float(righting_lead_deg))]
    crank_stall = StallHold()
    crank_t = [-np.inf]               # the last step's clock, for a rewind
    crank_gc = [None]                 # the operator's Goal Current while held

    def crank_by_hand() -> bool:
        return (crank_servo is not None and wing.get("swing")
                and wing["manual"] and play["cur"] is None
                and not (sit is not None
                         and (sit.active or sit.phase == "lying")))

    def crank_rules() -> bool:
        """The bike's lead, stall and idle rules apply: as on the bike,
        whenever the crank goal is the station's -- riding with it stowed
        included -- and not a sequence's, a play's or a wing-driving
        policy's (wing_step does not run for that one)."""
        return (crank_servo is not None and wing.get("swing")
                and play["cur"] is None
                and not (sit is not None
                         and (sit.active or sit.phase == "lying")))

    def crank_stall_off(d):
        """End a stall hold: the operator's Goal Current back."""
        if crank_stall.holding:
            crank_servo.set_goal_current(crank_gc[0])
        crank_stall.reset(d.time, float(d.qpos[wing["jadr"]]))

    def zero_command(d):
        """Drop every residual command: speed intent, key state, and the
        heading command re-aimed at where the bike actually points. Runs on
        every mode change so a policy never inherits a stale setpoint."""
        state["v"] = 0.0
        state["v_lat"] = 0.0
        state["psi"] = state["psi_sent"] = c._psi
        ax_v.clear()
        ax_psi.clear()
        lead_armed[0] = True        # command re-anchored on the bike
        ax_lat.clear()
        if c.mode == "general":
            c.set_command_polar(0.0, psi_cmd=c._psi)
        else:
            c.set_speed(0.0)

    def retarget_drivetrain() -> None:
        """Fly the engaged policy on its own firmware gains, unless pinned.

        Runs on EVERY engage, including the quiet one after a viewer reset, so
        it rebuilds and prints only when something changed. A fresh
        DrivetrainSim resets itself on its first pre_step, at the current state.
        An ideal session has nothing to retarget; drive.py's NOTE covers a
        detailed-trained policy flown there.
        """
        if drivetrain_base is None:
            return
        overlay, notes = teleop_overlay(
            drivetrain_base, getattr(c._gen, "drivetrain_model", None),
            servo_gains)
        if overlay != plant[0].get(KEY):
            plant[0] = {**base_params(params), KEY: overlay}
            drive_sim[0] = DrivetrainSim.attach(model, plant[0])
        if drivetrain_said[0] != (gen_name[0], describe(plant[0])):
            drivetrain_said[0] = (gen_name[0], describe(plant[0]))
            print(f"drivetrain: {describe(plant[0])}"
                  + "".join(f"\n  NOTE: {gen_name[0]} {n}" for n in notes))

    def engage(d, quiet=False) -> bool:
        """Hand control to the general policy. Returns False (and clears the
        intent) if there is no usable policy, so the caller falls back to the
        analytic controller instead of retrying every step."""
        try:
            c.engage_general(d, name=gen_name[0])
        except FileNotFoundError:
            state["want_general"] = False
            if not quiet:
                print(f"no moves/{gen_name[0]}.yaml — using the analytic "
                      "controller (train with `python -m "
                      "aow_sim.train_general_rl`)")
            return False
        except ValueError as e:          # stale policy (obs spec changed)
            state["want_general"] = False
            # NOT gated on `quiet`. An obs-dim mismatch is a configuration
            # error, not a transient: `ensure_mode` calls this with
            # quiet=True after a viewer reset, so gating it meant a stale
            # policy dropped to the analytic controller with no message at
            # all and the operator just wondered why the bike felt different.
            # Printed once so a per-step retry cannot spam the console.
            if not state.get("gen_obs_warned"):
                state["gen_obs_warned"] = True
                print(e)
            return False
        # The policy loaded. Say whether it was trained against the physics
        # currently in bike_params.yaml — nothing else reports this, and a
        # policy silently belonging to an older plant is the failure mode
        # that put a stale export in control.general_move for three days.
        retarget_drivetrain()
        from .control.flick import check_move_digest
        # Quiet mode keeps the verdict and drops the explanation: the line
        # disappearing is the signal worth having, the prose is not.
        check_move_digest(c._gen, without_spawn_dial(plant[0]),
                          warn=None if verbose else (
                              lambda m: print("! " + m.split(" — ")[0])))
        zero_command(d)                  # never inherit a stale setpoint
        if c.style_supported and not state.get("style_said"):
            state["style_said"] = True
            print("style bit: Home (fn+left on a Mac) toggles it "
                  f"({'ON' if c._gen_style else 'OFF'} now; "
                  + ("UNGATED: acts while moving too, untrained)"
                     if c.style_ungated else "zero speed only)"))
        if not c.style_supported and not state.get("zero_diff_said"):
            state["zero_diff_said"] = True
            print("differential: Home (fn+left on a Mac) zeroes it "
                  f"({'ZEROED' if c.zero_diff else 'the policy’s own'} now)")
        # Re-engaging hands the wings back to the policy, so the manual
        # override is a temporary grab (right the bike by hand, then re-engage)
        # rather than a one-way door.
        if wing is not None and wing["manual"]:
            wing["manual"] = False
            print("wings: returned to the policy")
        return True

    def select(d, name: str) -> None:
        """Act on a menu choice: the analytic sentinel, or a policy by name."""
        if name == policy_menu.ANALYTIC:
            state["want_general"] = False
            c.command_line(d)
            zero_command(d)
            print("analytic controller (LQR, DEPRECATED) — maneuver keys "
                  "live again")
            return
        prev = gen_name[0]
        gen_name[0] = name
        state["want_general"] = True
        if engage(d):
            entry = next((e for e in menu["entries"]
                          if not isinstance(e, str) and e["name"] == name), None)
            print(f"driving moves/{name}"
                  + (f"\n  {policy_menu.summarize(entry)}" if entry else ""))
        else:
            gen_name[0] = prev          # keep driving what was working

    def ensure_mode(m, d):
        """Re-assert the operator's intent after anything resets the
        controller. The viewer's reset rewinds data.time, which makes
        _Base.step call DriveController.reset -> command_line, silently
        dropping the policy; without this the bike comes back under the
        analytic controller every time you rewind.

        The rewind also has to CLEAR THE COMMAND. The pose comes back but
        `state` is operator intent and survives it, so a heading snap (6/7/8)
        taken before a reset left the bike at the start pose with a 90/180 deg
        command still standing, and it turned straight back around instead of
        facing forward.

        THE CONTROLLER IS RESET HERE RATHER THAN WAITING FOR `_Base.step` TO
        NOTICE. `c._psi` is the heading everything else is anchored to, and it
        is only re-read from the rewound data by that check (balance.py:131)
        -- which, on the real threaded viewer, has NOT run by the time this
        does. Measured on live sessions: bike back at +0.0 deg with `c._psi`
        still holding +50.9, +55.7, -112.2 on different resets, and `c.mode`
        still "general", so the re-engage path below never fired either.
        `c._psi` is an unwrapped accumulator, so it absorbs the rewind as a
        permanent offset instead of resetting through it -- one capture caught
        it moving +55.2 -> +55.7 across two frames, tracking the rewound bike
        while carrying the old bias. Anchoring the command on that is the
        reported fault: the heading comes back pointing wherever the bike
        happened to be facing, up to a full 180 deg.

        An earlier version deferred this by one frame to let `_Base.step` do
        the re-read. That works in `tests/test_teleop.py`, where the reset is
        synchronous between frames, and does not work in the viewer, where it
        is not. Do not reintroduce the deferral.
        """
        rewound = d.time < t_prev[0]
        t_prev[0] = float(d.time)
        if rewound:
            # THE SPAWN POSE IS OPERATOR INTENT AND HAS TO SURVIVE THE REWIND,
            # exactly like the command below. The viewer resets on backspace
            # from its own thread, so an earlier version re-asserted the pose
            # across a wall-clock window and the two writers visibly fought --
            # the bike flickered between qpos0 and the chosen pose for the
            # length of the window. This detector is the one the rest of this
            # function already trusts on the threaded viewer, so use it: place
            # the bike ONCE, at the moment the rewind is seen, BEFORE `c.reset`
            # re-reads `_psi` -- otherwise the heading anchors on qpos0.
            # OFF `spawn`, NOT off a latch set by the last respawn. The dial
            # can be opened, a heading picked, and the dial closed WITHOUT ever
            # respawning -- which is the reported repro -- and a latch armed
            # only by `apply_pending_respawn` is still None at that point. The
            # viewer then resets and draws the default pose before our next
            # step runs, which is the glitch frame. `spawn["heading"]` is
            # current from the moment it is chosen, so use it directly.
            #
            # With the heading at 0 this places the bike where the viewer's own
            # reset already put it, so plain BACKSPACE is unchanged until the
            # dial is actually used.
            place_bike(m, d, spawn["heading"], collidable_floor_index(m))
        if rewound:
            c.reset(m, d)           # re-read _psi from the REWOUND data
            if ahrs_model is not None:
                ahrs_model.restart()    # tm151_filter keeps a fallen attitude
            # AND THE ODOMETRY, as GeneralEnv.reset does every episode. Its last
            # encoder counts are the PRE-reset shaft angles: the first tick
            # after a knock-over differenced them against the reset pose and
            # reported up to ~22 m/s of v_lon (wheels 13/-7 rad apart),
            # 0.35 m/s for half a radian -- one bogus observation landing just
            # after engage() emptied the MinGRU's memory. A reset from
            # standstill moved the wheels ~0 and hid it.
            if odo is not None:
                odo.reset(m, params)
            steer_est.reset()
        if state["want_general"] and c.mode != "general":
            engage(d, quiet=True)
        if rewound:
            zero_command(d)         # ...then anchor on the fresh heading

    def lead_now():
        """Signed heading command lead over the bike, wrapped to +-180."""
        return float(np.arctan2(np.sin(state["psi"] - c._psi),
                                np.cos(state["psi"] - c._psi)))

    def turn(delta, clamp=True):
        """Move the heading command. `clamp` keeps a *held* turn from winding
        the command past what the bike can follow (which would leave it
        spinning long after release); snaps pass clamp=False because a
        commanded 90/180 is meant to lead.

        A snap DISARMS the clamp until the bike catches up. Without that, the
        snap leaves a 90-180 deg lead, and the gate below -- which only ever
        blocks the direction that would grow the lead -- kills continuous
        turning one way while allowing the other. That reads as "steering
        broke after a snap". While disarmed both directions are free; the
        clamp re-arms in `apply` the moment the lead falls back inside the
        band, so its anti-windup job resumes as soon as it can be done
        without fighting a deliberate command."""
        if clamp and lead_blocks(delta, lead_now(), lead_armed[0]):
            return
        if not clamp:
            lead_armed[0] = False        # a snap is meant to lead; let it
        state["psi"] += delta

    def apply(m, d):
        """Turn key state into a (speed, heading) command. Runs every physics
        step, so the ramps are step-rate independent."""
        now, dt = d.time, m.opt.timestep
        keys.poll(now)
        if padin is not None:
            padin.dispatch(on_key)
        if keys.confirmed and not announced[0]:
            announced[0] = True     # say so the first time hold really works
            print(f"hold-to-drive active (via {keys.source})")

        if c.mode in ("flick", "flip", "ball", "pivot_rl"):
            # A one-shot move owns the actuators. Track the bike so the
            # heading command doesn't end up 180 deg stale at handoff (which
            # would jam the lead clamp), and leave the speed intent alone —
            # the pivot deliberately sets it for its exit glide.
            state["psi"] = state["psi_sent"] = c._psi
            return

        # Hold detection: true key state once it has actually reported a key
        # down (instant release), else auto-repeat inference with a timed
        # coast. The `confirmed` gate matters: with Input Monitoring denied,
        # Quartz reports every key as up forever, and trusting that would
        # both break holding AND make taps bleed away instantly — strictly
        # worse than the fallback. One real hold flips it on within ~8 ms.
        if keys.available and keys.confirmed:
            ramp_v = ax_v.physical_hold(keys.down("up"), keys.down("down"))
            ramp_psi = ax_psi.physical_hold(keys.down("left"),
                                            keys.down("right"))
            ramp_lat = ax_lat.physical_hold(keys.down("crab_left"),
                                            keys.down("crab_right"))
            coasting = ramp_v == 0
            coasting_lat = ramp_lat == 0
        else:
            ramp_v = ax_v.dir if ax_v.ramping(now) else 0
            ramp_psi = ax_psi.dir if ax_psi.ramping(now) else 0
            ramp_lat = ax_lat.dir if ax_lat.ramping(now) else 0
            coasting = ramp_v == 0 and ax_v.released(now)
            coasting_lat = ramp_lat == 0 and ax_lat.released(now)

        # Longitudinal: throttle builds, the opposite key brakes hard through
        # zero into reverse, and releasing coasts the target back to zero.
        if ramp_v:
            v = state["v"]
            if ramp_v > 0:
                v += (_BRAKE if v < -1e-9 else _ACCEL) * dt
            else:
                v -= (_BRAKE if v > 1e-9 else _ACCEL_REV) * dt
            state["v"] = float(np.clip(v, -v_max, v_max))
        elif coasting:
            v = state["v"]
            state["v"] = float(v - np.sign(v) * min(abs(v), _DECAY * dt))

        # Lateral: same shape as the throttle (build / brake through zero /
        # coast back to zero), but symmetric — left and right are the same
        # maneuver, so there is no _ACCEL_REV equivalent here.
        if ramp_lat:
            vl = state["v_lat"]
            rate = _BRAKE if vl * ramp_lat < -1e-9 else _ACCEL
            state["v_lat"] = float(np.clip(vl + ramp_lat * rate * dt,
                                           -crab_max[0], crab_max[0]))
        elif coasting_lat:
            vl = state["v_lat"]
            state["v_lat"] = float(vl - np.sign(vl) * min(abs(vl), _DECAY * dt))

        # Re-arm the lead clamp once the bike has caught up to within the
        # band. Done here rather than in `turn` so it re-arms while coasting,
        # not only on the next keypress.
        if not lead_armed[0] and abs(lead_now()) <= _LEAD_MAX:
            lead_armed[0] = True

        # Heading: continuous slew while held. No decay — it is a setpoint.
        if ramp_psi:
            turn(ramp_psi * _TURN_RATE * dt)

        # The pad, after the keyboard: absolute sticks while deflected (see
        # _PadInput), the right stick X a heading rate like the arrows.
        if padin is not None:
            vel, ft = padin.drive()
            if vel is not None:
                state["v"] = float(np.clip(vel[0] * v_max, -v_max, v_max))
                state["v_lat"] = float(vel[1] * crab_max[0])
            if ft:
                turn(ft * _TURN_RATE * dt)
            tr = padin.triggers()
            if tr and wing is not None and wing.get("swing"):
                pad_crank(d, tr * pad_rate * dt)

        play_step(d)
        if c.mode == "general":
            # Clamp to the envelope the loaded policy declares (yaml
            # v_lat_frac), now that it is definitely loaded -- unless
            # --crab-max replaced it, in which case only warn, once per
            # policy the TAB menu lands on.
            trained = float(getattr(c._gen, "v_lat_frac", 0.4)) * v_max
            if crab_max_override is None:
                # CRAB IS ALWAYS ON, at least 0.4 v_max. Every policy since
                # curriculum2b trained with v_lat_frac 0 -- the obs still
                # carries the lateral command, so it is off-distribution, not
                # unseen -- and clamping to that made 1/3 do nothing. Said
                # once per policy instead.
                crab_max[0] = max(trained, 0.4 * v_max)
                if crab_max[0] > trained + 1e-9 and crab_warned[0] is not c._gen:
                    crab_warned[0] = c._gen
                    print(f"note: crab up to {crab_max[0]:.2f} m/s; this policy "
                          f"trained to {trained:.2f} (off-distribution beyond)")
            elif crab_max_override > trained + 1e-9 \
                    and crab_warned[0] is not c._gen:
                crab_warned[0] = c._gen
                print(f"WARNING --crab-max {crab_max_override:.2f} m/s is past "
                      f"what this policy trained on (+-{trained:.2f}): crab "
                      "commands beyond that are off-distribution")
            if rig is not None and rig.get("heading") == "follow":
                # --rig-heading follow: the heading command is wherever the
                # bike (= the rig arm) points now, so heading error stays zero.
                state["psi"] = state["psi_sent"] = c._psi
            # One velocity VECTOR: magnitude plus course off the commanded
            # heading. Both components zero resolves to (0, 0) -- an ordinary
            # point of command space, not a singularity, which is exactly why
            # the command is a vector and not (course, speed).
            c.set_command_polar(float(np.hypot(state["v"], state["v_lat"])),
                                float(np.arctan2(state["v_lat"], state["v"])),
                                psi_cmd=state["psi"])
        else:
            # command_heading takes a delta, so send only what is new.
            delta = state["psi"] - state["psi_sent"]
            if abs(delta) > 1e-12:
                c.command_heading(d, delta)
                state["psi_sent"] = state["psi"]
            # set_speed snaps out of the reverse instability band, so the
            # commanded arrow can jump there — that is the controller being
            # honest about an unsafe speed, not the teleop stuttering.
            c.set_speed(state["v"])

    def apply_camera(d):
        """Point the viewer camera. Runs on the sim/render thread (step), not
        in the key callback, which the viewer services on its own thread."""
        v = view[0]
        if v is None:
            return
        if cam_mode[0] == "free":
            # Hand the camera back ONCE per switch, as the view the viewer
            # OPENED with (`home_cam`: world-fixed, on the spawn point) --
            # otherwise free mode inherits whatever overhead left behind
            # (elevation -89, i.e. staring straight down) and reads as a
            # broken toggle. It used to re-centre a made-up 3/4 view on the
            # bike, which was neither the opening view nor fixed (user,
            # 2026-10-10). After the handoff it is the user's camera again:
            # mouse orbit/pan/zoom are not fought for, the point of free mode.
            if cam_free_pending[0]:
                cam_free_pending[0] = False
                with v.lock():
                    v.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                    v.cam.trackbodyid = -1
                    if home_cam[0] is not None:
                        look, dist, az, el = home_cam[0]
                        v.cam.lookat[:] = look
                        v.cam.distance, v.cam.azimuth, v.cam.elevation = dist, az, el
                    else:
                        mujoco.mjv_defaultFreeCamera(model, v.cam)
            return
        R = d.body("chassis").xmat.reshape(3, 3)
        yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
        with v.lock():
            v.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            v.cam.trackbodyid = chassis_id
            # azimuth == yaw puts the camera BEHIND the bike looking along
            # its heading -- verified by reading scn.camera[0].pos back out:
            # at azimuth yaw the offset dots -1.44 with forward, at yaw+180
            # it dots +1.60. yaw+180 therefore filmed the bike head-on, and
            # in plan view pointed it down the screen.
            if cam_mode[0] == "follow":
                # 0.8 m, about the opening view's 0.9 (user, 2026-10-10: 1.6
                # left the bike small in frame)
                v.cam.azimuth, v.cam.elevation, v.cam.distance = (
                    yaw, -18.0, 0.8)
            elif cam_mode[0] == "wheel":
                # Broadside on the rear wheel, tracking the HUB rather than the
                # chassis so the wheel stays centred through a lean.
                #
                # azimuth = yaw + 90 keeps the camera abeam as the bike turns,
                # which a fixed world azimuth would not -- and abeam is the
                # angle the roller stripes read from, since the rollers spin
                # about axes lying in the wheel plane. Standoff 0.45 m matches
                # wheel_slowmo's `side` panel, so a teleop session and a slowmo
                # clip are the same framing and can be compared directly.
                # Elevation just above the horizon: at exactly 0 the floor
                # collapses to a line and the grid disappears with it.
                v.cam.trackbodyid = hub_id
                v.cam.azimuth, v.cam.elevation, v.cam.distance = (
                    yaw + 90.0, -8.0, 0.45)
            else:                       # overhead: heading points up-screen
                v.cam.azimuth, v.cam.elevation, v.cam.distance = (
                    yaw, -89.0, 2.6)

    def place_bike(m, d, heading, floor_idx):
        """Put the chassis at the origin on `heading`, LEVEL TO THE GROUND.

        Pose only -- no reset, no command handling -- so it can be called both
        by the respawn and by `ensure_mode` when it catches the viewer's own
        reset. Level to the ground is not upright with respect to gravity: on a
        slope those differ by the tilt angle, and that difference is the
        disturbance the policy has to reject.
        """
        if rig is not None:
            # The rig and the chassis move TOGETHER: heading = arm yaw.
            from .floor_rig import place
            place(m, d, heading)
        else:
            q = np.array([np.cos(heading / 2), 0.0, 0.0, np.sin(heading / 2)])
            n = floor_normal_of(m, floor_idx)
            if float(np.linalg.norm(n[:2])) > 1e-9:
                ang = float(np.arccos(float(np.clip(n[2], -1.0, 1.0))))
                axis = np.array([-n[1], n[0], 0.0])
                axis /= np.linalg.norm(axis)
                q_tilt = np.array([np.cos(ang / 2), *(np.sin(ang / 2) * axis)])
                out = np.zeros(4)
                mujoco.mju_mulQuat(out, q_tilt, q)   # yaw first, then lie down
                q = out
                d.qpos[2] += float(d.qpos[2]) * (1.0 / max(np.cos(ang), 1e-6) - 1.0)
            d.qpos[3:7] = q
        # The wing latch is PYTHON state and survives mj_resetData: the reset
        # stows the joint and zeros d.ctrl, but `wing["cmd"]`/`["target"]` are a
        # dict in this closure and still hold wherever the operator left the
        # wings, so without this the next step drives a DEPLOYED target against
        # a STOWED joint. Same re-latch the 9/4 keys already use to avoid a
        # snap (see `# no snap` there).
        #
        # HOUSEKEEPING, NOT A BUG FIX. Added while chasing a respawn glitch
        # that turned out to be a one-step ordering problem elsewhere; no
        # misbehaviour was ever attributed to this latch by measurement. It is
        # kept because a stale target against a reset joint is wrong on its own
        # terms, not because anything was observed.
        if wing is not None:
            wing["cmd"] = wing["target"] = float(d.qpos[wing["jadr"]])
            wing["pos"] = 0
        sit_reset()
        mujoco.mj_forward(m, d)

    def apply_pending_respawn(m, d):
        """Put the bike on the chosen heading, if a respawn is armed.

        Called from BOTH `step` and `draw_frame`. The viewer runs its own
        reset on backspace from the UI thread, and the loop draws AFTER
        stepping -- so a reset landing between our step and the sync got one
        frame on screen at qpos0, in the air, before snapping to the chosen
        pose. Re-asserting immediately before the draw removes that frame.
        Idempotent by construction: it already re-applies across a short
        window, so running it twice a frame costs nothing.
        """
        if pending_respawn[0] is not None:
            heading, floor_idx = pending_respawn[0]
            pending_respawn[0] = None
            activate_floor(m, floor_idx)
            sync_spawn_qpos0(m, heading, floor_idx)
            mujoco.mj_resetData(m, d)
            place_bike(m, d, heading, floor_idx)
            zero_command(d)
            ensure_mode(m, d)
            if trail is not None:
                trail.clear()
            tilt = FLOOR_TILT_STEPS[min(floor_idx, len(FLOOR_TILT_STEPS) - 1)]
            print(f"respawned facing {np.degrees(heading):+.1f} deg on a "
                  f"{tilt:.2f} deg floor")

    def step(m, d):
        apply_camera(d)
        ensure_mode(m, d)       # survive viewer resets before reading keys
        apply_pending_respawn(m, d)
        if spawn["open"]:
            # Hold-to-sweep, the same two-path detection the driving keys use:
            # real key state when the OS will give it, auto-repeat inference
            # otherwise. Without this the dial only moves in discrete taps,
            # which is not how the turn keys feel.
            wall = time.perf_counter()
            dt_wall = min(0.1, max(0.0, wall - spawn_clock[0]))
            spawn_clock[0] = wall
            if keys.available and keys.confirmed:
                r = ax_spawn.physical_hold(keys.down("left"), keys.down("right"))
            else:
                r = ax_spawn.dir if ax_spawn.ramping(wall) else 0
            if r:
                # Integrated on WALL time too, and for a second reason: paused,
                # `step` runs once per FRAME rather than once per physics step,
                # so a per-timestep increment would sweep ~10x too slowly.
                spawn["heading"] = _wrap(spawn["heading"]
                                         + r * _TURN_RATE * dt_wall)
        while pending:
            k = pending.pop(0)
            if rec is not None:
                _rec_key(rec, k, d.time,
                         _REC_KEY_LABELS.get(k, chr(k) if 32 <= k < 127 else f"key{k}"))
            general = c.mode == "general"
            if play["cur"] is not None and k in _PLAY_ABORT_KEYS:
                print(f"  {play['cur'].name} aborted")
                play["cur"] = None
            # -- the spawn dial owns the keyboard while it is open ----------
            # Same argument as the policy menu below, and checked FIRST so a
            # heading keystroke can never leak into the throttle.
            if spawn["open"]:
                if k == _SPAWN_KEY:                     # ENTER resumes
                    spawn["open"] = False
                    paused[0] = False
                    # Re-sync the picture to the floor actually underfoot. A
                    # preview left showing would mean driving on one surface
                    # while looking at another, which is worse than no preview.
                    spawn["floor"] = collidable_floor_index(m)
                    show_floor(m, spawn["floor"])
                    print("resumed (heading kept)")
                elif k in (263, 262):                   # left / right
                    dirn = 1 if k == 263 else -1
                    # WALL CLOCK, not d.time: the dial pauses the physics, so
                    # data.time is frozen and every press would look
                    # simultaneous with the last -- read as auto-repeat, and
                    # a single tap would sweep forever.
                    if ax_spawn.press(time.perf_counter(), dirn):
                        spawn["heading"] += dirn * _STEP_PSI
                elif k in (ord("6"), ord("7"), ord("8")):
                    spawn["heading"] += {ord("6"): np.pi / 2, ord("7"): -np.pi / 2,
                                         ord("8"): np.pi}[k]
                elif k == ord("5"):
                    spawn["heading"] = 0.0
                elif k in _KEYS_SLOWER + _KEYS_FASTER:  # - / = preview a tilt
                    if rig is not None:
                        # The rig stands on the level floor; a tilted one
                        # would put the contacts off the roll axis.
                        print("  floor tilt is off on the floor rig")
                    else:
                        spawn["floor"] = show_floor(
                            m, spawn["floor"] + (-1 if k in _KEYS_SLOWER else 1))
                elif k == 259:                          # BACKSPACE commits
                    # Deferred to `step`: the viewer runs its OWN reset on
                    # backspace and there is no way to tell whether that lands
                    # before or after this callback. Applying the pose on the
                    # next step is ordering-proof.
                    # Respawn, but STAY open and paused: the point of the dial
                    # is to look at the result and try another heading.
                    # APPLIED RIGHT HERE, not left for the next step. Keys are
                    # drained near the END of `step`, while
                    # `apply_pending_respawn` runs at its TOP -- so arming it
                    # only lands on the FOLLOWING step, with an `mj_step`
                    # in between. Paused that is invisible (n=0, nothing
                    # moves); unpaused it is one physics step of a balancing
                    # bike running from the default pose before being snapped
                    # back, which is the glitch. This closure is already
                    # inside `step` with `m` and `d` in scope, so just do it.
                    pending_respawn[0] = (spawn["heading"], spawn["floor"])
                    apply_pending_respawn(m, d)
                spawn["heading"] = _wrap(spawn["heading"])
                # qpos0 tracks the dial LIVE, so a plain backspace taken after
                # the dial closes already lands on the chosen heading.
                sync_spawn_qpos0(m, spawn["heading"], collidable_floor_index(m))
                # DELIBERATELY SILENT per keystroke. Printing the dial state on
                # every event buried the terminal, and holding a key to sweep
                # the heading would make that a hundred lines a second. The
                # green ray IS the readout; only a floor change gets a line,
                # because the tilt is the one thing the ray cannot show.
                if spawn["open"] and spawn["floor"] != last_floor[0]:
                    last_floor[0] = spawn["floor"]
                    print(f"  spawn floor: "
                          f"{FLOOR_TILT_STEPS[min(spawn['floor'], len(FLOOR_TILT_STEPS) - 1)]:.2f}"
                          f" deg tilt")
                continue
            if k == 259 and not menu["open"]:
                # A BARE BACKSPACE RESPAWNS ON THE LAST CHOSEN HEADING. The
                # viewer runs its own reset on this key and puts the bike back
                # at qpos0 facing +X, which threw away a heading that had been
                # picked on purpose -- so every reset now goes through the same
                # deferred respawn the dial uses, with whatever `spawn` holds.
                # `spawn["heading"]` is never cleared, so it is the last value
                # set in the dial for the rest of the session.
                pending_respawn[0] = (spawn["heading"], collidable_floor_index(m))
                apply_pending_respawn(m, d)
                continue
            if k == _SPAWN_KEY and not menu["open"]:
                spawn["open"] = True
                paused[0] = True
                spawn["floor"] = collidable_floor_index(m)
                print("PAUSED - spawn dial: arrows / 6 7 8 heading"
                      + (" (= the rig arm's yaw)" if rig is not None
                         else ", - = preview floor tilt")
                      + ", BACKSPACE respawn, ENTER resume")
                continue
            # -- the policy menu owns the keyboard while it is open ---------
            # Deliberately swallowing everything, not just the keys it uses:
            # picking a controller and driving are different activities, and
            # a stray throttle tap landing between opening the menu and
            # choosing would be applied to whatever gets loaded next.
            if menu["open"]:
                if k == policy_menu.KEY_MENU:
                    menu["open"] = False
                elif k == policy_menu.KEY_UP:
                    menu["cursor"] = max(0, menu["cursor"] - 1)
                elif k == policy_menu.KEY_DOWN:
                    menu["cursor"] = min(len(menu["entries"]) - 1,
                                         menu["cursor"] + 1)
                elif k == policy_menu.KEY_ENTER:
                    e = menu["entries"][menu["cursor"]]
                    menu["open"] = False
                    select(d, e if isinstance(e, str) else e["name"])
                continue
            if k == policy_menu.KEY_MENU:
                # Rebuilt on open so a policy trained in another terminal
                # since teleop started is listed without a restart.
                menu["entries"] = ([policy_menu.ANALYTIC]
                                   + policy_menu.list_general_policies())
                here = (gen_name[0] if c.mode == "general"
                        else policy_menu.ANALYTIC)
                menu["cursor"] = policy_menu.open_cursor(
                    menu["entries"], here, gen_name[0])
                menu["open"] = True
                continue
            # ',' used to blind-toggle policy <-> analytic right here. The menu
            # opened above replaces it and does strictly more: it names what it
            # is switching to, lists every other policy, and opens the cursor
            # on the OTHER controller so ', ENTER' is the old toggle in two
            # keystrokes. Selecting the analytic entry runs the same
            # command_line + zero_command this branch did — see `select`.
            # In general mode the maneuver keys stay shadowed by teleop
            # functions either way; that modal layer is unchanged.
            if k in (265, 264):     # throttle / brake-reverse
                dirn = 1 if k == 265 else -1
                if ax_v.press(d.time, dirn):    # fresh press -> discrete step
                    v = state["v"]
                    state["v"] = float(np.clip(v + dirn * _STEP_V,
                                               -v_max, v_max))
            elif k in (263, 262):   # turn left / right
                dirn = 1 if k == 263 else -1
                if ax_psi.press(d.time, dirn):
                    turn(dirn * _STEP_PSI)
            # ; ' and \\ specifically: the viewer's own bindings take [ and ]
            # (Cycle cameras), ` (bounding boxes), Esc (free camera), Space,
            # Tab, +/-, F1-F5 and every letter A-Z. These three are what is
            # left. Do not "tidy" them back to brackets -- the keypress lands
            # in both places and the viewer's camera cycles underneath you.
            #
            # REFINED 2026-08-22. Most of that table is inert here, for two
            # different reasons, and neither is "the key is unbound":
            #   - play/pause, speed, step back/forward touch the SIMULATION
            #     loop, which launch_passive does not own -- this loop does.
            #     That is why the arrows below drive the bike happily despite
            #     being listed as step back/forward.
            #   - [ ] cycle the camera, but apply_camera reasserts type,
            #     trackbodyid and the angles every frame in follow/overhead/
            #     wheel, so the cycle is overwritten before it is ever drawn.
            #     (Free mode returns early, so there they would still land --
            #     but free mode is where the camera is yours anyway.)
            # So the brackets are effectively available now; \\ is teleop's own
            # camera cycle and stays. The warning above is kept because it
            # predates the tracked modes and explains why these three were
            # picked, not because the brackets are still dangerous.
            elif k in (ord(";"), ord("'")):   # trail history length
                trail_level[0] = int(np.clip(
                    trail_level[0] + (1 if k == ord("'") else -1),
                    0, len(trail_levels) - 1))
                lv = trail_levels[trail_level[0]]
                print("trail: " + ("PEN UP (keeps what is drawn)" if lv == 0
                                   else "infinite" if not np.isfinite(lv)
                                   else f"{lv:.0f} s"))
            elif k == ord("/"):     # re-zero the command in either mode
                zero_command(d)
                print("command zeroed")
            elif k == ord("5"):     # stop now (not a coast-down)
                state["v"] = 0.0
                state["v_lat"] = 0.0      # "stop" means all motion, not just
                ax_v.clear()              #   the longitudinal component
                ax_lat.clear()
                if not general:
                    c.command_stop()
            elif k == ord("2"):     # toggle reference overlay
                overlay_on[0] = not overlay_on[0]
            elif k in _KEYS_SLOWER + _KEYS_FASTER:
                # - halves speed, = doubles it. Clamped to 1x..64x. Below 1x
                # the pacing loop cannot keep up anyway (it only ever sleeps,
                # never skips). The top is soft: past ~33x -- 1/60/timestep --
                # a frame is already one physics step, so further slowdown
                # comes out of the FRAME RATE rather than the step count. 64x
                # is one doubling past that and visibly choppier; it is left
                # reachable because a single-step-per-frame crawl is
                # occasionally what you want.
                f = slowmo[0] * (2.0 if k in _KEYS_SLOWER else 0.5)
                slowmo[0] = min(64.0, max(1.0, f))
                _TIME_SCALE[0] = slowmo[0]
                print(f"slow motion: {slowmo[0]:g}x"
                      + ("  (real time)" if slowmo[0] == 1.0 else ""))
            elif k == ord("\\"):    # cycle camera
                order = ("free", "follow", "overhead", "wheel")
                cam_mode[0] = order[(order.index(cam_mode[0]) + 1) % len(order)]
                cam_free_pending[0] = cam_mode[0] == "free"
                print(f"camera: {cam_mode[0]}"
                      + ("  (rear wheel broadside; roller stripes + 25 mm "
                         "ground grid)" if cam_mode[0] == "wheel" else ""))
            # Wing keys sit ABOVE the mode split so they work in both analytic
            # and general mode -- the mechanism is orthogonal to who is
            # balancing. With --wings they shadow 9 (flick_fwd) and 4 (flip),
            # both analytic-only bindings.
            #
            # 9 and 4, NOT 0: the viewer binds 0-9 to geom-group visibility as
            # well, and every geom in this model is group 0, so `0` ghosts the
            # floor and the whole bike out from under you. Groups 4 and 9 are
            # empty here, so toggling them does nothing visible.
            elif k == ord(" ") and hockey:
                # Space is MuJoCo's play/pause, which is inert under
                # launch_passive for the same reason +/- is: this loop owns the
                # stepping. Hockey-gated, so it costs nothing when there is no
                # ball to throw.
                pelt_side[0] = -pelt_side[0]
                j = _pelt_ball(m, d, params, speed=pelt_speed[0],
                               side=pelt_side[0])
                if j is not None:
                    print(f"BALL {'left' if pelt_side[0] > 0 else 'right'} — "
                          f"{pelt_speed[0]:.1f} m/s "
                          f"({pelt_speed[0] * 3.6:.1f} km/h), {j:.3f} N.s")
            elif k in (_KEY_PELT_DOWN, _KEY_PELT_UP) and hockey:
                step = _PELT_STEP if k == _KEY_PELT_UP else -_PELT_STEP
                pelt_speed[0] = min(_PELT_MAX, max(0.0, pelt_speed[0] + step))
                mb = params["hockey"]["ball"]["mass"]
                print(f"ball throw: {pelt_speed[0]:.1f} m/s "
                      f"({pelt_speed[0] * 3.6:.1f} km/h, "
                      f"{mb * pelt_speed[0]:.3f} N.s)"
                      + ("   [0 = the ball just drops where it is]"
                         if pelt_speed[0] == 0.0 else ""))
            elif k == _KEY_LEAD and wing is not None and wing.get("swing"):
                from .hw.ground import RIGHTING_LEAD_STEPS
                deg = (None if crank_lead[0] is None
                       else round(float(np.degrees(crank_lead[0])), 6))
                i = (RIGHTING_LEAD_STEPS.index(deg) + 1
                     if deg in RIGHTING_LEAD_STEPS else 0)
                nxt = RIGHTING_LEAD_STEPS[i % len(RIGHTING_LEAD_STEPS)]
                crank_lead[0] = None if nxt is None else np.deg2rad(nxt)
                print("righting goal lead: " + ("no limit" if nxt is None else
                                                f"{nxt:.0f}° ahead of the crank"))
            elif k in (_KEY_PELT_DOWN, _KEY_PELT_UP) and crank_servo is not None:
                crank_stall_off(d)
                crank_servo.set_goal_current(crank_servo.goal_current + (
                    _CURRENT_STEP if k == _KEY_PELT_UP else -_CURRENT_STEP))
                print(f"righting Goal Current: {crank_servo.goal_current} counts "
                      f"({crank_servo.cap_nm:.2f} N.m at the crank)")
            elif k == _KEY_PLAY and play["list"]:
                play_start(d)
            elif k == _KEY_STANDBY:
                if sit is not None and sit.active:
                    print(f"  busy ({sit.phase})")
                else:
                    standby_set(d, not standby[0])
            elif k == _KEY_STYLE:
                if not c.style_supported:
                    # No style bit to toggle: Home zeroes the differential.
                    c.zero_diff = not c.zero_diff
                    print("differential " + ("ZEROED (fed back as 0)"
                                             if c.zero_diff else "the policy's own"))
                else:
                    c.set_style(c._gen_style == 0.0)
                    print("style bit " + (("ON: around a held front wheel"
                                           + (", UNGATED (moving too)"
                                              if c.style_ungated
                                              else " (only at zero speed)"))
                                          if c._gen_style else "OFF"))
            elif sit is not None and k in (_KEY_LIE_DOWN, _KEY_GET_UP):
                if sit.active:
                    print(f"  busy ({sit.phase})")
                elif k == _KEY_LIE_DOWN and sit.phase == "riding":
                    print("lying down")
                    sit_start(d, "down")
                elif k == _KEY_GET_UP and (
                        sit.phase == "lying" or (c.rl_view is not None and abs(
                            float(c.rl_view[0])) > np.deg2rad(45))):
                    print("getting up")
                    sit_start(d, "up")
            elif wing is not None and k == ord("."):
                # Shove it over, alternating sides so both get tested -- the
                # policy is measurably worse to the left (see
                # docs/plans/self-righting.md part 1).
                wing["push_dir"] = -wing["push_dir"]
                wing["push_n"] = int(wing["push_s"] / m.opt.timestep)
                print(f"SHOVE {'left' if wing['push_dir'] > 0 else 'right'} "
                      f"({wing['push_force']:.0f} N for {wing['push_s']:.2f} s)")
            elif (wing is not None and k in (ord("9"), ord("4"))
                  and sit is not None and (sit.active or sit.phase == "lying")):
                # swing_sit writes the crank goal every step after this, so a
                # 9/4 here would be overwritten without a word. Say so. (The
                # triggers DO take a `lying` crank back -- see pad_crank.)
                print(f"  busy ({sit.phase})" + (": the triggers take the "
                      "crank back" if sit.phase == "lying" else ""))
            elif wing is not None and k in (ord("9"), ord("4")):
                if not wing["manual"]:
                    wing["manual"] = True
                    wing["cmd"] = float(d.qpos[wing["jadr"]])   # no snap
                    if c.mode == "general" and (
                            getattr(c._gen, "act_wings", False)
                            or getattr(c._gen, "act_swing", False)):
                        print("wings: MANUAL override (policy no longer drives "
                              "them; re-engage the policy to hand them back)")
                if wing.get("swing"):
                    # STEP through three positions rather than latch two. The
                    # co-rotating pair has a signed range about a symmetric
                    # centre, so 9 walks right (left -> centre -> right) and 4
                    # walks left. Double-tapping either one crosses the whole
                    # range, which is what makes "swap sides" one gesture
                    # instead of needing a third key.
                    # To the NEXT STOP that way, as the station does
                    # (OperatorState.key): `pos` is fractional after a
                    # trigger slew or a let-go crank, and int() of it
                    # truncated toward 0 -- 9 from -0.27 went to centre
                    # by accident of rounding, not by rule.
                    eps = 1e-6
                    p0 = float(wing["pos"])
                    wing["pos"] = int(np.clip(
                        math.floor(p0 + eps) + 1 if k == ord("9")
                        else math.ceil(p0 - eps) - 1, -1, 1))
                    wing["target"] = wing["pos"] * wing["deploy"]
                    label = {-1: "LEFT down", 0: "CENTRE", 1: "RIGHT down"}[wing["pos"]]
                else:
                    wing["target"] = (wing["deploy"] if k == ord("9")
                                      else wing["stow"])
                    label = "EXTEND" if k == ord("9") else "RETRACT"
                turns = abs(np.degrees(wing["target"] - wing["stow"])) \
                    * wing["gear"] / 360.0
                print(f"{'swing wings' if wing.get('swing') else 'wings'}: "
                      f"{label} -> {np.degrees(wing['target']):+.0f}° at the "
                      f"wing, {turns:.2f} turns at the servo"
                      + ("  (multi-turn)" if turns > 1.0 else ""))
            elif general:
                # -- general-mode layer: heading snaps replace the moves ----
                if k == ord("6"):
                    turn(np.pi / 2, clamp=False)      # snaps are meant to lead
                elif k == ord("7"):
                    turn(-np.pi / 2, clamp=False)
                elif k == ord("8"):
                    turn(np.pi, clamp=False)
                elif k in (ord("1"), ord("3")):
                    # Crab left / right. General mode only: the analytic
                    # controller has no lateral command at all, and 1/3 stay
                    # bound to the ball shot and flick there.
                    dirn = 1 if k == ord("1") else -1
                    if ax_lat.press(d.time, dirn):   # fresh press -> a step
                        vl = state["v_lat"]
                        state["v_lat"] = float(np.clip(
                            vl + dirn * _STEP_V, -crab_max[0], crab_max[0]))
                elif k == ord("0"):
                    _reset_ball(m, d, params)
            else:
                # -- analytic-mode layer: the maneuver library ---------------
                if k in (ord("6"), ord("7")):   # circle left / right
                    c.command_circle(d, 0.8, +1 if k == ord("6") else -1)
                elif k in (ord("8"), ord("9"), ord("3")):
                    # 8 trajopt reverse-first, 9 trajopt forward-first, 3 RL
                    zero_command(d)
                    move = {ord("8"): "flick", ord("9"): "flick_fwd",
                            ord("3"): "flick_rl"}[k]
                    try:
                        c.command_flick(d, +1, name=move)
                    except FileNotFoundError:
                        print(f"no moves/{move}.yaml yet")
                    except ValueError as e:   # stale RL move (obs spec changed)
                        print(e)
                elif k == ord("1"):     # ball-shot (RL): re-park, then fire
                    zero_command(d)
                    _reset_ball(m, d, params)
                    try:
                        c.command_ball(d, name="ball_rl")
                    except FileNotFoundError:
                        print("no moves/ball_rl.yaml yet — run "
                              "`python -m aow_sim.train_ball_rl`")
                    except ValueError as e:
                        print(e)
                elif k == ord("0"):     # re-park the ball at its start pose
                    _reset_ball(m, d, params)
                elif k == ord("4"):     # crawl front-pivot 180 (in place)
                    zero_command(d)
                    c.command_flip(d, +1)
                elif k == ord("."):     # pivot 180 holding the front's line
                    ve = abs(state["v"])
                    try:
                        c.command_pivot_rl(d, +1, name="pivot_rl", v_end=ve)
                        state["v"] = -ve    # the glide exits backward
                        state["psi"] = state["psi_sent"] = c._psi + np.pi
                    except FileNotFoundError:
                        print("no moves/pivot_rl.yaml yet — run "
                              "`python -m aow_sim.train_pivot_rl`")
                    except ValueError as e:
                        print(e)
        apply(m, d)
        sit_cmd = sit_command(m, d)
        src = steer_rate_source()
        if src != steer_shown[0]:
            print(f"steer rate: {src}"
                  + (" (the Pi's differenced servo counts)" if src == "counts"
                     else " (MuJoCo's exact joint velocity)"))
            steer_shown[0] = src
        steer_ctx = ExitStack()
        if src == "counts":
            # The controller reads qvel[steer] for obs[5]; physics keeps truth.
            steer_ctx.enter_context(steer_est.estimated(d, m.opt.timestep))
        else:
            steer_est.update(d, m.opt.timestep)
        with steer_ctx:
            if odo is None and ahrs_model is not None:
                # Orientation path only. SimOdometry would normally own the AHRS
                # clock; without it the sensor keeps its own.
                ahrs_model.tick(d, m.opt.timestep)
                with ahrs_model.estimated(d):
                    c.step(m, d)
            elif odo is None:
                c.step(m, d)
            else:
                # Controller sees the ESTIMATE, physics keeps the truth. Safe to
                # swap around this one call because drive.py makes no MuJoCo calls
                # -- it reads `d` and writes `d.ctrl`. See sim_odometry.
                with odo.estimated(d, m.opt.timestep):
                    c.step(m, d)
        sit_override(m, d, sit_cmd)
        standby_override(m, d)
        wing_step(m, d)         # after c.step: it rewrites the whole ctrl vector
        if rig is not None:     # likewise: the rig motors' setpoints
            from .floor_rig import motor_step
            motor_step(m, d, rig)
        if rec is not None:
            _rec_sample(rec, m, d, c, state, gen_name[0], params)

    def draw_frame(scn, m, d):
        """Dial + trail, then the policy menu on top.

        Order matters: _overlay resets scn.ngeom, so anything drawn before it
        is discarded. The menu needs the live camera, which only exists once
        the viewer has handed the handle over (on_start), hence the guard."""
        apply_pending_respawn(m, d)
        _overlay(scn, m, d, c, overlay_on, v_max, trail=trail, grid=True,
                 rim=not bare,
                 trail_level=trail_levels[trail_level[0]],
                 wheel_view=cam_mode[0] == "wheel", spawn=spawn)
        if menu["open"] and view[0] is not None:
            active = gen_name[0] if c.mode == "general" else policy_menu.ANALYTIC
            policy_menu.draw(scn, view[0].cam, menu["entries"],
                             menu["cursor"], active)
        if crank_servo is None:
            _draw_slowmo_badge(view[0], slowmo[0], slowmo_shown)
        else:
            push_texts(d)

    # THE RIGHTING READOUT, bottom-left, in STANDBY or while the operator has
    # the crank (9/4, the triggers): what the servo is doing, which the
    # terminal's stall lines alone cannot say. Shares the viewer's one text
    # list with the slow-motion badge -- `clear_texts` wipes both -- so the
    # two are pushed together, at most 4 Hz and only when they change.
    texts_box = {"t": -1.0, "shown": None}

    def righting_text(d) -> str | None:
        # Not on a hold alone: since 11-05 the idle rule runs riding too, and
        # every idle let-go of the stowed crank brought the readout up (user,
        # 11-07). A stall needs a goal off the crank, i.e. the operator's.
        if not (standby[0] or crank_by_hand()):
            return None
        srv = crank_servo
        q = float(np.degrees(d.qpos[wing["jadr"]]))
        goal = float(np.degrees(d.ctrl[wing["aid"]]))
        tgt = float(np.degrees(wing["target"]))
        lead = ("off" if crank_lead[0] is None
                else f"{np.degrees(crank_lead[0]):.0f} deg")
        if crank_stall.holding:
            hold = ("IDLE: letting go to 0" if crank_stall.idle
                    else "STALL: letting go to 0" if crank_stall.letting_go
                    else "STALL: held") + f" (max {crank_gc[0]})"
        else:
            hold = ""
        roll = ("" if c.rl_view is None
                else f"roll {np.degrees(float(c.rl_view[0])):+5.1f} deg\n")
        return ((("STANDBY: policy off, steer straight, drives torque off\n")
                 if standby[0] else "crank by hand\n")
                + roll
                + f"crank {q:+6.1f} deg   goal {goal:+6.1f}   target {tgt:+6.1f}"
                + f"   lead {lead}\n"
                + f"Goal Current {srv.goal_current}   {hold}\n"
                + f"Present Current {srv.current * 1e3:+5.0f} mA   "
                + f"PWM {srv.duty * 885:+4.0f}   "
                + f"motor {srv.torque:+.3f} N.m")

    def push_texts(d) -> None:
        v = view[0]
        now = time.monotonic()
        if v is None or now - texts_box["t"] < 0.25:
            return
        texts_box["t"] = now
        out = []
        if slowmo[0] != 1.0:
            out.append((mujoco.mjtFontScale.mjFONTSCALE_200,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        f"{slowmo[0]:g}x slow", ""))
        rt = righting_text(d)
        if rt is not None:
            out.append((mujoco.mjtFontScale.mjFONTSCALE_150,
                        mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, rt, ""))
        if out == texts_box["shown"]:
            return
        texts_box["shown"] = out
        if out:
            v.set_texts(out)
        else:
            v.clear_texts()

    # The viewer only ever reports a key going down, so how well "hold" works
    # depends on whether real key state is readable — say which one is live.
    # The general policy is the default driver; fall back to the analytic
    # controller (with a reason) if there is no usable one.
    if start_lqr:
        # --lqr: start on the analytic controller, exactly what the menu's
        # "[LQR - analytic]" entry does. ',' still opens the menu.
        select(data, policy_menu.ANALYTIC)
    else:
        engage(data)
    mode_help = (
        f"\n  driving moves/{gen_name[0]} — ',' opens the policy menu; the "
        "analytic LQR is\n  its first entry and the cursor starts there, so "
        "', ENTER' is the old\n  toggle. In policy mode 6/7/8 snap the heading "
        "90°L/90°R/180°"
        if c.mode == "general" else
        "\n  , policy menu (no usable general policy — driving the analytic "
        "controller)")

    routes = keys.routes
    if routes:
        hold_help = (
            f"\n  (hold-to-drive via {' + '.join(routes)}; the viewer itself "
            "reports no key releases.\n   If holding does nothing, run "
            "`python -m aow_sim.check_input`. Taps always work.)")
    else:
        import platform
        why = ("install it into THIS interpreter:  pip install -e '.[teleop]'"
               if platform.system() == "Darwin"
               else "no key-state backend exists for this platform")
        hold_help = ("\n  (TAP the arrows to step the command — hold-to-drive "
                     f"needs pyobjc;\n   {why})")
    ball_help = ("\n  1 ball-shot (RL)   0 reset ball"
                 "\n  SPACE roll the ball at the bike (alternating sides)"
                 f"\n  [ / ] throw speed -/+ {_PELT_STEP} m/s "
                 f"(0-{_PELT_MAX:.0f}, starts at {_PELT_SPEED:.1f})") if hockey else ""
    wing_help = (
        "\n  WINGS: 9 extend   4 retract   . shove it over (alternates sides)"
        "\n         Manual only — nothing deploys or hands off by itself. "
        "9/4/. shadow the\n         analytic-mode flick_fwd/flip/pivot for "
        "this session. You can also push\n         by hand: double-click the "
        "bike, then Ctrl + right-drag." if wings else "")
    # Number keys + arrows: MuJoCo's viewer binds every letter A-Z (F=force
    # display, etc.), so letters would double up. Number keys 0-9 are free; 4/5
    # toggle (empty) geom groups harmlessly; arrows are free while unpaused.
    full_keys = (
        "teleop (number keys — MuJoCo's viewer owns the letters):\n"
        "  ↑/↓ throttle / brake-reverse (release to coast down)\n"
        "  ←/→ hold to turn continuously   / re-zero command   "
        "5 stop   2 overlay\n"
        "  ; / \' trail shorter/longer (pen-up 2s 4s 10s inf)   "
        "\\ camera (free/follow/overhead/wheel)\n"
        "- / = slow motion (halve / double, 1x-64x)\n"
        "  ENTER spawn dial: arrows / 6 7 8 pick the heading, - = pick "
        "the floor tilt\n"
        "        (level/2/5/10 deg), BACKSPACE respawns there, ENTER "
        "cancels\n"
        "  " + policy_menu.label_help() + "\n"
        "  analytic-only keys: 6/7 circle L/R   8/9 flick (trajopt "
        "rev/fwd)   3 flick (RL)\n"
        "                      4 flip   . pivot (RL, front wheel "
        "holds its line)"
        + mode_help + ball_help + wing_help + hold_help)
    # The default banner is what changes run to run (policy, sensors) plus the
    # handful of keys used every session. Opt-in modes (--hockey, --wings)
    # keep their key lists, since those were asked for; a missing key-state
    # backend is kept, since it silently changes what holding an arrow does.
    sensors = " · ".join(x for x in (
        f"AHRS {ahrs}" if ahrs_model is not None else "",
        f"odometry {odometry}/{odometry_encoder}" if odo is not None else "")
        if x) or "truth sensors"
    driving = (f"moves/{gen_name[0]}" if c.mode == "general"
               else "the analytic LQR")
    short_keys = (
        f"teleop: driving {driving} · {sensors}\n"
        "  ↑↓←→ drive   5 stop   , policy menu   ENTER spawn dial   "
        "\\ camera   -/= slowmo\n"
        "  (--verbose for every key and the sensor-model notes)"
        + ball_help + wing_help + ("" if routes else hold_help))
    padin = _open_pad(TELEOP_PAD_KEYS, pad)
    if padin is not None:
        pad_help = ("\n  PAD: left stick drive/crab · right stick turn · LB/RB "
                    "snap L/R · Back 180 · A re-aim\n       X lie down · B get"
                    " up · Y reset · RT-LT righting crank · d-pad up/down its"
                    " current · Start camera")
        short_keys += pad_help
        full_keys += pad_help
    teleop_loop(model, data, step, on_key,
                full_keys if verbose else short_keys,
                "aow_sim.run_drive",
                draw=draw_frame,
                show_ui=show_ui,
                slowmo=slowmo,
                paused=paused,
                on_start=on_view,
                pre_step=(None if drive_sim[0] is None and crank_servo is None
                          and not rig_servos and not gearbox else pre_step),
                stats=None if frame_stats is None else FrameStats(frame_stats))
    # teleop_loop returns when the operator closes the viewer, so this is the
    # natural flush point. Ctrl-C bypasses it -- accepted, since a session
    # abandoned that way is usually one you did not want kept.
    if padin is not None:
        padin.pad.close()
    if rec is not None:
        _rec_write(rec, record, params, gen_name[0], c.mode)
    return c      # returned so the input model can be driven headlessly


if __name__ == "__main__":
    import mujoco.viewer  # noqa: F401

    main()
