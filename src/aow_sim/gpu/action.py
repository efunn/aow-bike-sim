"""The policy-step half of `GeneralEnv.step` before physics, as a Warp
kernel: clip and scale the action (`flick_spec.scale_action`), integrate the
steer RATE into a position target kept within STEER_LEAD_MAX of the measured
steer (`steer.advance_target`), and mix hub + differential into the two
drive commands (`balance.mix`). The full 3-channel action only -- v3's -- plus,
in `apply_crank`, a 4th channel that drives the righting crank's goal at a
rate (GeneralEnv's `crank:` block with `rate: true`).
"""
from __future__ import annotations

import warp as wp


@wp.struct
class ActConst:
    steer_rate_max: float
    hub_max: float
    diff_max: float
    dt: float          # control period
    lead_max: float    # steer.STEER_LEAD_MAX
    r_rear: float      # omni wheel outer radius
    steer_q: int       # qpos address of steer_joint
    ctrl_a: int
    ctrl_b: int
    ctrl_steer: int


def const_from(env) -> ActConst:
    from ..control.steer import STEER_LEAD_MAX
    crank_rate = bool(env.crank_cfg) and bool(env.crank_cfg.get("rate"))
    if not env.full or ((env.act_wings or env.act_swing) and not crank_rate) or \
            env.diff_fade[1] > env.diff_fade[0]:
        raise NotImplementedError("the port covers the plain 3-channel action "
                                  "(and the crank at a rate, apply_crank)")
    c = ActConst()
    c.steer_rate_max = float(env.bounds.steer_rate_max)
    c.hub_max = float(env.bounds.hub_max)
    c.diff_max = float(env.bounds.diff_max)
    c.dt = float(env.ctrl_dt)
    c.lead_max = float(STEER_LEAD_MAX)
    c.r_rear = float(env._r_rear)
    c.steer_q = int(env._sj)
    c.ctrl_a, c.ctrl_b, c.ctrl_steer = (int(env._aid[k]) for k in ("drive_a", "drive_b", "steer"))
    return c


@wp.kernel
def apply_action(c: ActConst, action: wp.array2d(dtype=float),
                 qpos: wp.array2d(dtype=float), steer_target: wp.array(dtype=float),
                 ctrl: wp.array2d(dtype=float)):
    world = wp.tid()
    rate = wp.clamp(action[world, 0], -1.0, 1.0) * c.steer_rate_max
    hub = wp.clamp(action[world, 1], -1.0, 1.0) * c.hub_max
    diff = wp.clamp(action[world, 2], -1.0, 1.0) * c.diff_max
    measured = qpos[world, c.steer_q]
    t = steer_target[world] + rate * c.dt
    t = wp.clamp(t, measured - c.lead_max, measured + c.lead_max)
    steer_target[world] = t
    common = hub / c.r_rear
    ctrl[world, c.ctrl_a] = common + 0.5 * diff
    ctrl[world, c.ctrl_b] = common - 0.5 * diff
    ctrl[world, c.ctrl_steer] = t


def launch_apply_action(c: ActConst, action, qpos, steer_target, ctrl):
    wp.launch(apply_action, dim=action.shape[0],
              inputs=[c, action, qpos, steer_target, ctrl], device=action.device)


# -- the righting crank, the 4th channel (GeneralEnv `crank:` with `rate: true`) --

@wp.struct
class CrankActConst:
    rate_max: float     # bounds.wing_rate_max [rad/s]
    dt: float
    stroke: float       # env.wing_max [rad]
    lead: float         # crank.lead_deg [deg]
    lead_end: float     # crank.lead_end_deg
    ease_from: float    # crank.ease_from_deg
    center: float       # crank.center_deg
    blend: float        # GeneralEnv.CRANK_OFF_BLEND [rad]
    crank_q: int        # qpos address of the crank's joint
    ctrl_wings: int


def crank_const_from(env) -> CrankActConst:
    """GeneralEnv's crank as a goal moved at a rate (general_spec.crank_goal,
    `rate: true`): crank_side is then always 0, so there is no latch to port."""
    cfg = env.crank_cfg
    if not cfg or not cfg.get("rate"):
        raise NotImplementedError("the port covers the crank driven at a rate")
    if not env.full or env.diff_fade[1] > env.diff_fade[0]:
        raise NotImplementedError("the port covers the plain full action")
    c = CrankActConst()
    c.rate_max = float(env.bounds.wing_rate_max)
    c.dt = float(env.ctrl_dt)
    c.stroke = float(env.wing_max)
    c.lead, c.lead_end = float(cfg["lead_deg"]), float(cfg["lead_end_deg"])
    c.ease_from, c.center = float(cfg["ease_from_deg"]), float(cfg["center_deg"])
    c.blend = float(env.CRANK_OFF_BLEND)
    c.crank_q = int(env._wj)
    c.ctrl_wings = int(env._aid["wings"])
    return c


@wp.func
def crank_offset_at(blend: float, lo: float, hi: float, q: float) -> float:
    """GeneralEnv._crank_off_at: what the servo reads minus the crank [rad]."""
    f = 0.5 * (1.0 + wp.clamp(q / blend, -1.0, 1.0))
    return lo + f * (hi - lo)


@wp.kernel
def apply_crank(c: CrankActConst, action: wp.array2d(dtype=float),
                qpos: wp.array2d(dtype=float), wing: wp.array(dtype=float),
                crank_off: wp.array2d(dtype=float), ctrl: wp.array2d(dtype=float)):
    """crank_goal with `rate`, on the crank as its servo reads it, then the
    servo's goal back in the crank's frame (GeneralEnv.step)."""
    world = wp.tid()
    rate = wp.clamp(action[world, 3], -1.0, 1.0) * c.rate_max
    q = qpos[world, c.crank_q]
    lo = crank_off[world, 0]
    hi = crank_off[world, 1]
    crank = q + crank_offset_at(c.blend, lo, hi, q)
    goal = wp.clamp(wing[world] + rate * c.dt, -c.stroke, c.stroke)
    lead = c.lead
    if (goal - crank) * crank > 0.0:                    # further out
        f = wp.clamp((wp.degrees(wp.abs(crank)) - c.ease_from) / (c.center - c.ease_from),
                     0.0, 1.0)
        lead = lead + (c.lead_end - lead) * f
    lr = wp.radians(lead)
    goal = wp.clamp(goal, crank - lr, crank + lr)
    wing[world] = goal
    ctrl[world, c.ctrl_wings] = goal - crank_offset_at(c.blend, lo, hi, q)


def launch_apply_crank(c: CrankActConst, action, qpos, wing, crank_off, ctrl):
    wp.launch(apply_crank, dim=action.shape[0],
              inputs=[c, action, qpos, wing, crank_off, ctrl], device=action.device)
