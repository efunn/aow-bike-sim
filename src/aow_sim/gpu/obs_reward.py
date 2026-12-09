"""The policy-step half of `GeneralEnv.step` after physics, as a Warp kernel:
the heading update (the AHRS yaw, integrated as wrapped deltas), the
observation (`general_spec.build_obs`, the sensor-fed v3 layout: AHRS
attitude and rates, odometry velocity, pitch observed), the reward (scored on
TRUTH, `extract_state`), the curriculum's tracking sum, fall and truncation.

v3's recipe only: no velocity window, no wings, no hub-idle or copper term
(const_from refuses them). Observation layout, 17 entries:
  0 roll  1 roll_rate  2 yaw_rate  3 sin 2 steer  4 cos 2 steer  5 steer_rate
  6 v_lon  7 v_lat  8 v_cmd_lon  9 v_cmd_lat  10 sin psi_err  11 cos psi_err
  12-14 prev action (the one just applied)  15 pitch  16 pitch_rate
and with `obs_style` three more, the style bit (17) and sin/cos of the front
wheel's world heading against its latch (18-19), whose reward term pays for
the wheel staying where it was when the bit came on (general_spec.wheel_err).
With `obs_detent` three more after those: sin/cos of the detent phase from
the world's flip (general_spec.detent_angle) and the odometry's filtered
diff rate over diff_max.

THE CRANK (`crank_on`, general_rl_rate3's recipe, 2026-12-09): two entries
after pitch -- the crank as its servo reads it and its rate (17, 18), the
detent's three moving to 19-21 -- and two at the end: the crank's last action
and its goal less its reading (22, 23). The reward: what is earned (speed,
heading, alive, the upright cost) faded with the roll (`upright_fade_deg`),
the motors' power, a wing holding the bike down (`w_held`), the crank's own
effort and smoothness, the trip (`penalty_overload`, the end of the episode).
Falls go on: `penalty_fall` once per fall, up again after `up_hold` slow
steps inside `up_deg`, cut (truncated) after `down_max` steps down. A world
cut that way reaches the curriculum as a zero score, as GeneralEnv's `lost`.
No scrape term: `w_scrape` must be 0 here (the plan doc, "Scrape: for later").
"""
from __future__ import annotations

import numpy as np
import warp as wp

from . import commands as gcmd

OBS_DIM = 17                  # v3; + 3 with obs_style, + 3 with obs_detent (obs_dim_for)


@wp.struct
class RewConst:
    w_vel: float
    w_head: float
    w_alive: float
    w_upright: float
    w_pitch: float
    w_effort: float
    ws0: float
    ws1: float
    ws2: float
    sigma_v: float
    sigma_psi: float
    penalty_fall: float
    fall: float
    max_steps: int
    steer_q: int
    steer_d: int
    steer_rate_on: int    # obs[5] from the odometry's Pi-style steer rate
    style_on: int         # obs[17:20] the style bit and wheel error; w_style paid
    w_style: float
    style_mult: int       # GeneralEnv.style_form: 0 "add", 1 "mult" (x w_head r_head)
    sigma_style: float    # [rad]
    cos_rake: float
    detent_on: int        # obs[det_i:det_i+3] the detent phase and diff rate
    det_i: int
    det_qa: int
    det_qb: int
    det_ga: float
    det_gb: float
    det_period: float
    det_flip: float       # flip - phase [rad]: DrivetrainSim.flip's offset
    inv_diff_max: float
    # the crank (crank_on 1; everything below unread otherwise)
    crank_on: int
    swing_i: int          # obs index of the crank's reading (17)
    lead_i: int           # obs index of its last action (22); +1 its lead
    crank_q: int
    crank_d: int
    blend: float          # GeneralEnv.CRANK_OFF_BLEND
    ws3: float
    fade0: float          # upright_fade [rad]
    fade1: float
    w_power: float
    inv_sub: float        # 1 / substeps: the power sum's mean
    w_held: float
    held_roll: float      # 78 deg
    wing_max: float
    penalty_overload: float
    up_roll: float
    up_rate: float
    up_hold: int
    down_max: int


def crank_recipe(env) -> bool:
    """GeneralEnv runs the crank as general_rl_rate3 does: a rate, falls that
    go on, the crank and its lead observed. Anything else with a wing is not
    ported."""
    cfg = env.crank_cfg
    return bool(cfg and cfg.get("rate") and env.fall_continues and env.swing
                and env.obs_swing and env.obs_prev_swing and env.act_swing)


def const_from(env) -> RewConst:
    crank = crank_recipe(env)
    if (env.vel_window_s or env.zero_lat or env.wings or (env.swing and not crank)
            or env.w_hub_idle or env.w_copper or not env.obs_pitch
            or env.obs_dim != (OBS_DIM + 3 * int(env.obs_style) + 3 * int(env.obs_detent)
                               + 4 * int(crank))
            or env.wing_touch_fails):
        raise NotImplementedError("the port covers v3's observation and reward "
                                  "(and general_rl_rate3's crank)")
    if crank and (env.w_scrape or env.rw.get("w_wing", 0.0) or env.rw.get("w_wing_late", 0.0)
                  or env.down_max == float("inf")):
        raise NotImplementedError("the crank's port has no scrape or wing-out term, "
                                  "and needs down_max_s")
    rw = env.rw
    c = RewConst()
    c.w_vel, c.w_head, c.w_alive = float(rw["w_vel"]), float(rw["w_head"]), float(rw["w_alive"])
    c.w_upright = float(rw["w_upright"])
    c.w_pitch = float(rw.get("w_pitch", 0.0))
    c.w_effort = float(rw["w_effort"])
    c.ws0, c.ws1, c.ws2 = (float(x) for x in env.w_smooth[:3])
    c.sigma_v, c.sigma_psi = float(env.sigma_v), float(env.sigma_psi)
    c.penalty_fall = float(rw["penalty_fall"])
    c.fall = float(env.fall)
    c.max_steps = int(env.max_steps)
    c.steer_q, c.steer_d = int(env._sj), int(env._sd)
    c.steer_rate_on = int(env._steer_rate is not None)
    c.style_on = int(env.obs_style)
    c.w_style, c.sigma_style = float(env.w_style), float(env.sigma_style)
    c.style_mult = int(env.style_form == "mult")
    c.cos_rake = float(np.cos(env._rake))
    c.detent_on = int(env.obs_detent)
    c.det_i = OBS_DIM + 3 * int(env.obs_style) + 2 * int(crank)
    c.det_qa, c.det_qb = 0, 0
    c.det_ga = c.det_gb = c.det_period = c.det_flip = c.inv_diff_max = 0.0
    if env.obs_detent:
        dr = env._drive
        c.det_qa, c.det_qb = int(dr.in_q[0]), int(dr.in_q[1])
        c.det_ga, c.det_gb = float(dr.ga), float(dr.gb)
        c.det_period = float(dr.period)
        c.det_flip = float((dr.flip - dr.phase) % dr.period)
        c.inv_diff_max = 1.0 / float(env.bounds.diff_max)
    c.crank_on = int(crank)
    c.swing_i = OBS_DIM + 3 * int(env.obs_style)
    c.lead_i = c.det_i + 3 * int(env.obs_detent)
    c.ws3 = 0.0
    c.crank_q = c.crank_d = c.up_hold = c.down_max = 0
    c.blend = c.fade0 = c.fade1 = c.w_power = c.inv_sub = c.w_held = 0.0
    c.held_roll = c.wing_max = c.penalty_overload = c.up_roll = c.up_rate = 0.0
    if crank:
        c.crank_q, c.crank_d = int(env._wj), int(env._wd)
        c.blend = float(env.CRANK_OFF_BLEND)
        c.ws3 = float(env.w_smooth[3])
        c.fade0, c.fade1 = (float(x) for x in env.fade)
        c.w_power, c.inv_sub = float(env.w_power), 1.0 / float(env.substeps)
        c.w_held, c.held_roll = float(env.w_held), float(np.deg2rad(78.0))
        c.wing_max = float(env.wing_max)
        c.penalty_overload = float(rw["penalty_overload"])
        c.up_roll, c.up_rate, c.up_hold = float(env.up_roll), float(env.up_rate), int(env.up_hold)
        c.down_max = int(env.down_max)
    return c


class CrankArrays:
    """The per-world arrays the crank's obs and reward read and keep: the
    blades' read offsets and the goal (gpu/action.py), the motors' power summed
    over the substeps, the trip (gpu/crank.py), and the down / up-again state
    (GeneralEnv._track_down). Unread with crank_on 0, where `dummy` gives
    one-element stand-ins."""

    def __init__(self, n: int, device=None):
        z = lambda *s, dt=float: wp.zeros(s, dtype=dt, device=device)
        self.crank_off = z(n, 2)
        self.wing = z(n)
        self.power = z(n)
        self.tripped = z(n, dt=int)
        self.down = z(n, dt=int)
        self.falls = z(n, dt=int)
        self.ups = z(n, dt=int)
        self.still = z(n, dt=int)
        self.down_steps = z(n, dt=int)

    @classmethod
    def dummy(cls, device=None):
        return cls(1, device)

    def args(self):
        return [self.crank_off, self.wing, self.power, self.tripped, self.down,
                self.falls, self.ups, self.still, self.down_steps]


@wp.func
def detent_obs(c: RewConst, world: int, qpos: wp.array2d(dtype=float),
               phase: wp.array(dtype=float), obs: wp.array2d(dtype=float)):
    """obs[det_i], obs[det_i+1]: general_spec.detent_angle's sin, cos."""
    phi = c.det_ga * qpos[world, c.det_qa] + c.det_gb * qpos[world, c.det_qb]
    x = (phi - phase[world] - c.det_flip) / c.det_period
    a = 2.0 * wp.pi * (x - wp.floor(x))
    obs[world, c.det_i] = wp.sin(a)
    obs[world, c.det_i + 1] = wp.cos(a)


@wp.func
def wrap_pi(x: float):
    return wp.atan2(wp.sin(x), wp.cos(x))


@wp.func
def crank_read(c: RewConst, world: int, qpos: wp.array2d(dtype=float),
               crank_off: wp.array2d(dtype=float)) -> float:
    """GeneralEnv._crank_read: the crank as its servo reads it [rad]."""
    q = qpos[world, c.crank_q]
    f = 0.5 * (1.0 + wp.clamp(q / c.blend, -1.0, 1.0))
    lo = crank_off[world, 0]
    return q + lo + f * (crank_off[world, 1] - lo)


@wp.kernel
def obs_reward(c: RewConst, qpos: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float),
               ahrs_quat: wp.array2d(dtype=float), ahrs_gyro: wp.array2d(dtype=float),
               odo_lon: wp.array(dtype=float), odo_lat: wp.array(dtype=float),
               steer_rate: wp.array(dtype=float),
               v_cmd_w: wp.array2d(dtype=float), psi_cmd: wp.array(dtype=float),
               style: wp.array(dtype=float), latch_obs: wp.array(dtype=float),
               latch_true: wp.array(dtype=float),
               phase: wp.array(dtype=float), w_diff: wp.array(dtype=float),
               psi: wp.array(dtype=float), raw_prev: wp.array(dtype=float),
               action: wp.array2d(dtype=float), prev_a: wp.array2d(dtype=float),
               step: wp.array(dtype=int), track_sum: wp.array(dtype=float),
               track_n: wp.array(dtype=int),
               obs: wp.array2d(dtype=float), reward: wp.array(dtype=float),
               terminated: wp.array(dtype=int), truncated: wp.array(dtype=int),
               crank_off: wp.array2d(dtype=float), wing: wp.array(dtype=float),
               power: wp.array(dtype=float), tripped: wp.array(dtype=int),
               down: wp.array(dtype=int), falls: wp.array(dtype=int),
               ups: wp.array(dtype=int), still: wp.array(dtype=int),
               down_steps: wp.array(dtype=int)):
    world = wp.tid()
    # the AHRS attitude (wxyz): roll, textbook pitch, yaw
    qw = ahrs_quat[world, 0]
    qx = ahrs_quat[world, 1]
    qy = ahrs_quat[world, 2]
    qz = ahrs_quat[world, 3]
    a_roll = wp.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    a_pitch = wp.asin(wp.clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
    a_yaw = wp.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    # heading: the AHRS yaw, integrated as a wrapped delta
    d = a_yaw - raw_prev[world]
    ps = psi[world] + wp.atan2(wp.sin(d), wp.cos(d))
    psi[world] = ps
    raw_prev[world] = a_yaw
    k = step[world] + 1
    step[world] = k

    # TRUTH, for the reward (balance.extract_state)
    tw = qpos[world, 3]
    tx = qpos[world, 4]
    ty = qpos[world, 5]
    tz = qpos[world, 6]
    r21 = 2.0 * (ty * tz + tw * tx)
    r22 = 1.0 - 2.0 * (tx * tx + ty * ty)
    r20 = 2.0 * (tx * tz - tw * ty)
    r10 = 2.0 * (tx * ty + tw * tz)
    r00 = 1.0 - 2.0 * (ty * ty + tz * tz)
    roll = wp.atan2(r21, r22)
    yaw = wp.atan2(r10, r00)
    pitch = wp.asin(wp.clamp(r20, -1.0, 1.0))
    cy = wp.cos(yaw)
    sy = wp.sin(yaw)
    v_lon = cy * qvel[world, 0] + sy * qvel[world, 1]
    v_lat = -sy * qvel[world, 0] + cy * qvel[world, 1]

    # the command in the body frame of the bike's OWN heading
    cp = wp.cos(ps)
    sp = wp.sin(ps)
    v_cl = cp * v_cmd_w[world, 0] + sp * v_cmd_w[world, 1]
    v_ct = -sp * v_cmd_w[world, 0] + cp * v_cmd_w[world, 1]
    psi_err = wrap_pi(psi_cmd[world] - ps)

    steer = qpos[world, c.steer_q]
    obs[world, 0] = a_roll
    obs[world, 1] = ahrs_gyro[world, 0]
    obs[world, 2] = ahrs_gyro[world, 2]
    obs[world, 3] = wp.sin(2.0 * steer)
    obs[world, 4] = wp.cos(2.0 * steer)
    if c.steer_rate_on == 1:
        obs[world, 5] = steer_rate[world]
    else:
        obs[world, 5] = qvel[world, c.steer_d]
    obs[world, 6] = odo_lon[world]
    obs[world, 7] = odo_lat[world]
    obs[world, 8] = v_cl
    obs[world, 9] = v_ct
    obs[world, 10] = wp.sin(psi_err)
    obs[world, 11] = wp.cos(psi_err)
    # prev_action: the action just applied (GeneralEnv since 2026-10-14,
    # and drive._general_compute on the bike)
    obs[world, 12] = action[world, 0]
    obs[world, 13] = action[world, 1]
    obs[world, 14] = action[world, 2]
    obs[world, 15] = -a_pitch               # nose-up positive (extract_state's sign)
    obs[world, 16] = -ahrs_gyro[world, 1]
    if c.style_on == 1:
        e_obs = float(0.0)
        if style[world] == 1.0:
            e_obs = wrap_pi(gcmd.wheel_world(ps, steer, c.cos_rake) - latch_obs[world])
        obs[world, 17] = style[world]
        obs[world, 18] = wp.sin(e_obs)
        obs[world, 19] = wp.cos(e_obs)
    if c.detent_on == 1:
        detent_obs(c, world, qpos, phase, obs)
        obs[world, c.det_i + 2] = w_diff[world] * c.inv_diff_max
    cr = float(0.0)
    if c.crank_on == 1:
        cr = crank_read(c, world, qpos, crank_off)
        obs[world, c.swing_i] = cr
        obs[world, c.swing_i + 1] = qvel[world, c.crank_d]
        obs[world, c.lead_i] = action[world, 3]
        obs[world, c.lead_i + 1] = wing[world] - cr

    # reward
    v_err2 = (v_cl - v_lon) * (v_cl - v_lon) + (v_ct - v_lat) * (v_ct - v_lat)
    r_vel = wp.exp(-v_err2 / (c.sigma_v * c.sigma_v))
    r_head = wp.exp(-(psi_err / c.sigma_psi) * (psi_err / c.sigma_psi))
    a0 = action[world, 0]
    a1 = action[world, 1]
    a2 = action[world, 2]
    d0 = a0 - prev_a[world, 0]
    d1 = a1 - prev_a[world, 1]
    d2 = a2 - prev_a[world, 2]
    if c.crank_on == 0:
        r = (c.w_vel * r_vel + c.w_head * r_head + c.w_alive
             - c.w_upright * roll * roll - c.w_pitch * pitch * pitch
             - c.w_effort * (a0 * a0 + a1 * a1 + a2 * a2)
             - (d0 * c.ws0 * d0 + d1 * c.ws1 * d1 + d2 * c.ws2 * d2))
    else:
        r = c.w_vel * r_vel + c.w_head * r_head + c.w_alive - c.w_upright * roll * roll
    if c.style_on == 1 and style[world] == 1.0:
        # general_spec.wheel_err on truth: the truth yaw, the truth latch
        e = wrap_pi(gcmd.wheel_world(yaw, steer, c.cos_rake) - latch_true[world])
        r_bit = c.w_style * wp.exp(-(e / c.sigma_style) * (e / c.sigma_style))
        if c.style_mult == 1:
            r_bit = c.w_head * r_head * r_bit
        r = r + r_bit
    up = float(1.0)
    if c.crank_on == 1:
        # what is earned, faded with the roll; then the costs (GeneralEnv.step)
        up = wp.clamp((c.fade1 - wp.abs(roll)) / (c.fade1 - c.fade0), 0.0, 1.0)
        a3 = action[world, 3]
        d3 = a3 - prev_a[world, 3]
        held = float(0.0)
        if wp.abs(roll) > c.held_roll:
            held = wp.clamp(wp.sign(roll) * qpos[world, c.crank_q] / c.wing_max, 0.0, 1.0)
        r = (r * up - c.w_pitch * pitch * pitch
             - c.w_power * power[world] * c.inv_sub
             - c.w_held * held
             - c.w_effort * (a0 * a0 + a1 * a1 + a2 * a2 + a3 * a3)
             - (d0 * c.ws0 * d0 + d1 * c.ws1 * d1 + d2 * c.ws2 * d2 + d3 * c.ws3 * d3))
        prev_a[world, 3] = a3
    prev_a[world, 0] = a0
    prev_a[world, 1] = a1
    prev_a[world, 2] = a2
    track_sum[world] = track_sum[world] + 0.5 * (r_vel + r_head) * up
    track_n[world] = track_n[world] + 1

    finite = int(1)
    for i in range(qpos.shape[1]):
        if not wp.isfinite(qpos[world, i]):
            finite = 0
    term = int(0)
    trunc = int(0)
    if c.crank_on == 0:
        if wp.abs(roll) > c.fall or finite == 0:
            r = r - c.penalty_fall
            term = 1
    else:
        # GeneralEnv._track_down: falls go on
        ds = int(0)
        if wp.abs(roll) > c.up_roll:
            ds = down_steps[world] + 1
        down_steps[world] = ds
        if down[world] == 0 and wp.abs(roll) > c.fall:
            down[world] = 1
            falls[world] = falls[world] + 1
            r = r - c.penalty_fall
        else:
            st = int(0)
            if wp.abs(roll) < c.up_roll and wp.abs(qvel[world, 3]) < c.up_rate:
                st = still[world] + 1
            still[world] = st
            if down[world] == 1 and st >= c.up_hold:
                down[world] = 0
                ups[world] = ups[world] + 1
        if tripped[world] == 1:
            r = r - c.penalty_overload
            term = 1
        if finite == 0:
            term = 1
        if ds >= c.down_max:
            trunc = 1
            if term == 0:
                track_sum[world] = 0.0          # GeneralEnv's `lost`: a zero score
    reward[world] = r
    terminated[world] = term
    if k >= c.max_steps:
        trunc = 1
    truncated[world] = trunc


def launch(c: RewConst, qpos, qvel, ahrs_quat, ahrs_gyro, odo_lon, odo_lat,
           steer_rate, v_cmd_w, psi_cmd, style, latch_obs, latch_true, phase, w_diff,
           psi, raw_prev, action, prev_a, step,
           track_sum, track_n, obs, reward, terminated, truncated, crank=None):
    """`crank` a CrankArrays, with crank_on; None otherwise."""
    if crank is None:
        crank = CrankArrays.dummy(qpos.device)
    wp.launch(obs_reward, dim=qpos.shape[0], inputs=[
        c, qpos, qvel, ahrs_quat, ahrs_gyro, odo_lon, odo_lat, steer_rate, v_cmd_w, psi_cmd,
        style, latch_obs, latch_true, phase, w_diff, psi, raw_prev, action, prev_a, step, track_sum, track_n, obs, reward,
        terminated, truncated, *crank.args()], device=qpos.device)


@wp.kernel
def reset_obs(c: RewConst, done: wp.array(dtype=int), qpos: wp.array2d(dtype=float),
              qvel: wp.array2d(dtype=float), ahrs_quat: wp.array2d(dtype=float),
              ahrs_gyro: wp.array2d(dtype=float), odo_lon: wp.array(dtype=float),
              odo_lat: wp.array(dtype=float), v_cmd_w: wp.array2d(dtype=float),
              psi_cmd: wp.array(dtype=float), style: wp.array(dtype=float),
              latch_obs: wp.array(dtype=float), phase: wp.array(dtype=float),
              psi: wp.array(dtype=float), obs: wp.array2d(dtype=float),
              crank_off: wp.array2d(dtype=float), wing: wp.array(dtype=float)):
    """The observation `reset` returns (`GeneralEnv._obs` right after the
    reset): no heading update, no reward, prev_action zero. Reset worlds only."""
    world = wp.tid()
    if done[world] == 0:
        return
    qw = ahrs_quat[world, 0]
    qx = ahrs_quat[world, 1]
    qy = ahrs_quat[world, 2]
    qz = ahrs_quat[world, 3]
    ps = psi[world]
    cp = wp.cos(ps)
    sp = wp.sin(ps)
    psi_err = wrap_pi(psi_cmd[world] - ps)
    steer = qpos[world, c.steer_q]
    obs[world, 0] = wp.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    obs[world, 1] = ahrs_gyro[world, 0]
    obs[world, 2] = ahrs_gyro[world, 2]
    obs[world, 3] = wp.sin(2.0 * steer)
    obs[world, 4] = wp.cos(2.0 * steer)
    if c.steer_rate_on == 1:
        # SimSteerRate right after its reset: a fresh filter, no tick yet.
        # The odometry's priming tick does not advance it, so its array still
        # holds the ended episode's value -- not read here.
        obs[world, 5] = 0.0
    else:
        obs[world, 5] = qvel[world, c.steer_d]
    obs[world, 6] = odo_lon[world]
    obs[world, 7] = odo_lat[world]
    obs[world, 8] = cp * v_cmd_w[world, 0] + sp * v_cmd_w[world, 1]
    obs[world, 9] = -sp * v_cmd_w[world, 0] + cp * v_cmd_w[world, 1]
    obs[world, 10] = wp.sin(psi_err)
    obs[world, 11] = wp.cos(psi_err)
    obs[world, 12] = 0.0
    obs[world, 13] = 0.0
    obs[world, 14] = 0.0
    obs[world, 15] = -wp.asin(wp.clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
    obs[world, 16] = -ahrs_gyro[world, 1]
    if c.style_on == 1:
        e_obs = float(0.0)
        if style[world] == 1.0:
            e_obs = wrap_pi(gcmd.wheel_world(ps, steer, c.cos_rake) - latch_obs[world])
        obs[world, 17] = style[world]
        obs[world, 18] = wp.sin(e_obs)
        obs[world, 19] = wp.cos(e_obs)
    if c.detent_on == 1:
        # a fresh filter: the reset's priming tick has no interval yet
        detent_obs(c, world, qpos, phase, obs)
        obs[world, c.det_i + 2] = 0.0
    if c.crank_on == 1:
        cr = crank_read(c, world, qpos, crank_off)
        obs[world, c.swing_i] = cr
        obs[world, c.swing_i + 1] = qvel[world, c.crank_d]
        obs[world, c.lead_i] = 0.0
        obs[world, c.lead_i + 1] = wing[world] - cr
