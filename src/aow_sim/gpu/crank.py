"""The righting crank's servo, `CurrentBasedPositionServo.pre_step`
(righting_servo.c), as a Warp kernel, with GeneralEnv's overload trip
(`_heat_step`) folded in after it.

One substep, per world: the 4 ms command delay (a ring of goals), the
position PID clipped at Goal Current, GraphLaw's torque inside what full duty
can give at this speed, LinkageLoad's pin friction, GearboxFriction.update,
the torque into `qfrc_applied` and the friction into the per-world
`dof_frictionloss`; then the trip's charge from the current just computed.

Differences from the C, all forced:
  * float32, as MJWarp. The current law's inverse stops at a float tolerance
    instead of 1e-13, so agreement is to ~1e-5 relative, not to the bit.
  * The friction row is found by (type, id), as gpu/gearbox.py does: MJWarp
    numbers its rows with atomic counters, so the C's fixed row `ne + below`
    does not hold.
  * No `set_give` horn and no line law: `const_from` refuses both (the C
    refuses them too and falls back to Python).
  * No clock-went-back check: `reset_crank` is called for every world that
    resets, as GeneralEnv.reset calls `self._crank.reset`.

Goal Current, the supply and the strength are per world (arrays), set at a
reset, as GeneralEnv draws them there.
"""
from __future__ import annotations

import mujoco
import warp as wp

from ..righting_servo import AMPS_PER_COUNT, RPM, GraphLaw

FRICTION_DOF = int(mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)
NC_MAX = 16


@wp.struct
class CrankConst:
    aid: int
    qadr: int
    dadr: int
    nc: int
    kp: float
    kd: float
    rpm: float
    i0: float
    i_max: float
    t_max: float
    cl: wp.vec4
    ct: wp.vec4
    r0: float
    rc: float
    n_top: float
    slope_stall: float
    slope_top: float
    t_stall: float
    t_top: float
    f_base: float
    f_base_q2: float
    s0: float
    sc: float
    fr0: float
    frc: float
    w_stick: float
    has_link: int
    crank: int          # body id
    adr_crank: int      # sensordata: the chassis on the crank
    mu: float
    rj: float
    rp: float
    # the two sides, left then right: body / site / body ids, sensordata
    # addresses, LinkageLoad's per-side knobs (1 and 0 as fitted)
    coupler: wp.vec2i
    site: wp.vec2i
    wing: wp.vec2i
    adr_c: wp.vec2i
    adr_w: wp.vec2i
    k: wp.vec2
    kw: wp.vec2
    pre_c: wp.vec2
    pre_r: wp.vec2
    pre_w: wp.vec2
    # the overload trip (GeneralEnv._heat_step); floor_a < 0: none
    floor_a: float
    charge_as: float
    cool_s: float
    dt: float           # the physics step


def const_from(srv, overload: dict | None, dt: float) -> CrankConst:
    """The constants of a live, reset `CurrentBasedPositionServo` (GeneralEnv's
    `_crank`) and its config's `overload` block."""
    law, f = srv.law, srv.friction
    if srv.give is not None or not isinstance(law, GraphLaw):
        raise NotImplementedError("the port covers the graph law with a rigid horn")
    if f._touch is not None:
        raise NotImplementedError("a crank friction read off a touch sensor")
    if srv.nc > NC_MAX:
        raise NotImplementedError(f"a command delay of {srv.nc} steps")
    c = CrankConst()
    c.aid = -1 if srv.aid is None else int(srv.aid)
    if c.aid < 0:
        raise NotImplementedError("the goal must come from a ctrl slot")
    c.qadr, c.dadr, c.nc = int(srv.qadr), int(srv.dadr), int(srv.nc)
    c.kp, c.kd, c.rpm = float(srv.kp_a), float(srv.kd_a), float(RPM)
    c.i0, c.i_max, c.t_max = float(law.i0), float(law.i_max), float(law.t_max)
    c.cl = wp.vec4(*(float(x) for x in law.cl))
    c.ct = wp.vec4(*(float(x) for x in law.ct))
    c.r0, c.rc, c.n_top = float(law.r0), float(law.rc), float(law.n_top)
    c.slope_stall, c.slope_top = float(law.slope_stall), float(law.slope_top)
    c.t_stall, c.t_top = float(law.t_stall), float(law.t_top)
    c.f_base, c.f_base_q2 = float(f.base), float(f.base_q2)
    c.s0, c.sc, c.fr0, c.frc = float(f.s0), float(f.sc), float(f.r0), float(f.rc)
    c.w_stick = float(f.w_stick)
    ll = srv.linkage_load
    c.has_link = 0 if ll is None else 1
    if ll is not None:
        c.crank, c.adr_crank = int(ll.crank), int(ll.adr["swing_crank"])
        c.mu, c.rj, c.rp = float(ll.mu), float(ll.rj), float(ll.rp)
        s = ll.sides
        c.coupler = wp.vec2i(s[0][0], s[1][0])
        c.site = wp.vec2i(s[0][1], s[1][1])
        c.wing = wp.vec2i(s[0][2], s[1][2])
        c.adr_c = wp.vec2i(s[0][3], s[1][3])
        c.adr_w = wp.vec2i(s[0][4], s[1][4])
        c.k = wp.vec2(*ll.k_side)
        c.kw = wp.vec2(*ll.kw_side)
        c.pre_c = wp.vec2(ll.pre_side[0][0], ll.pre_side[1][0])
        c.pre_r = wp.vec2(ll.pre_side[0][1], ll.pre_side[1][1])
        c.pre_w = wp.vec2(*ll.prew_side)
    c.floor_a = -1.0
    if overload:
        c.floor_a = float(overload["floor_a"])
        c.charge_as = float(overload["charge_as"])
        c.cool_s = float(overload["cool_s"])
    c.dt = float(dt)
    return c


class CrankState:
    """Per-world state: the command ring, the law's warm start, the outputs
    (torque at the output shaft, Present Current [A], duty), the trip's charge
    and flag, and the per-world settings drawn at a reset."""

    def __init__(self, n: int, device=None):
        z = lambda *s, dt=float: wp.zeros(s, dtype=dt, device=device)
        self.cmd = z(n, NC_MAX)
        self.k = z(n, dt=int)
        self.t_guess = z(n)
        self.torque = z(n)
        self.current = z(n)
        self.duty = z(n)
        self.heat = z(n)
        self.tripped = z(n, dt=int)
        self.goal_counts = z(n)
        self.supply = wp.full(n, 1.0, dtype=float, device=device)
        self.strength = wp.full(n, 1.0, dtype=float, device=device)


@wp.func
def _law_current(c: CrankConst, t: float) -> float:
    t = wp.max(t, 0.0)
    return c.cl[0] + t * (c.cl[1] + t * (c.cl[2] + t * c.cl[3]))


@wp.func
def _law_torque(c: CrankConst, a: float, guess: float) -> wp.vec2:
    """(motor torque, the new warm start) for a current of magnitude a [A]."""
    if a <= c.i0:
        return wp.vec2(0.0, guess)
    if a >= c.i_max:
        return wp.vec2(c.t_max, guess)
    lo = float(0.0)
    hi = c.t_max
    t = 0.5 * hi
    if guess > 0.0 and guess < hi:
        t = guess
    for _i in range(40):
        f = c.cl[0] + t * (c.cl[1] + t * (c.cl[2] + t * c.cl[3])) - a
        if f > 0.0:
            hi = t
        else:
            lo = t
        d = c.cl[1] + t * (2.0 * c.cl[2] + t * 3.0 * c.cl[3])
        tn = float(-1.0)
        if d > 0.0:
            tn = t - f / d
        if not (lo < tn and tn < hi):
            tn = 0.5 * (lo + hi)
        step = tn - t
        t = tn
        if wp.abs(step) < 1.0e-7 or hi - lo < 1.0e-7:
            break
    return wp.vec2(t, t)


@wp.func
def _law_full(c: CrankConst, n: float, s: float) -> float:
    if s <= 0.0:
        return 0.0
    x = n / s
    if x <= 0.0:
        return s * (c.t_stall + c.slope_stall * x)
    if x >= c.n_top:
        return s * (c.t_top + c.slope_top * (x - c.n_top))
    return s * ((1.0 + c.rc) * (c.ct[0] + x * (c.ct[1] + x * (c.ct[2] + x * c.ct[3])))
                + c.r0)


@wp.func
def _inplane(sd: wp.array2d(dtype=float), world: int, a: int) -> float:
    y = sd[world, a + 1]
    z = sd[world, a + 2]
    return wp.sqrt(y * y + z * z)


@wp.func
def _linkage_load(c: CrankConst, world: int, xpos: wp.array2d(dtype=wp.vec3),
                  xmat: wp.array2d(dtype=wp.mat33), site_xpos: wp.array2d(dtype=wp.vec3),
                  sd: wp.array2d(dtype=float)) -> float:
    m = xmat[world, c.crank]
    o = xpos[world, c.crank]
    e1 = wp.vec3(m[0, 1], m[1, 1], m[2, 1])      # the crank's own y, z: the plane
    e2 = wp.vec3(m[0, 2], m[1, 2], m[2, 2])
    L = c.rj * _inplane(sd, world, c.adr_crank)
    pre = float(0.0)
    for i in range(2):
        pa = xpos[world, c.coupler[i]] - o
        pb = site_xpos[world, c.site[i]] - o
        pp = xpos[world, c.wing[i]] - o
        a0 = wp.dot(pa, e1)
        a1 = wp.dot(pa, e2)
        b0 = wp.dot(pb, e1)
        b1 = wp.dot(pb, e2)
        w0 = wp.dot(pp, e1)
        w1 = wp.dot(pp, e2)
        bp0 = b0 - w0
        bp1 = b1 - w1
        ba0 = b0 - a0
        ba1 = b1 - a1
        m11 = -bp1
        m12 = ba1
        m21 = bp0
        m22 = -ba0
        r1 = -a1
        r2 = a0
        det = m11 * m22 - m12 * m21
        cp = float(0.0)
        rp = float(0.0)
        ww = float(0.0)
        if not (wp.abs(det) < 1.0e-9):
            w4 = (r1 * m22 - m12 * r2) / det
            w3 = (m11 * r2 - r1 * m21) / det
            cp = wp.abs(w3 - 1.0)
            rp = wp.abs(w3 - w4)
            ww = wp.abs(w4)
        L += c.rp * (_inplane(sd, world, c.adr_c[i]) * (cp + rp) * c.k[i]
                     + _inplane(sd, world, c.adr_w[i]) * ww * c.kw[i])
        pre += c.pre_c[i] * cp + c.pre_r[i] * rp + c.pre_w[i] * ww
    return c.mu * L + pre


@wp.kernel
def pre_step(c: CrankConst, ctrl: wp.array2d(dtype=float),
             qpos: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float),
             xpos: wp.array2d(dtype=wp.vec3), xmat: wp.array2d(dtype=wp.mat33),
             site_xpos: wp.array2d(dtype=wp.vec3), sensordata: wp.array2d(dtype=float),
             efc_type: wp.array2d(dtype=int), efc_id: wp.array2d(dtype=int),
             efc_force: wp.array2d(dtype=float), nefc: wp.array(dtype=int),
             cmd: wp.array2d(dtype=float), kk: wp.array(dtype=int),
             t_guess: wp.array(dtype=float), goal_counts: wp.array(dtype=float),
             supply: wp.array(dtype=float), strength: wp.array(dtype=float),
             torque: wp.array(dtype=float), current: wp.array(dtype=float),
             duty: wp.array(dtype=float), heat: wp.array(dtype=float),
             tripped: wp.array(dtype=int), qfrc_applied: wp.array2d(dtype=float),
             frictionloss: wp.array2d(dtype=float)):
    world = wp.tid()
    # the command delay
    k = kk[world]
    k1 = (k + 1) % c.nc
    cmd[world, k] = ctrl[world, c.aid]
    goal = cmd[world, k1]
    kk[world] = k1

    q = qpos[world, c.qadr]
    w = qvel[world, c.dadr]
    i_goal = goal_counts[world] * AMPS_PER_COUNT
    i = wp.clamp(c.kp * (goal - q) - c.kd * w, -i_goal, i_goal)

    # torque_for
    sup = supply[world]
    st = strength[world]
    tau = float(0.0)
    u = float(0.0)
    sat = int(0)
    r = _law_torque(c, wp.abs(i), t_guess[world])
    t_guess[world] = r[1]
    td = r[0]
    if td > 0.0:
        sg = float(-1.0)
        if i > 0.0:
            sg = 1.0
        n = sg * w * c.rpm
        hi = st * _law_full(c, n, sup)
        lo = -st * _law_full(c, -n, sup)
        td = td * st
        if td > hi:
            tau = sg * hi
            u = sg
            sat = 1
        elif td < lo:
            tau = sg * lo
            u = -sg
            sat = 1
        else:
            tau = sg * td
            u = sg * ((td / st / c.t_stall + n / c.n_top) / sup)
    cur = i
    if sat == 1:
        cur = float(0.0)
        if tau != 0.0:
            cur = wp.sign(tau) * _law_current(c, wp.abs(tau) / st)

    extra = float(0.0)
    if c.has_link == 1:
        extra = _linkage_load(c, world, xpos, xmat, site_xpos, sensordata)

    # GearboxFriction.update; the row found by (type, id)
    a = wp.abs(tau)
    f0 = c.fr0
    fc = c.frc
    helping = int(0)
    if w > -c.w_stick and w < c.w_stick:
        f0 = c.s0
        fc = c.sc
        row = int(-1)
        nr = wp.min(nefc[world], efc_type.shape[1])
        for rr in range(nr):
            if efc_type[world, rr] == FRICTION_DOF and efc_id[world, rr] == c.dadr:
                row = rr
        if row < 0:
            helping = 1
        elif efc_force[world, row] * tau >= 0.0:
            helping = 1
    elif w * tau < 0.0:
        helping = 1
    F = float(0.0)
    if helping == 1:
        F = (f0 + fc * a) / (1.0 - fc)
    else:
        F = (f0 + fc * a) / (1.0 + fc)
    b = c.f_base + c.f_base_q2 * q * q + extra
    frictionloss[world, c.dadr] = b + F
    qfrc_applied[world, c.dadr] = tau
    torque[world] = tau
    current[world] = cur
    duty[world] = u

    # the overload trip, on this step's current (GeneralEnv._heat_step)
    if c.floor_a >= 0.0:
        ai = wp.abs(cur)
        h = heat[world]
        if ai > c.floor_a:
            h = h + c.dt * (ai - c.floor_a) / c.charge_as
        else:
            h = wp.max(0.0, h - c.dt / c.cool_s)
        heat[world] = h
        if h >= 1.0:
            tripped[world] = 1


def launch_pre_step(c: CrankConst, s: CrankState, m, d):
    """One substep for every world; `m`, `d` are MJWarp's Model and Data."""
    wp.launch(pre_step, dim=d.qpos.shape[0], inputs=[
        c, d.ctrl, d.qpos, d.qvel, d.xpos, d.xmat, d.site_xpos, d.sensordata,
        d.efc.type, d.efc.id, d.efc.force, d.nefc,
        s.cmd, s.k, s.t_guess, s.goal_counts, s.supply, s.strength,
        s.torque, s.current, s.duty, s.heat, s.tripped,
        d.qfrc_applied, m.dof_frictionloss], device=d.qpos.device)


@wp.kernel
def reset_crank(c: CrankConst, done: wp.array(dtype=int), ctrl: wp.array2d(dtype=float),
                cmd: wp.array2d(dtype=float), kk: wp.array(dtype=int),
                torque: wp.array(dtype=float), current: wp.array(dtype=float),
                duty: wp.array(dtype=float), heat: wp.array(dtype=float),
                tripped: wp.array(dtype=int), qfrc_applied: wp.array2d(dtype=float)):
    """`CurrentBasedPositionServo.reset` for the worlds with done 1, after the
    goal has been written to ctrl: the ring full of that goal, the outputs
    and the applied torque 0, and the trip cleared (GeneralEnv.reset)."""
    world = wp.tid()
    if done[world] == 0:
        return
    g = ctrl[world, c.aid]
    for j in range(NC_MAX):
        cmd[world, j] = g
    kk[world] = 0
    torque[world] = 0.0
    current[world] = 0.0
    duty[world] = 0.0
    heat[world] = 0.0
    tripped[world] = 0
    qfrc_applied[world, c.dadr] = 0.0


@wp.struct
class PowerConst:
    steer_act: int
    inv_stall: float     # 1 / the steer XC330's nominal force range (the crank's too)
    motor_a: int
    motor_b: int
    k_drive: float       # belt / stall: a drive motor's ctrl to its share of stall


def power_const_from(env) -> PowerConst:
    """GeneralEnv._power_share's constants."""
    c = PowerConst()
    c.steer_act = int(env._cu_ids[0])
    c.inv_stall = float(env._cu_inv_stall[0])
    dr = env._drive
    c.motor_a, c.motor_b = (int(i) for i in dr.motor_id)
    c.k_drive = float(dr.belt / dr.stall)
    return c


@wp.kernel
def add_power(c: PowerConst, actuator_force: wp.array2d(dtype=float),
              ctrl: wp.array2d(dtype=float), torque: wp.array(dtype=float),
              power: wp.array(dtype=float)):
    """GeneralEnv._power_share after a substep, summed into `power`: the four
    motors' (torque / stall)^2."""
    world = wp.tid()
    st = actuator_force[world, c.steer_act] * c.inv_stall
    a = ctrl[world, c.motor_a] * c.k_drive
    b = ctrl[world, c.motor_b] * c.k_drive
    k = torque[world] * c.inv_stall
    power[world] = power[world] + st * st + a * a + b * b + k * k
