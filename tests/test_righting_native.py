"""righting_servo.c against the Python it transcribes, and the sparse solver
setting against the dense one it replaced.

Invalidated by: `CurrentBasedPositionServo.pre_step`, `GraphLaw`, `LinkageLoad`
or `GearboxFriction.update`, on either side.

The Python keeps the linkage's ratios per 1/2000 rad of crank; the C works them
out every step. The test empties that cache each step, and then the two must be
EQUAL, not close: same operations, same order, same rounding.
"""

import mujoco
import numpy as np
import pytest

from aow_sim import native
from aow_sim import righting_servo as rs
from aow_sim.build_model import build_model, load_params

pytestmark = pytest.mark.righting


@pytest.fixture(scope="module")
def params():
    return load_params()


def _fly(params, steps=6000):
    """A crank thrown both ways under a bike that drops, lies and is lifted:
    every branch (drive edge, clip, full duty both ways, sticking, sliding)."""
    m = build_model(params, righting=True, swing_linkage=True)
    d = mujoco.MjData(m)
    srv = rs.CurrentBasedPositionServo.attach(m, params)
    srv.reset(d)
    rng = np.random.default_rng(0)
    log = []
    for k in range(steps):
        if k % 500 == 0:
            d.ctrl[srv.aid] = np.deg2rad(rng.uniform(-115, 115))
            srv.set_goal_current(int(rng.choice([0, 15, 150, 785, 910])))
            srv.set_supply(rng.uniform(0.85, 1.05))
            srv.strength = rng.uniform(0.8, 1.05)
        if srv.linkage_load is not None:
            srv.linkage_load._cache.clear()
        srv.pre_step(d)
        log.append((srv.torque, srv.current, srv.duty, srv.friction.load, srv.friction.extra,
                    m.dof_frictionloss[srv.dadr], d.qfrc_applied[srv.dadr],
                    d.qpos[srv.qadr], d.qvel[srv.dadr]))
        mujoco.mj_step(m, d)
    return np.array(log), srv


def test_the_c_is_the_python_bit_for_bit(params, monkeypatch):
    if native.load("righting_servo") is None:
        pytest.skip("no C compiler")
    monkeypatch.setenv("AOW_NATIVE", "1")
    c, sc = _fly(params)
    monkeypatch.setenv("AOW_NATIVE", "0")
    py, sp = _fly(params)
    assert sc._step is not None and sp._step is None     # two paths, not one twice
    # the branches were reached
    tau, cur, duty, w = py[:, 0], py[:, 1], py[:, 2], py[:, 8]
    assert (np.abs(duty) == 1.0).any() and (tau == 0).any() and (tau * w < 0).any()
    assert (np.abs(w) < sp.friction.w_stick).any() and (np.abs(w) > 1.0).any()
    np.testing.assert_array_equal(c, py)


def test_a_reset_clock_and_another_data_start_over(params):
    m = build_model(params, righting=True, swing_linkage=True)
    srv = rs.CurrentBasedPositionServo.attach(m, params)
    d = mujoco.MjData(m)

    def go(d, goal, n=40):
        d.ctrl[srv.aid] = goal
        for _ in range(n):
            srv.pre_step(d)
            mujoco.mj_step(m, d)
        return d.qpos.copy()
    first = go(d, 0.5)
    mujoco.mj_resetData(m, d)
    srv.law._t_guess = 0.0
    again = go(d, 0.5)
    np.testing.assert_allclose(again, first, atol=1e-9)
    other = mujoco.MjData(m)
    np.testing.assert_allclose(go(other, 0.5), first, atol=1e-9)


def test_what_the_c_leaves_out_runs_the_python(params):
    m = build_model(params, righting=True, swing_linkage=True)
    d = mujoco.MjData(m)
    srv = rs.CurrentBasedPositionServo.attach(m, params)
    srv.pre_step(d)
    srv.set_give(1.0, 20.0, 0.01)
    srv.pre_step(d)
    assert srv._step is None


def test_sparse_is_dense(params):
    """One step from the same states, fallen and on its wheels."""
    m = build_model(params, righting=True, swing_linkage=True)
    assert m.opt.jacobian == mujoco.mjtJacobian.mjJAC_SPARSE
    d = mujoco.MjData(m)
    d.qvel[3] = 3.0
    a, b = mujoco.MjData(m), mujoco.MjData(m)
    worst, seen = 0.0, 0
    for k in range(4000):
        if k % 50 == 0 and d.nefc:
            for x, jac in ((a, mujoco.mjtJacobian.mjJAC_SPARSE),
                           (b, mujoco.mjtJacobian.mjJAC_DENSE)):
                mujoco.mj_copyData(x, m, d)
                m.opt.jacobian = jac
                mujoco.mj_step(m, x)
            m.opt.jacobian = mujoco.mjtJacobian.mjJAC_SPARSE
            worst, seen = max(worst, np.abs(a.qvel - b.qvel).max()), seen + (d.ncon > 0)
        mujoco.mj_step(m, d)
    assert seen > 40 and worst < 1e-9
