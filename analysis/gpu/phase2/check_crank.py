"""The crank servo kernel (aow_sim.gpu.crank) against GeneralEnv's
CurrentBasedPositionServo (righting_servo.c), substep by substep, in the loop.

GeneralEnv flies its own config from lying, propped and stuck starts with
random actions. Before every crank substep the kernel gets that substep's
state (ctrl, qpos, qvel, body and site frames, sensordata, the constraint rows
SHUFFLED, as MJWarp's order is not fixed) and its own carried state (the
command ring, the warm start, the trip's charge); afterwards its torque,
current, duty and dof friction are compared with the C's, and the trip's
charge with GeneralEnv's at each policy step. Runs on CPU Warp (the
`aow-sim-gpu` env):

  PYTHONPATH=src ~/miniforge3/envs/aow-sim-gpu/bin/python \
      analysis/gpu/phase2/check_crank.py [--config ...] [--steps 150]
"""
import argparse
from types import SimpleNamespace

import numpy as np
import warp as wp

from aow_sim.control.general_env import GeneralEnv, _load_rl_config
from aow_sim.gpu import crank as gc

NROW = 256


def main(a):
    wp.config.quiet = True
    wp.init()
    env = GeneralEnv(None, _load_rl_config(a.config), seed=a.seed)
    srv = env._crank
    if a.charge_as:                     # a smaller trip, to exercise it
        env.crank_cfg["overload"] = {**env.crank_cfg["overload"], "charge_as": a.charge_as}
    m, d = env.model, env.data
    c = gc.const_from(srv, env.crank_cfg.get("overload"), float(m.opt.timestep))
    s = gc.CrankState(1)
    rng = np.random.default_rng(a.seed)
    live = False
    f = lambda x: wp.array(np.asarray(x, np.float32)[None], dtype=float)
    err = {k: [] for k in ("torque", "current", "duty", "friction", "heat")}
    scale = {k: [] for k in err}
    sat_n = moving = total = 0
    orig = srv.pre_step

    def hooked(data):
        nonlocal sat_n, moving, total
        if not live:
            return orig(data)
        n = int(data.nefc)
        perm = rng.permutation(n)
        et = np.full(NROW, -1, np.int32)
        ei = np.full(NROW, -1, np.int32)
        ef = np.zeros(NROW, np.float32)
        et[perm] = data.efc_type[:n]
        ei[perm] = data.efc_id[:n]
        ef[perm] = data.efc_force[:n]
        D = SimpleNamespace(
            ctrl=f(data.ctrl), qpos=f(data.qpos), qvel=f(data.qvel),
            xpos=wp.array(data.xpos[None].astype(np.float32), dtype=wp.vec3),
            xmat=wp.array(data.xmat.reshape(1, -1, 3, 3).astype(np.float32), dtype=wp.mat33),
            site_xpos=wp.array(data.site_xpos[None].astype(np.float32), dtype=wp.vec3),
            sensordata=f(data.sensordata),
            efc=SimpleNamespace(type=wp.array(et[None], dtype=int),
                                id=wp.array(ei[None], dtype=int),
                                force=wp.array(ef[None], dtype=float)),
            nefc=wp.array(np.array([n], np.int32), dtype=int),
            qfrc_applied=f(np.zeros(m.nv)))
        M = SimpleNamespace(dof_frictionloss=f(np.zeros(m.nv)))
        s.goal_counts.fill_(float(srv.goal_current))
        s.supply.fill_(float(srv.supply))
        s.strength.fill_(float(srv.strength))
        gc.launch_pre_step(c, s, M, D)
        orig(data)
        got = dict(torque=s.torque.numpy()[0], current=s.current.numpy()[0],
                   duty=s.duty.numpy()[0],
                   friction=M.dof_frictionloss.numpy()[0, c.dadr])
        want = dict(torque=srv.torque, current=srv.current, duty=srv.duty,
                    friction=float(m.dof_frictionloss[c.dadr]))
        for k in got:
            err[k].append(abs(got[k] - want[k]))
            scale[k].append(abs(want[k]))
        assert abs(D.qfrc_applied.numpy()[0, c.dadr] - srv.torque) < 1e-3 + 1e-3 * abs(srv.torque)
        sat_n += abs(abs(srv.duty) - 1.0) < 1e-9
        moving += abs(data.qvel[c.dadr]) >= c.w_stick
        total += 1

    def take_state():
        """The kernel's carried state from the C's, after a reset."""
        nat = srv._c
        ring = np.zeros(gc.NC_MAX, np.float32)
        ring[:c.nc] = nat.cmd[:c.nc]
        s.cmd.assign(ring[None])
        s.k.assign(np.array([nat.k], np.int32))
        s.t_guess.assign(np.array([nat.t_guess], np.float32))
        s.heat.assign(np.array([env._heat], np.float32))
        s.tripped.assign(np.array([int(env._tripped)], np.int32))

    srv.pre_step = hooked
    live = False
    trips = 0
    for ep, start in enumerate(a.starts):
        live = False
        env.reset(seed=a.seed + ep, options={"start": start})
        # reset_crank: the ring filled with the goal now in ctrl, as the C's reset
        srv.reset(d)
        rs = gc.CrankState(1)
        wp.launch(gc.reset_crank, 1, [c, wp.array([1], dtype=int), f(d.ctrl), rs.cmd, rs.k,
                                      rs.torque, rs.current, rs.duty, rs.heat, rs.tripped,
                                      f(np.zeros(m.nv))])
        assert np.allclose(rs.cmd.numpy()[0, :c.nc], srv._c.cmd[:c.nc], atol=1e-6)
        take_state()
        live = True
        for _ in range(a.steps):
            act = rng.uniform(-1, 1, env.action_space.shape)
            if rng.random() < 0.5:          # long pushes too, to reach the trip
                act[3] = np.sign(act[3])
            if a.push:
                act[3] = a.push
            _, _, term, trunc, _ = env.step(act)
            err["heat"].append(abs(s.heat.numpy()[0] - env._heat))
            scale["heat"].append(abs(env._heat))
            assert bool(s.tripped.numpy()[0]) == bool(env._tripped), "trip flag differs"
            if term or trunc:
                trips += env._tripped
                break
    print(f"{a.config}: {total} crank substeps over {len(a.starts)} episodes "
          f"({', '.join(a.starts)}); duty saturated {sat_n / total:.1%}, "
          f"moving {moving / total:.1%}; episodes ended by the trip {trips}")
    for k in err:
        e, sc = np.array(err[k]), np.array(scale[k])
        print(f"  {k:9s} max |err| {e.max():.3g}  (values to {sc.max():.3g}); "
              f"rel to the run's max {e.max() / max(sc.max(), 1e-12):.2g}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config/rl/rl_general_rate3.yaml")
    ap.add_argument("--steps", type=int, default=150)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--charge-as", type=float, default=0.0,
                    help="override overload.charge_as [A s] (to reach the trip)")
    ap.add_argument("--push", type=float, default=0.0,
                    help="hold the crank's action here throughout (to reach the trip)")
    ap.add_argument("--starts", nargs="+",
                    default=["rest", "propped", "stuck", "upright", "rest", "stuck"])
    main(ap.parse_args())
