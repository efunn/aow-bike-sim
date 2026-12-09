"""The whole crank env end to end: hybrid.py's HYBRID (GeneralEnv's own Python
hooks, obs and reward on MJWarp physics) against the all-Warp GpuGeneralEnv,
on general_rl_rate3's config with the scrape term off and randomization off,
from each kind of start. Both step the same MJWarp, so what is left is the
port, grown by the bike's chaos; a 1e-6 rad nudge of the Warp env against
itself is the yardstick, as in hybrid.py.

Beyond hybrid.py's own departures (read its docstring):
  * the crank servo runs as Python (AOW_NATIVE=0) with its friction row found
    by (type, id), as the hybrid already does for the steer's gearbox;
  * both sides start from the HYBRID's pool (dropped once under C MuJoCo), the
    Warp env forced to the hybrid's pick (`on_start`); its crank goal and delay
    line are then set to the hybrid's (equal already; float32 vs float64).
The Warp env replays the hybrid's actions (open loop), from rate3's policy.

  PYTHONPATH=src ~/miniforge3/envs/aow-sim-gpu/bin/python \\
      analysis/gpu/phase2/check_crank_env.py --steps 100 --starts rest stuck propped upright
"""
import argparse
import os
import sys
from pathlib import Path

os.environ["AOW_NATIVE"] = "0"
sys.path.insert(0, str(Path(__file__).resolve().parent))

import mujoco                                     # noqa: E402
import numpy as np                                # noqa: E402
import warp as wp                                 # noqa: E402

import hybrid as H                                # noqa: E402
from aow_sim.control import general_env as ge     # noqa: E402
from aow_sim.control.policy import load_policy_npz  # noqa: E402
from aow_sim.gpu import reset as grst             # noqa: E402
from aow_sim.gpu.env import GpuGeneralEnv         # noqa: E402

CONFIG = "config/rl/rl_general_rate3.yaml"
DETAIL = 0
ZERO_CLOCK = False
FRICTION_DOF = mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF


def _cfg(cfg):
    cfg["randomization"] = {**cfg["randomization"], "enabled": False}
    cfg["reward"] = {**cfg["reward"], "w_scrape": 0.0}
    return cfg


_Orig = ge.GeneralEnv
_real = mujoco


def _factory(*a, **k):
    """GeneralEnv with its start pool dropped at once, under C MuJoCo."""
    saved, ge.mujoco = ge.mujoco, _real
    try:
        e = _Orig(*a, **k)
        e._down_pool()
    finally:
        ge.mujoco = saved
    return e


def _patch_crank_friction(env):
    f = env._crank.friction
    orig = f.update

    def update(data, tau):
        orig(data, tau)                     # everything, then redo the at-rest row
        w = data.qvel[f.dof]
        if -f.w_stick < w < f.w_stick:
            a = abs(tau)
            rows = np.flatnonzero((data.efc_type[:data.nefc] == FRICTION_DOF)
                                  & (data.efc_id[:data.nefc] == f.dof))
            helping = len(rows) == 0 or data.efc_force[rows[-1]] * tau >= 0.0
            F = (f.s0 + f.sc * a) / ((1.0 - f.sc) if helping else (1.0 + f.sc))
            b = f.base + f.base_q2 * data.qpos[f.qadr] ** 2 + f.extra
            f._fl[f.dof] = b + F
    f.update = update


def episode(start, steps, seed, pol, v):
    env, st, zs = H.make_hybrid(seed)
    _patch_crank_friction(env)
    opts = {"v_cmd": (v, 0.0), "psi_cmd_rel": 0.0, "difficulty": 1.0, "start": start}
    oh, _ = env.reset(seed=seed, options=opts)
    print(f"  hybrid clock at the reset: {env.data.time:.3f} s"
          + ("; set to 0, the steer's delay line rebuilt there" if ZERO_CLOCK else ""))
    if ZERO_CLOCK:
        # The Warp env's clock starts at 0. The hybrid's runs on from its pool
        # drops, and its steer delay line's timestamps go to MJWarp in float32.
        from aow_sim.build_model import reset_actuator_state
        env.data.time = 0.0
        reset_actuator_state(env.model, env.data)
        # and the hooks that reset themselves on a rewound clock, here, at the
        # reset's own state -- not at the first substep, after the action has
        # moved the crank's goal (that would fill the crank's delay line with it)
        env._crank.reset(env.data)
        env._drive.reset(env.data)
    g, queue = H.make_warp(env, zs, v, 0.0)
    g.pool = grst.StartPool(env)
    pq = g.pool.q.numpy()
    kind = 0 if start == "upright" else 1 + grst.KINDS.index(start)
    idx = -1 if start == "upright" else int(np.argmin(np.abs(pq - env.data.qpos).max(axis=1)))

    def on_start():
        g.start_idx.assign(np.array([idx], np.int32))
        g.start_kind.assign(np.array([kind], np.int32))
    g.on_start = on_start
    base_reset = g.on_reset

    def on_reset():
        base_reset()
        w = env._aid["wings"]
        c = env.data.ctrl[w]
        ctrl = g.d.ctrl.numpy()
        ctrl[0, w] = c
        g.d.ctrl.assign(ctrl)
        g.s_crank.cmd.fill_(float(c))
        g.ca.wing.assign(np.array([env._wing], np.float32))
    g.on_reset = on_reset
    og = g.reset().numpy()[0]
    rows = [(0, np.abs(oh - og).max(), 0.0, np.abs(env.data.qpos - g.d.qpos.numpy()[0]).max())]
    act = wp.zeros((1, 4), dtype=float)
    falls_h = 0
    for k in range(steps):
        a = np.clip(pol.mean(oh), -1, 1).astype(np.float32)
        oh, rh, th, trh, info = env.step(a)
        act.assign(a[None])
        og, rg, tg, trg = (x.numpy()[0] for x in g.step(act))
        rows.append((k + 1, np.abs(oh - og).max(), abs(rh - rg),
                     np.abs(env.data.qpos - g.d.qpos.numpy()[0]).max()))
        if k < DETAIL:
            e = np.abs(oh - og)
            top = np.argsort(e)[::-1][:4]
            qd = np.abs(env.data.qpos - g.d.qpos.numpy()[0])
            print(f"  step {k + 1}: obs entries {[(int(i), round(float(oh[i]), 4), round(float(og[i]), 4)) for i in top]}"
                  f"; reward {rh:.4f} / {rg:.4f}; qpos worst {int(qd.argmax())} ({qd.max():.2g});"
                  f" crank torque {env._crank.torque:.4f} / {g.s_crank.torque.numpy()[0]:.4f},"
                  f" current {env._crank.current:.4f} / {g.s_crank.current.numpy()[0]:.4f},"
                  f" friction {env.model.dof_frictionloss[env._wd]:.4f} / {g.m.dof_frictionloss.numpy()[0, env._wd]:.4f},"
                  f" power {env._pw_sum / env.substeps:.4f} / {g.ca.power.numpy()[0] / env.substeps:.4f}")
        if th or trh or tg or trg:
            break
    st_h = (env._down, env._falls, env._ups, env._down_steps)
    st_g = tuple(int(x.numpy()[0]) for x in (g.ca.down, g.ca.falls, g.ca.ups, g.ca.down_steps))
    return np.array(rows), (th, trh, tg, trg), st_h, st_g, (g.pool, idx, kind)


def nudge(start, steps, seed, pol, v, same, eps=1e-6):
    """The Warp env against itself, one copy nudged eps rad on a drive shaft,
    both from the episode's own start (`same`: its pool, row and kind)."""
    pool, idx, kind = same
    envs = []
    for _ in range(2):
        e = GpuGeneralEnv(CONFIG, nworld=1, seed=seed, cfg_override=_cfg, rebase=False)
        e.pool = pool
        e.on_start = (lambda e=e: (
            e.start_idx.assign(np.array([idx], np.int32)),
            e.start_kind.assign(np.array([kind], np.int32))))
        envs.append(e)
    obs = [e.reset().numpy()[0] for e in envs]
    for e in envs:
        e.v_cmd_w.assign(np.array([[v, 0.0]], np.float32))
        e.psi_cmd.assign(e.psi.numpy())
        e.next_resample.assign(np.array([10 ** 9], np.int32))
    q = envs[1].d.qpos.numpy()
    q[0, envs[1].c_rb.qa] += eps
    envs[1].d.qpos.assign(q)
    act = wp.zeros((1, 4), dtype=float)
    rows = []
    for k in range(steps):
        act.assign(np.clip(pol.mean(obs[0]), -1, 1).astype(np.float32)[None])
        out = [e.step(act) for e in envs]
        obs = [o[0].numpy()[0] for o in out]
        rows.append((k + 1, np.abs(obs[0] - obs[1]).max(),
                     np.abs(envs[0].d.qpos.numpy() - envs[1].d.qpos.numpy()).max()))
    return np.array(rows)


def main(a):
    global DETAIL, ZERO_CLOCK
    DETAIL, ZERO_CLOCK = a.detail, a.zero_clock
    wp.config.quiet = True
    wp.init()
    H.CONFIG = CONFIG
    H._rand_off = _cfg
    ge.GeneralEnv = _factory
    pol = load_policy_npz(a.policy)
    marks = [0, 1, 2, 5, 10, 25, 50, 100, 150, 250]
    for start in a.starts:
        rows, ends, st_h, st_g, same = episode(start, a.steps, a.seed, pol, a.v)
        yard = nudge(start, len(rows) - 1, a.seed, pol, a.v, same)
        print(f"\n{start}: {len(rows) - 1} steps; ended (term, trunc) hybrid {ends[:2]}, "
              f"warp {ends[2:]}; (down, falls, ups, down steps) hybrid {st_h}, warp {st_g}")
        print(f"{'step':>5s} {'obs diff':>9s} {'reward diff':>12s} {'qpos diff':>10s}"
              f" | nudge 1e-6: {'obs':>8s} {'qpos':>8s}")
        for k in [m for m in marks if m < len(rows)]:
            r = rows[k]
            y = yard[k - 1] if k >= 1 else (0, 0.0, 0.0)
            print(f"{int(r[0]):5d} {r[1]:9.2g} {r[2]:12.2g} {r[3]:10.2g} | {' ':11s} "
                  f"{y[1]:8.2g} {y[2]:8.2g}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="moves/general_rl_rate3.npz")
    ap.add_argument("--steps", type=int, default=100)
    ap.add_argument("--v", type=float, default=0.3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--zero-clock", action="store_true",
                    help="restart the hybrid's clock at 0 after its reset, as the Warp env's")
    ap.add_argument("--detail", type=int, default=0, help="print the first N steps' worst entries")
    ap.add_argument("--starts", nargs="+", default=["rest", "stuck", "propped", "upright"])
    main(ap.parse_args())
