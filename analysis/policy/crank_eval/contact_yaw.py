"""Riding forward on a blade: the force at each ground contact and its yaw moment.

Contacts are grouped by the body they belong to (front wheel, the rear roller
assembly, either wing / blade). For each group, the mean over the last 4 s of
8 s of: force along the heading (+ forward), across it (+ left), normal, and
yaw moment about the bike's centre of mass (+ = turns it left). Also the rear
contact's slip: the roller surface's sideways speed vs the contact's.

Runs (C MuJoCo, rl_general_v7.yaml, no randomization, 0.9 m/s from the right blade):
  own     the policy's own actions
  d0      differential forced to 0, drive action as the policy gives
  d0 hub  differential 0 AND the drive action fixed at HUB, so it holds ~0.9 m/s

  PYTHONPATH=src python analysis/policy/crank_eval/contact_yaw.py [move] [hub]
"""
import sys

import mujoco
import numpy as np

from aow_sim.control.flick import load_move
from aow_sim.control.general_env import GeneralEnv, _load_rl_config, extract_state
from aow_sim.eval_general import _eval_cfg

MOVE = sys.argv[1] if len(sys.argv) > 1 else "general_puffer_5090_v7_s4_80M"
HUB = float(sys.argv[2]) if len(sys.argv) > 2 else 0.62


def group_of(m, body):
    while body > 0:
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body) or ""
        if n == "front_wheel":
            return "front"
        if n in ("aow_hub", "roller_ring") or "roller" in n:
            return "rear"
        if "wing_right" in n:
            return "wing R"
        if "wing_left" in n:
            return "wing L"
        if n == "chassis":
            return "chassis"
        body = m.body_parentid[body]
    return None


def run(mode):
    raw = _load_rl_config("config/rl/rl_general_v7.yaml")
    cfg = _eval_cfg(raw)
    cfg["randomization"] = {**raw["randomization"], "enabled": False}
    cfg["env"]["max_episode_s"] = 8.0
    pol = load_move(MOVE)
    env = GeneralEnv(rl_cfg=cfg, seed=0)
    sc = np.array(pol.bounds.to_list())
    o, _ = env.reset(seed=10, options={"start": "propped", "side": 1, "v_cmd": (0.9, 0.0),
                                       "psi_cmd_rel": 0.0, "difficulty": 1.0})
    env._next_resample = 1e9
    pol.reset()
    m, d = env.model, env.data
    floor = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0]
    acc, R, V, steer, n = {}, [], [], [], 0
    f6 = np.zeros(6)
    for k in range(400):
        a = np.asarray(pol.action(o), float) / sc
        if mode != "own":
            a[2] = 0.0
        if mode == "d0 hub":
            a[1] = HUB
        o, r, te, tr, info = env.step(a)
        if k < 200:
            continue
        s = extract_state(d, env._p0)
        c, si = np.cos(s.yaw), np.sin(s.yaw)
        com = d.subtree_com[m.body("chassis").id]
        R.append(r); V.append(s.v_lon); steer.append(np.degrees(d.qpos[env._sj]))
        for i in range(d.ncon):
            con = d.contact[i]
            if con.geom1 in floor:
                other, sign = con.geom2, 1.0
            elif con.geom2 in floor:
                other, sign = con.geom1, -1.0
            else:
                continue
            g = group_of(m, m.geom_bodyid[other])
            if g is None:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            fw = con.frame.reshape(3, 3).T @ f6[:3] * sign   # on the bike, world frame
            arm = con.pos - com
            mz = arm[0] * fw[1] - arm[1] * fw[0]
            tz = (con.frame.reshape(3, 3).T @ f6[3:] * sign)[2]   # torsional friction
            e = acc.setdefault(g, np.zeros(5))
            e += [c * fw[0] + si * fw[1], -si * fw[0] + c * fw[1], fw[2], mz, tz]
        n += 1
        if te or tr:
            break
    w = float(np.sum(m.body_mass) * 9.81)
    print(f"{MOVE} {mode:7s} speed {np.mean(V):.2f} m/s  steer {np.mean(steer):+.1f} deg  "
          f"reward/step {np.mean(R):+.3f}")
    for g, e in sorted(acc.items()):
        fx, fy, fz, mz, tz = e / n
        print(f"    {g:7s} along {fx / w:+.3f} W  across {fy / w:+.3f} W  normal {fz / w:.3f} W"
              f"  yaw moment {mz * 1000:+.1f} + torsion {tz * 1000:+.1f} mN m")
    tot = sum(e[3] + e[4] for e in acc.values()) / n
    print(f"    net yaw moment {tot * 1000:+.1f} mN m")


if __name__ == "__main__":
    for mode in ("own", "d0", "d0 hub"):
        run(mode)
