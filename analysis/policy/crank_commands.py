"""What a policy that drives the righting crank does, command by command.

    python analysis/policy/crank_commands.py                      # the three below
    python analysis/policy/crank_commands.py general_rl_rate --text
    python analysis/policy/crank_commands.py --from-cache         # page wording only

The 20 commands of the eval grid, each from standing on the left blade and from
standing on the right one, the command there from the first step, 8 s, no
randomization. Writes analysis/policy/plots/crank_commands.html (path, crank, lean,
blade load, scrape per command, and a time slider that moves the bikes along the
paths) and prints the last 4 s of every command:

  side    share of the time the crank is on the right blade, from a left / a right start
  lean    mean |roll| [deg]
  load    the blades' normal force on the floor, share of the bike's weight
  scrape  that force x the blade's sliding speed there, over the weight [m/s]: what
          `reward.w_scrape` prices (GeneralEnv._scrape), whether a run did or not
  points  the heading against the commanded one [deg, + left]
  goes    the direction of travel against the commanded one [deg, + left], for
          commands that move
  angle   |goes - points|: how far from straight ahead (or back) it travels, body frame

Each policy flies config/rl/rl_general_rate.yaml's env with its own crank. Read-only.
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CONFIG = "config/rl/rl_general_rate.yaml"
MOVES = ("general_rl_rules", "general_rl_rate", "general_rl_rate2", "general_rl_rate3",
         *(f"general_puffer_5090_v7_s{s}_80M" for s in (1, 2, 3, 4)))
CACHE = HERE.parents[1] / "traces" / "crank_commands.json"
SECONDS, DT, TAIL = 8.0, 0.02, 4.0


def make_env(move: str, config: str, seconds: float):
    """-> the env with this policy's own crank, and its action in the env's units."""
    from aow_sim.control.flick import load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.eval_general import _eval_cfg
    cfg, pol = _eval_cfg(_load_rl_config(config)), load_move(move)
    cfg["env"].update(crank=pol.crank, obs_prev_swing=pol.obs_prev_swing,
                      wing_max_deg=pol.wing_max_deg,
                      max_episode_s=seconds)
    cfg["env"]["action_bounds"]["wing_rate_max"] = float(pol.bounds.wing_rate_max)
    env, scale = GeneralEnv(rl_cfg=cfg, seed=0), np.array(pol.bounds.to_list())
    return env, pol, lambda obs: np.asarray(pol.action(obs)) / scale


def watch_blades(env) -> dict:
    """Blade force over the weight and scrape, summed over each step's substeps."""
    import mujoco
    got, inner, f = {"load": 0.0, "scrape": 0.0}, env._scrape, np.zeros(6)
    env.w_scrape = 1.0                  # makes the env measure it; only the reward changes

    def scrape():
        s, d = inner(), env.data
        if s:
            for c in np.flatnonzero(env._is_blade[d.contact.geom].any(axis=1)):
                mujoco.mj_contactForce(env.model, d, int(c), f)
                got["load"] += max(f[0], 0.0) * env._inv_weight
        got["scrape"] += s
        return s
    env._scrape = scrape
    return got


def fly(job) -> dict:
    move, k, cmd, side, config = job
    from aow_sim.control.general_env import extract_state
    env, pol, act = make_env(move, config, SECONDS)
    got = watch_blades(env)
    pol.reset()
    obs, _ = env.reset(seed=10_000 + k, options={
        "start": "propped", "side": side, "v_cmd": cmd[:2], "psi_cmd_rel": cmd[2],
        "difficulty": 1.0})
    yaw0 = extract_state(env.data, env._p0).yaw
    xy0, c, s = env.data.qpos[:2].copy(), np.cos(yaw0), np.sin(yaw0)
    rows = []
    for _ in range(int(SECONDS / DT)):
        got["load"] = got["scrape"] = 0.0
        obs, _r, term, trunc, info = env.step(act(obs))
        st = extract_state(env.data, env._p0)
        x, y = env.data.qpos[:2] - xy0
        rows.append((c * x + s * y, c * y - s * x, st.yaw - yaw0, st.roll,
                     env.data.qpos[env._wj], got["load"] / env.substeps,
                     got["scrape"] / env.substeps, env.data.qpos[env._sj],
                     env.data.ctrl[env._aid["wings"]]))
        if term or trunc:
            break
    a = np.array(rows)
    a[:, 2] = np.unwrap(a[:, 2])
    a[:, [2, 3, 4, 7, 8]] = np.degrees(a[:, [2, 3, 4, 7, 8]])
    return {"move": move, "k": k, "side": side,
            "cmd": [float(cmd[0]), float(cmd[1]), float(np.degrees(cmd[2]))],
            "falls": int(info["falls"]), "rows": a}


def summary(r: dict) -> dict:
    a = r["rows"][-int(TAIL / DT):]
    wrap = lambda x: (x + 180.0) % 360.0 - 180.0
    v_lon, v_lat, dpsi = r["cmd"]
    d = a[-1, :2] - a[0, :2]
    out = {"right": float((a[:, 4] > 0).mean()), "lean": float(np.abs(a[:, 3]).mean()),
           "crank": float(np.median(np.abs(a[:, 4]))), "load": float(a[:, 5].mean()),
           "scrape": float(a[:, 6].mean()), "falls": r["falls"],
           "points": float(wrap(np.degrees(np.angle(np.exp(1j * np.radians(
               a[:, 2] - dpsi)).mean())))), "goes": None, "angle": None,
           "speed": float(np.hypot(*d) / (len(a) * DT))}
    if np.hypot(v_lon, v_lat) > 0 and np.hypot(*d) > 0.1:
        want = dpsi + np.degrees(np.arctan2(v_lat, v_lon))
        out["goes"] = float(wrap(np.degrees(np.arctan2(d[1], d[0])) - want))
        out["angle"] = float(abs(wrap(out["goes"] - out["points"])))
    return out


def name(cmd) -> str:
    v, w, p = cmd
    head = [f"{abs(v):.1f} m/s {'forward' if v > 0 else 'back'}"] if v else []
    head += [f"{abs(w):.1f} m/s {'left' if w > 0 else 'right'}"] if w else []
    turn = ([f"turn {abs(p):.0f}" + ("" if abs(p) == 180 else " left" if p > 0 else " right")]
            if p else [])
    return ", ".join(head + turn) or "stand"


def text(data: dict) -> None:
    num = lambda x, f: "    -" if x is None else format(x, f)
    for m in data["moves"]:
        print(f"\n{m}\n{'':43s}  right blade   lean   load  scrape  speed   points L/R start"
              "     goes L/R start   falls")
        for r in (x for x in data["runs"] if x["move"] == m and x["side"] == -1):
            q = next(x for x in data["runs"]
                     if x["move"] == m and x["side"] == 1 and x["k"] == r["k"])
            a, b = r["sum"], q["sum"]
            avg = lambda k: (a[k] + b[k]) / 2
            print(f"{r['name']:43s}  {a['right']:4.2f} / {b['right']:4.2f} {avg('lean'):6.1f} "
                  f"{avg('load'):6.2f} {avg('scrape'):7.3f} {avg('speed'):6.2f}   "
                  f"{a['points']:+6.0f} /{b['points']:+5.0f}    "
                  f"{num(a['goes'], '+6.0f')} /{num(b['goes'], '+5.0f')}   "
                  f"{a['falls']} / {b['falls']}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("moves", nargs="*", default=list(MOVES))
    ap.add_argument("--config", default=CONFIG)
    ap.add_argument("--text", action="store_true", help="the table only, no page")
    ap.add_argument("--tag", default="", help="suffix for the page's name")
    ap.add_argument("--from-cache", action="store_true", help="no sim: the last flights")
    a = ap.parse_args()
    if a.from_cache:
        data = json.loads(CACHE.read_text())
    else:
        from aow_sim.eval_general import eval_cmds
        jobs = [(m, k, c, side, a.config) for m in a.moves
                for k, c in enumerate(eval_cmds(1.2)) for side in (-1, 1)]
        runs = []
        with ProcessPoolExecutor(8) as ex:
            for r in ex.map(fly, jobs):
                z, n = r["rows"], len(r["rows"]) // 2 * 2
                r["sum"], r["name"] = summary(r), name(r["cmd"])
                # 25 Hz: the mean of each pair, so a blade's short touches stay in
                z = z[:n].reshape(-1, 2, z.shape[1]).mean(1)
                r["rows"] = [[round(float(v), 3 if i in (0, 1, 5, 6) else 1) for v in z[:, i]]
                             for i in range(z.shape[1])]
                runs.append(r)
        data = {"moves": a.moves, "dt": 2 * DT, "tail": TAIL, "runs": runs}
        if not a.text:
            CACHE.write_text(json.dumps(data, separators=(",", ":")))
    text(data)
    if not a.text:
        page = (HERE / "templates" / "crank_commands.html").read_text()
        out = HERE / "plots" / f"crank_commands{a.tag and '_' + a.tag}.html"
        out.write_text(page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
        print(f"\nwrote {out}")


if __name__ == "__main__":
    main()
