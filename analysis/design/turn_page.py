"""The steady-turn runs of `turn.py`, as a page: a 3D replay of each run
beside its traces. Static, one file, no server.

    python analysis/design/turn_page.py                 # the current bike, the default runs below
    python analysis/design/turn_page.py --from-cache    # page only (after a template edit)
    python analysis/design/turn_page.py --runs 0.3:60,0.3:70:4 --tag tight

ONE page for the bike being designed: the default is the current stage C
variant (BIKE), and the page follows it when it moves; an older bike's runs
are in its plan-doc numbers and its turn.py command, not in a page of its
own. Writes analysis/design/plots/turn_<tag>.html (tag `runs` by default)
from analysis/design/templates/turn.html, and caches the recorded runs in
traces/turn_page_<bike>_<tag>_<hash of runs and gains>.json, so a new bike
or a new set of runs never overwrites an older cache. The page's bike is the browser demo's bare look
(`aow_sim.web.export.visible_geoms`): every drawn geom's shape and its body's
pose per frame, so it replays exactly what turn.fly flew, nothing re-simulated.

A run is `v:steer[:ramp]` (m/s, deg, s), or `v:L<lean>[:ramp]` to hold a
lean instead of a turn (turn.fly's `lean`; `1.2:L22:6` drifts). Gains as turn.py's defaults unless
--kp/--kd/--ki.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import plant  # noqa: E402
import turn  # noqa: E402

from aow_sim.web.export import visible_geoms  # noqa: E402

REPO = HERE.parents[1]
BIKE = "config/variants/no_diff_c2.yaml"   # the current stage C bike: one tyre at both ends
# held and just-failing turns at each speed (the fast ones from score_sweep's
# wheelbase x rake sweep: c2 holds 30 deg at 0.9 m/s and 20 at 1.2)
RUNS = ("0.3:20,0.3:45,0.3:60,0.3:70:4,0.6:10,0.6:30,0.6:50,0.6:60,"
        "0.9:15,0.9:30,0.9:40,1.2:10,1.2:20,1.2:30,1.2:L22:6")
FPS = 50


def shapes(m) -> tuple[list, dict]:
    """The drawn geoms (type, size, body, local pose, colour) and the meshes
    they use (vertices, faces), each mesh once."""
    geoms, meshes = [], {}
    for gid, r, g, b, a in visible_geoms(m):
        t = int(m.geom_type[gid])
        mid = int(m.geom_dataid[gid]) if t == mujoco.mjtGeom.mjGEOM_MESH else -1
        if mid >= 0 and mid not in meshes:
            va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
            meshes[mid] = {"v": np.round(m.mesh_vert[va:va + vn].ravel(), 6).tolist(),
                           "f": m.mesh_face[fa:fa + fn].ravel().tolist()}
        geoms.append({"name": m.geom(gid).name, "type": t, "size": m.geom_size[gid].tolist(),
                      "body": int(m.geom_bodyid[gid]), "mesh": mid,
                      "pos": m.geom_pos[gid].tolist(), "quat": m.geom_quat[gid].tolist(),
                      "rgba": [r, g, b, a]})
    return geoms, {str(k): v for k, v in meshes.items()}


def side_view(m, d, bike) -> dict:
    """The bike from its right side, upright at the start: x forward, z up,
    from the model as built: both hubs, the tyres' radii, and the steer axis
    (its anchor and direction), so the rake and the fork offset are what the
    sim flies, not what the params say they should be."""
    j = m.joint("steer_joint").id
    rear = d.xpos[m.body("aow_hub").id]
    front = d.xpos[m.body("front_wheel").id]
    pick = lambda v: [round(float(v[0]), 5), round(float(v[2]), 5)]
    return {"rear": pick(rear), "front": pick(front),
            "rear_r": float(bike.params["bike"]["rear_tire"]["radius"]),
            "front_r": float(bike.params["bike"]["front_wheel"]["radius"]),
            "axis_at": pick(d.xanchor[j]), "axis_dir": pick(d.xaxis[j])}


def tyre_desc(t: dict) -> str:
    """One line for the page header: size and section."""
    size = f"r {1000 * t['radius']:.1f} × {1000 * t['width']:.0f} mm"
    if t.get("profile"):
        knots = "/".join(f"{g:g}@{1000 * rho:g}" for g, rho in t["profile"])
        return f"{size}, profile {knots} (camber° @ radius of curvature mm)"
    sh = t.get("shoulder_radius")
    return (f"{size}, crown {1000 * t['crown_radius']:.0f} mm, "
            f"shoulders r {'–' if not sh else f'{1000 * sh:.0f}'} mm")


def section(t, segments) -> list:
    """A tyre's cross-section as built (geometry.tyre_vertices): (z, r) of
    the mesh's vertices on one meridian, across the tyre."""
    from aow_sim.geometry import tyre_vertices
    v = tyre_vertices(t, segments)[0]
    on = (np.abs(v[:, 1]) < 1e-12) & (v[:, 0] > 0)
    zr = sorted(zip(v[on, 2], v[on, 0]))
    return [[round(float(z), 6), round(float(r), 6)] for z, r in zr]


def heading(d, body) -> list:
    """The wheel's rolling direction on the floor: its spin axis (local y)
    made level, turned a quarter about z."""
    axle = d.xmat[body].reshape(3, 3)[:, 1]
    f = np.array([-axle[1], axle[0]])
    return np.round(f / np.linalg.norm(f), 4).tolist()


def record_run(bike, m, start, v, steer_deg, ramp, kp, kd, ki, bodies, lean_deg=None):
    probe = turn.Probe(m)
    floor = m.geom("floor").id
    tyres = (m.geom("front_tire").id, m.geom("rear_tire").id)
    hub_body = m.body("aow_hub").id
    hub = m.joint("hub_spin").dofadr[0]
    sa, sv = turn.plant.steer_addr(m)
    act = m.actuator("steer").id
    r_rear = bike.params["omni_wheel"]["outer_radius"]
    rate = bike.params["control"]["rate_hz"]
    every = max(1, int(round(rate / FPS)))
    ft = np.zeros(6)
    frames, k = [], [0]

    def rec(t, d, ctl):
        k[0] += 1
        if (k[0] - 1) % every:
            return
        fc = probe.front_contact(d)
        gap = [1e6 * mujoco.mj_geomDistance(m, d, g, floor, 0.01, ft) for g in tyres]
        pose = np.concatenate([np.r_[d.xpos[b], d.xquat[b]] for b in bodies])
        frames.append({
            "t": t, "pose": np.round(pose, 5).tolist(),
            "roll": np.rad2deg(plant.roll(d)), "ref": np.rad2deg(ctl["ref"]),
            "steer": np.rad2deg(d.qpos[sa]), "cmd": np.rad2deg(ctl["cmd"]),
            "ff": np.rad2deg(ctl["steer_ff"]), "trim": np.rad2deg(ctl["trim"]),
            "torque": float(d.actuator_force[act]),
            "slipF": probe.slip(d, probe.front), "slipR": probe.slip(d, probe.rear),
            "cOff": None if fc is None else fc[0], "camber": None if fc is None else fc[1],
            "gapF": gap[0], "gapR": gap[1],
            "v": plant.speed(d), "vRear": d.qvel[hub] * r_rear,
            "hub": d.xpos[hub_body][:2].tolist(),
            "front": d.xpos[probe.front][:2].tolist(),
            # each wheel's heading on the floor (unit, its plane made level)
            "fdir": heading(d, probe.front), "rdir": heading(d, hub_body),
        })

    res = turn.fly(bike, m, start, v, np.deg2rad(steer_deg), kp, kd, ki, ramp, record=rec,
                   lean=None if lean_deg is None else np.deg2rad(lean_deg))
    k1, dg = turn.operating_point(bike, np.deg2rad(steer_deg))
    cols = {}
    for key in frames[0]:
        vals = [f[key] for f in frames]
        if key in ("pose", "hub", "front", "fdir", "rdir"):
            cols[key] = vals
        else:
            cols[key] = [None if x is None or not np.isfinite(x) else round(float(x), 4) for x in vals]
    summary = {k_: (None if isinstance(x, float) and not np.isfinite(x) else x)
               for k_, x in res.items() if k_ != "others"}
    summary = {k_: (round(float(x), 4) if isinstance(x, (float, np.floating)) else x)
               for k_, x in summary.items()}
    return {"v": v, "steer": steer_deg, "lean": lean_deg, "ramp": ramp, "R_cmd": 1 / k1 if k1 else None,
            "ground_steer": float(np.rad2deg(dg)), "summary": summary,
            "others": res.get("others", []), "frames": cols}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bike", nargs="?", default=BIKE)
    ap.add_argument("--runs", default=RUNS)
    ap.add_argument("--kp", type=float, default=15.0)
    ap.add_argument("--kd", type=float, default=0.1)
    ap.add_argument("--ki", type=float, default=0.1)
    ap.add_argument("--tag", default="runs")
    ap.add_argument("--from-cache", action="store_true")
    a = ap.parse_args()
    import hashlib
    stem = Path(a.bike.partition(":")[0]).stem
    key = hashlib.sha1(f"{a.bike}|{a.runs}|{a.kp}|{a.kd}|{a.ki}".encode()).hexdigest()[:6]
    cache = REPO / "traces" / f"turn_page_{stem}_{a.tag}_{key}.json"
    if cache.exists() and not a.from_cache:
        raise SystemExit(f"{cache.relative_to(REPO)} exists: traces/ is never overwritten; "
                         "--from-cache rebuilds the page from it, or give a new --tag")
    if a.from_cache:
        data = json.loads(cache.read_text())
    else:
        bike = plant.load_bike(a.bike)
        m = bike.model()
        geoms, meshes = shapes(m)
        bodies = sorted({g["body"] for g in geoms})
        for g in geoms:
            g["slot"] = bodies.index(g["body"])
        starts, runs = {}, []
        for spec in a.runs.split(","):
            raw = spec.split(":")
            lean = float(raw[1][1:]) if raw[1].startswith("L") else None
            v, s = float(raw[0]), 0.0 if lean is not None else float(raw[1])
            ramp = float(raw[2]) if len(raw) > 2 else turn.T_RAMP
            if v not in starts:
                starts[v] = plant.rolling(bike, m, v)
            r = record_run(bike, m, starts[v], v, s, ramp, a.kp, a.kd, a.ki, bodies, lean)
            fell = r["summary"]["fell"]
            sm = r["summary"]
            print(f"v {v} " + (f"lean {lean:g}" if lean is not None else f"steer {s:g}") + f" ramp {ramp:g}: "
                  + (f"fell at {fell:.2f} s" if fell is not None else
                     (f"R cmd {1000 * r['R_cmd']:.0f}, " if r["R_cmd"] else "")
                     + f"R got {1000 / sm['k']:.0f} mm, slip F/R {sm['slip_f']:.1f}/{sm['slip_r']:.1f}"))
            runs.append(r)
        b = bike.params["bike"]
        data = {"bike": bike.label, "gains": {"kp": a.kp, "kd": a.kd, "ki": a.ki},
                "fps": FPS, "t_run": turn.T_RUN, "t_judge": turn.T_JUDGE,
                "geom": {"wheelbase": b["wheelbase"], "rake": b["rake_deg"],
                         "front_r": b["front_wheel"]["radius"], "front_w": b["front_wheel"]["width"],
                         "front_crown": b["front_wheel"]["crown_radius"],
                         "front_shoulder": b["front_wheel"].get("shoulder_radius"),
                         "rear_r": bike.params["omni_wheel"]["outer_radius"],
                         "front_desc": tyre_desc(b["front_wheel"]), "rear_desc": tyre_desc(b["rear_tire"]),
                         "mesh_segments": bike.params["sim"]["mesh_segments"]},
                "side": side_view(m, starts[min(starts)], bike),
                "sections": {k: section(bike.params["bike"][k], bike.params["sim"]["mesh_segments"])
                             for k in ("front_wheel", "rear_tire")},
                "geoms": geoms, "meshes": meshes, "runs": runs,
                "command": "python analysis/design/turn_page.py " + " ".join(sys.argv[1:])}
        cache.write_text(json.dumps(data, separators=(",", ":")))
    # the command that records this page, whatever the cache once said
    data["command"] = " ".join(["python analysis/design/turn_page.py"]
                               + ([a.bike] if a.bike != BIKE else [])
                               + ([f"--runs {a.runs}"] if a.runs != RUNS else [])
                               + ([f"--tag {a.tag}"] if a.tag != "runs" else []))
    page = (HERE / "templates" / "turn.html").read_text()
    out = HERE / "plots" / f"turn_{a.tag}.html"
    out.write_text(page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
    print(f"wrote {out.relative_to(REPO)} ({out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
