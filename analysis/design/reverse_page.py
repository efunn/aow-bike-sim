"""The reverse runs and track stands of `reverse.py`, as a page: a 3D replay
of each run beside its traces, like `turn_page.py`'s. Static, one file.

    python analysis/design/reverse_page.py                # record and write
    python analysis/design/reverse_page.py --from-cache   # page only (after a template edit)

Writes analysis/design/plots/reverse_runs.html from templates/reverse.html,
caching the recorded runs in traces/reverse_page_<bike>_<hash of RUNS>.json
(never overwritten). Each run flies a FIXED gain set, found by reverse.py's
searches on 12-10 (the command beside each group below); nothing is searched
here, so the page reproduces from this file alone. Failures are kept: a
speed or a lean past what the search found, flown on the nearest gains.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import plant  # noqa: E402
import reverse  # noqa: E402
import turn  # noqa: E402
import turn_page as tp  # noqa: E402

REPO = HERE.parents[1]
BIKE = "config/variants/no_diff_c2.yaml"
FPS = 50
JUDGE = 5.0

# straight: reverse.py --speeds=<v> (seeds 0) and, for -0.5 / -0.45,
#   --speeds=-0.45,-0.5 --kick 1 --gens 25 --seeds 1,2,3
G_STRAIGHT = {
    -1.2: [1.932, 1.670, -2.939, 0.2783, -0.1087, -0.03187],
    -0.9: [1.550, 1.524, -2.413, 0.3657, -0.04008, -0.04148],
    -0.6: [2.364, 1.150, -2.914, 0.7529, -0.1042, -0.03966],
    -0.5: [3.177, 0.2786, -3.233, 0.6882, -0.265, -0.04105],
    -0.45: [2.776, 0.8303, -7.781, 0.2833, -0.5314, -0.017],
}
# lean holds: reverse.py --mode lean --speeds=-1.2,-0.9 --leans 4,6,8,12,16,20 (from LEAN_G0)
G_LEAN = {
    (-1.2, 4): [3.1639630964124996, 1.6447530407574098, -2.142261842452036, 0.29651576188673, -0.22641079829723848, -0.01622464362674408, -1.294170068074455],
    (-1.2, 8): [3.9146001383201585, 1.9446789461587712, -0.9243777331800628, 0.484543702515238, -0.3210319564416698, -0.02576856421405387, -2.312939311953605],
    (-1.2, 12): [4.525242206370361, 1.5821033888069012, -2.2697221733718225, 0.5671646982963507, -0.29600653209858163, -0.027791553706606954, -2.7980011111933307],
    (-1.2, 16): [3.361662147366315, 1.4561647021642627, -4.029626915287382, 0.3301414889157745, -0.28661133909306846, -0.0240744155438144, -2.6976884206804455],
    (-0.9, 4): [2.8319454560716038, 2.5330605316295776, -4.2876130250320506, 0.6270517336389149, -0.45462355149423295, -0.027107419945623806, -2.022730661550897],
    (-0.9, 12): [3.8090334519423608, -0.6956565864377684, -3.6041835504137114, 0.4197794051597565, -0.6507984001506617, 0.0023274507737110163, -3.1592092127438516],
    (-0.9, 16): [3.3031351452078423, -0.3347773858431069, -4.719399100604292, 0.3975820467021034, -0.792386214127362, 0.00895344848552863, -3.0872185786157926],
}
# track stands: reverse.py --mode stand --steers 45,60 --seeds 0,1
G_STAND = {
    45: [-5.99026607780954, -1.0322768748389217, 4.630207382502864, 0.502016168545105],
    60: [-22.979506232652724, -0.8999803287165178, 2.2840457340531053, -2.3901629974282654],
}
# (kind, speed or steer0, lean, gains key, run length, label[, nudge sign])
RUNS = [
    ("straight", -1.2, 0, -1.2, 15.0, "reverse 1.2 m/s, straight"),
    ("straight", -0.9, 0, -0.9, 15.0, "reverse 0.9 m/s, straight"),
    ("straight", -0.6, 0, -0.6, 15.0, "reverse 0.6 m/s, straight"),
    ("straight", -0.5, 0, -0.5, 15.0, "reverse 0.5 m/s, straight"),
    ("straight", -0.45, 0, -0.45, 15.0, "reverse 0.45 m/s, straight (1 of 4 searches held)"),
    ("straight", -0.4, 0, -0.45, 15.0, "reverse 0.4 m/s, on the 0.45 gains, nudged left (right holds)", -1),
    ("straight", -0.35, 0, -0.45, 15.0, "reverse 0.35 m/s, on the 0.45 gains"),
    ("lean", -1.2, 4, (-1.2, 4), 20.0, "reverse 1.2 m/s, hold lean 4°"),
    ("lean", -1.2, 8, (-1.2, 8), 20.0, "reverse 1.2 m/s, hold lean 8°"),
    ("lean", -1.2, 12, (-1.2, 12), 20.0, "reverse 1.2 m/s, ask lean 12° (the tightest held)"),
    ("lean", -1.2, 16, (-1.2, 16), 20.0, "reverse 1.2 m/s, ask lean 16° (best search falls)"),
    ("lean", -0.9, 4, (-0.9, 4), 20.0, "reverse 0.9 m/s, ask lean 4°"),
    ("lean", -0.9, 12, (-0.9, 12), 20.0, "reverse 0.9 m/s, ask lean 12° (the tightest held)"),
    ("lean", -0.9, 16, (-0.9, 16), 20.0, "reverse 0.9 m/s, ask lean 16° (best search falls)"),
    ("stand", 45, 0, 45, 30.0, "track stand, steer 45°"),
    ("stand", 60, 0, 60, 30.0, "track stand, steer 60°"),
    ("stand", 90, 0, 45, 15.0, "track stand, steer 90°, on the 45° gains"),
    ("stand", 15, 0, 45, 15.0, "track stand, steer 15°, on the 45° gains"),
]


def record(bike_spec, kind, x, lean, gkey, t_run, bodies, sign=1):
    gains = {"straight": G_STRAIGHT, "lean": G_LEAN, "stand": G_STAND}[kind][gkey]
    if kind == "stand":
        b, m, _ = reverse.stand_start(bike_spec, x)
    else:
        b, m, _ = reverse._plant(bike_spec, x)
    probe = turn.Probe(m)
    hub_body = m.body("aow_hub").id
    hub = m.joint("hub_spin").dofadr[0]
    sa, _ = plant.steer_addr(m)
    act = m.actuator("steer").id
    r_rear = b.params["omni_wheel"]["outer_radius"]
    every = max(1, int(round(b.params["control"]["rate_hz"] / FPS)))
    frames, k = [], [0]

    def rec(t, d, ctl):
        k[0] += 1
        if (k[0] - 1) % every:
            return
        pose = np.concatenate([np.r_[d.xpos[bb], d.xquat[bb]] for bb in bodies])
        frames.append({
            "t": t, "pose": np.round(pose, 5).tolist(),
            "roll": np.rad2deg(plant.roll(d)), "ref": np.rad2deg(ctl["ref"]),
            "steer": np.rad2deg(d.qpos[sa]), "cmd": np.rad2deg(ctl["cmd"]),
            "torque": float(d.actuator_force[act]),
            "slipF": probe.slip(d, probe.front), "slipR": probe.slip(d, probe.rear),
            "v": plant.speed(d), "vRear": d.qvel[hub] * r_rear,
            "vCmd": ctl.get("v_cmd"), "travel": None if "travel" not in ctl else 1000 * ctl["travel"],
            "yaw": reverse.yaw(d), "ground": float(np.hypot(d.qvel[0], d.qvel[1])),
            "hub": d.xpos[hub_body][:2].tolist(), "front": d.xpos[probe.front][:2].tolist(),
            "fdir": tp.heading(d, probe.front), "rdir": tp.heading(d, hub_body),
        })

    nudge = sign * np.deg2rad(1.0)
    if kind == "stand":
        fell = reverse.fly_stand(bike_spec, x, np.asarray(gains), nudge, t_run, record=rec)[0]
    else:
        fell = reverse.fly(bike_spec, x, gains, nudge if kind == "straight" else 0.0, t_run,
                           lean=lean, record=rec)[0]
    F = {key: [f[key] for f in frames] for key in frames[0]}
    t = np.array(F["t"])
    summary = {"fell": None if fell is None else round(float(fell), 3)}
    if fell is None:
        w = t >= t_run - JUDGE
        yw = np.unwrap(np.array(F["yaw"])[w])
        yr = (yw[-1] - yw[0]) / (t[w][-1] - t[w][0])
        gnd = np.array(F["ground"])[w].mean()
        col = lambda key: np.array(F[key], float)[w]
        summary.update({
            "R": None if kind == "stand" or abs(yr) < 1e-6 else float(abs(gnd / yr)),
            "roll": col("roll").mean(), "roll_sd": col("roll").std(),
            "steer": col("steer").mean(), "steer_sd": col("steer").std(),
            "slip_f": np.nanmean(col("slipF")), "slip_r": np.nanmean(col("slipR")),
            "ground": gnd, "travel": None if kind != "stand" else
            float(np.nanmax(np.abs(np.array(F["travel"], float)))),
        })
    summary = {k_: (round(float(v), 4) if isinstance(v, (float, np.floating)) else v)
               for k_, v in summary.items()}
    cols = {}
    for key, vals in F.items():
        if key in ("pose", "hub", "front", "fdir", "rdir"):
            cols[key] = vals
        elif key != "yaw":
            cols[key] = [None if v is None or not np.isfinite(v) else round(float(v), 4) for v in vals]
    return {"kind": kind, "label": "", "v": None if kind == "stand" else x,
            "steer0": x if kind == "stand" else None, "lean": lean or None,
            "ramp": reverse.LEAN_RAMP if kind == "lean" else 0.0, "t_run": t_run,
            "gains": gains, "summary": summary, "frames": cols}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from-cache", action="store_true")
    a = ap.parse_args()
    key = hashlib.sha1(json.dumps([BIKE, RUNS, str(G_STRAIGHT), str(G_LEAN), str(G_STAND)],
                                  default=str).encode()).hexdigest()[:6]
    cache = REPO / "traces" / f"reverse_page_{Path(BIKE).stem}_{key}.json"
    if cache.exists() and not a.from_cache:
        raise SystemExit(f"{cache.relative_to(REPO)} exists: traces/ is never overwritten; "
                         "--from-cache rebuilds the page from it")
    if a.from_cache:
        data = json.loads(cache.read_text())
    else:
        bike = plant.load_bike(BIKE)
        m = bike.model()
        geoms, meshes = tp.shapes(m)
        bodies = sorted({g["body"] for g in geoms})
        for g in geoms:
            g["slot"] = bodies.index(g["body"])
        runs = []
        for kind, x, lean, gkey, t_run, label, *sign in RUNS:
            r = record(BIKE, kind, x, lean, gkey, t_run, bodies, *sign)
            r["label"] = label
            s = r["summary"]
            print(f"{label}: " + (f"fell at {s['fell']:.2f} s" if s["fell"] is not None else
                                  f"held, lean {s['roll']:.1f}±{s['roll_sd']:.1f}, steer {s['steer']:.1f}"
                                  + (f", R {1000 * s['R']:.0f} mm" if s.get("R") else "")
                                  + (f", travel {s['travel']:.0f} mm" if s.get("travel") else "")))
            runs.append(r)
        b = bike.params["bike"]
        _, _, d_up = reverse._plant(BIKE, -0.6)
        data = {"bike": bike.label, "fps": FPS, "t_judge": JUDGE,
                "geom": {"wheelbase": b["wheelbase"], "rake": b["rake_deg"],
                         "front_r": b["front_wheel"]["radius"],
                         "rear_r": bike.params["omni_wheel"]["outer_radius"],
                         "front_desc": tp.tyre_desc(b["front_wheel"]),
                         "rear_desc": tp.tyre_desc(b["rear_tire"])},
                "side": tp.side_view(m, d_up, bike),
                "sections": {k: tp.section(b[k], bike.params["sim"]["mesh_segments"])
                             for k in ("front_wheel", "rear_tire")},
                "geoms": geoms, "meshes": meshes, "runs": runs}
        cache.write_text(json.dumps(data, separators=(",", ":")))
    data["command"] = "python analysis/design/reverse_page.py"
    page = (HERE / "templates" / "reverse.html").read_text()
    out = HERE / "plots" / "reverse_runs.html"
    out.write_text(page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":"))))
    print(f"wrote {out.relative_to(REPO)} ({out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
