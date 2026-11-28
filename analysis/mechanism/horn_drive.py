"""The horn-drive page: ways to take torque off an X330 horn, over its screw pattern.

RENDER IT (from the repo root):

    python analysis/mechanism/horn_drive.py

Writes analysis/mechanism/plots/horn_drive.html (self-contained); open it in a
browser. Every word on the page is in templates/horn_drive.html; this file
only gathers the numbers, all from the CAD and params yamls named below, so
re-run after any of them moves.

WHAT IT SHOWS: the X330 horn's face seen down the shaft (the four M2 holes on
the 12 mm circle, the heads' counterbores) with one drive at a time over it:
the as-built and rebuild crosses, screw-boss dogs, the HC-802 spline, a ring
spline, a cup spline and a giant Phillips (the last two with the heads sunk
under a floor), and steel M2 heads in the horn's own holes as the dogs: bare
in round holes or a flat slot, or inside printed bosses (one per head, or one
racetrack bar round two, a cross for four). A rough slicer (nozzle, line,
walls, layer, infill) slices
one layer of each part; every section the stress model uses is measured off
that slice, so walls count, infill counts at its fraction and gaps do not.
Each tooth is checked for bending and shear at its root; roots twist across a
layer. Strength is the worst case of the recorded snaps (the fixture hub pins
below, the righting cross), so the break torques are a pessimistic floor for
comparing shapes, not predictions.
"""

from __future__ import annotations

import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from aow_sim.web import page  # noqa: E402

TEMPLATE = Path(__file__).resolve().parent / "templates" / "horn_drive.html"
OUT = Path(__file__).resolve().parent / "plots" / "horn_drive.html"


def _v(block: dict, key: str) -> float:
    x = block[key]
    return float(x["value"] if isinstance(x, dict) else x)


def _y(rel: str) -> dict:
    return yaml.safe_load((ROOT / rel).read_text())


def gather() -> dict:
    mounts = _y("config/cad/servo_mounts.yaml")["servos"]["xc330_t181"]
    cadp = _y("config/cad/bike_params_cad.yaml")
    st = _y("config/cad/steering_cad.yaml")
    rt = _y("config/cad/righting_cad.yaml")      # already in mm
    dr = _y("config/cad/drive_cad.yaml")
    bp = _y("config/bike_params.yaml")
    sm = _y("config/cad/servo_mounts.yaml")
    fx = _y("config/cad/x330_fixture_cad.yaml")["fixture"]

    mm = lambda b, k: 1000 * _v(b, k)  # noqa: E731
    x330 = cadp["servos"]["xc330_t181"]
    hub, cp, hs = st["hub"], st["coupling"], st["headset"]
    nut_af = 1000 * _v(sm["fasteners"]["screw_6_32_flat_3_8"], "nut_slot_width")
    wall = mm(st["print"], "min_wall")
    spl = dr["spline"]
    xc330 = bp["servos"]["xc330_t181"]
    xc430 = bp["servos"]["xc430_w150"]
    belt = _v(bp["drivetrain"], "belt_ratio")
    kt, i0 = _v(xc330, "current_torque_gain"), _v(xc330, "current_deadband")

    return {
        "horn": {
            "pcd": mm(mounts, "horn_bolt_circle"),
            "hole_d": mm(mounts, "horn_hole_dia"),
            "hole_n": int(_v(mounts, "horn_hole_count")),
            "horn_d": mm(x330, "horn_diameter"),
            "horn_t": mm(x330, "horn_thickness"),
        },
        "hub": {
            "r": mm(hub, "radius"),
            "thickness": mm(hub, "thickness"),
            "shank_d": mm(hub, "screw_hole_dia"),
            "cb_d": mm(hub, "screw_head_dia") + mm(hub, "screw_head_clearance"),
            "cb_depth": mm(hub, "thickness") - mm(hub, "screw_flange"),
            "head_d": mm(hub, "screw_head_dia"),       # the hub's M2 x 6 tapping screws
            "head_h": mm(hub, "screw_head_height"),
        },
        "coupling": {
            "lug_w": mm(cp, "lug_width"),
            "clr": mm(cp, "lug_clearance"),
            "socket_r0": mm(cp, "socket_r0"),
            "engaged": mm(cp, "socket_depth") - mm(cp, "lug_tip_gap"),
            "socket_depth": mm(cp, "socket_depth"),
            "tip_gap": mm(cp, "lug_tip_gap"),
            "hub_gap": mm(cp, "hub_gap"),
        },
        "righting": {
            "journal_r": float(_v(rt["crank"], "journal_dia")) / 2,
            "lug_r0": mm(cp, "socket_r0") + float(_v(rt["crank"], "lug_root_gap")),
        },
        "steering": {
            "upper_r": mm(hs, "upper_radius"),
            "lug_r0": nut_af / 3 ** 0.5 + wall,
        },
        "spline": {
            "ro": mm(spl, "outer_dia") / 2, "ri": mm(spl, "root_dia") / 2,
            "lobe_deg": _v(spl, "lobe_deg"), "n": int(_v(spl, "lobes_n")),
            "length": mm(spl, "length"),
        },
        # The dogs of the "screw heads" drives: M2 socket heads in the horn's own holes, to
        # be tapped (user, 2026-11-28: head Ø3.8 x 2 mm; M2 x 3 is the common length). The
        # horn's holes are 1.6 mm pilots, 3.0 deep max (servo_mounts.yaml), and the case is
        # 3 mm below the horn face (user), so a printed shim under the heads keeps 2 mm of
        # thread in the horn.
        "dog_screw": {"head_d": 3.8, "head_h": 2.0, "thread": 3.0, "shim": 1.0},
        "min_wall": wall,
        # The recorded snaps the strength is taken from (the worst case by default).
        # Fixture hub pins: docs/plans/righting-servo-model.md step 0, 2026-09-26 -- the
        # "1.5 mm" pins, one dot and one perimeter at 0.45, sheared one layer above the base
        # under cyclic 0.1-0.2 N m (static 0.10); 0.10 is the worst case. Four on the horn's
        # 12 mm circle; length from x330_fixture_cad.yaml.
        "snap_pins": {
            "d": 1000 * fx["horn_pin_diameters"]["value"][0],
            "length": mm(fx, "horn_pin_length"),
            "n": int(_v(mounts, "horn_hole_count")),
            "torque": 0.10, "line": 0.45, "walls": 1,
        },
        "torque": {
            # rated stall at 12 V, quoted in bike_params' servos comment (momentary)
            "xc330_rated": 0.80,
            "xc330_graph": _v(xc330, "stall_torque"),
            "xc330_750ma": kt * (0.75 - i0),
            "rear_spline": _v(xc430, "stall_torque") / belt,
        },
    }


def main() -> int:
    page.fill(TEMPLATE, gather(), OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
