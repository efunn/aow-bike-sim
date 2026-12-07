"""The three ground-touching parts can carry their own contact parameters.

WHAT INVALIDATES THIS FILE: `build_model._part_contact`, `CONTACT_PARTS`, the
`sim.contact_parts` override block, or any change to which geoms are treated as
righting surfaces.

The point of the split is that MuJoCo's combination rules cannot express a soft
part against a hard one. `solref`/`solimp` combine by solmix-weighted average
and `friction` by elementwise max, so a compliant TPU roller landing on rigid
wood comes out as the AVERAGE, not as the roller. `geom_priority` is the only
knob that overrides both: the higher-priority geom dictates every contact
parameter and no combination happens.

It shipped as a bit-exact no-op -- every part resolving to the same globals,
where dictation and combination agree -- so that turning it on did not move
`plant_digest`. Since 2026-10-31 bike_params.yaml overrides the front tire's and
the rollers' solref (their damping, from the pivot drops); a part without an
override, the righting parts, still gets the globals verbatim. These tests pin
that, and pin that the override actually bites when someone means it.
"""
import numpy as np
import pytest
import mujoco

from aow_sim.build_model import (CONTACT_PARTS, _part_contact, build_model,
                                 load_params)
from aow_sim.params import plant_digest

pytestmark = pytest.mark.contact


def _ground_contacts(model, settle=500):
    """{geom name touching the floor: (solref, mu)} after settling."""
    data = mujoco.MjData(model)
    for _ in range(settle):
        mujoco.mj_step(model, data)
    names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i)
             for i in range(model.ngeom)]
    floor = names.index("floor")
    out = {}
    for c in range(data.ncon):
        g1, g2 = data.contact.geom1[c], data.contact.geom2[c]
        if floor not in (g1, g2):
            continue
        other = g2 if g1 == floor else g1
        out[names[other]] = (tuple(np.round(data.contact.solref[c], 9)),
                             round(float(data.contact.friction[c][0]), 9))
    return out


def test_a_part_without_an_override_gets_the_globals_verbatim():
    """Every part the `sim.contact_parts` block leaves out resolves to the
    globals exactly, so a block with nothing in it is still the bit-exact no-op
    the split shipped as. The shipped block overrides the wheels' solref
    (2026-10-31) and the righting parts' sliding friction (2026-11-03, the
    lying pull); everything else is the globals."""
    sim = load_params()["sim"]
    shipped = sim.get("contact_parts") or {}
    assert set(shipped) == {"front_tire", "roller", "righting"}, (
        "bike_params.yaml's contact_parts block changed -- a deliberate physics "
        "change that moves plant_digest; update this test and re-export rather "
        "than deleting the assertion")
    for part in CONTACT_PARTS:
        kw = _part_contact(sim, part)
        over = shipped.get(part, {})
        assert kw["solref"] == list(over.get("solref", sim["contact_solref"]))
        assert kw["friction"][0] == over.get("friction_sliding", sim["friction_sliding"])
        assert kw["friction"][1] == sim["friction_torsional"]
    bare = {**sim, "contact_parts": {}}
    for part in CONTACT_PARTS:
        assert _part_contact(bare, part)["solref"] == list(sim["contact_solref"])


def test_the_split_did_not_move_the_plant_digest():
    """The whole reason the overrides are absent from the YAML.

    RE-BASELINED, not loosened. This pins a literal, so it goes red whenever
    the plant moves for ANY reason -- which is the point: it is the tripwire
    that asks "did you mean to move the plant?". Every re-baseline belongs in
    the log below with what moved it, so the history reads as a list of
    deliberate plant changes rather than as a number somebody kept bumping.

        e1ec36bfa670217e  the contact-parts split (the claim this test makes)
        eda849e7afaaca0f  2026-09-16  actuators.steer_kv 0.05 -> 0.0676 (the
                          XC330's back-EMF droop, derived, replacing a guess)
                          and righting.{arm,wings}.servo_kp/kv from tuning
                          knobs to the servo's own firmware gains
        8d8b25a809ea2f1a  2026-09-21  the steer servo as the firmware runs it:
                          actuators.steer_clip: duty (torque limit on the duty,
                          so it cannot outrun its motor, 23.2 -> 11.8 rad/s at
                          45 deg lead) and steer_command_delay_s 4 ms (measured
                          frame -> servo reference, frame-quantised)
        9f162dc4727110e2  2026-09-26  the XC330 as the X330 fixture measured it:
                          current_deadband / current_torque_gain (the
                          righting servo's current law) and the gearbox
                          friction block (both XC330s, load-proportional);
                          righting.{arm,wings}.servo_kp/kv 1.62/0.0519 ->
                          1.48/0.0473 (the same derivation with the measured k)
        8b804e519ba7fe87  2026-09-30  bike.steering.headset_friction_nm /
                          _per_n: the printed steer's bushing + thrust face,
                          a + b x front-tyre thrust, from the first print's
                          friction maps (steering-design.md)
        9953690d05e33ab6  2026-10-02  the detailed drivetrain is the default
                          plant: config/drivetrain_model.yaml moved, unchanged,
                          into bike_params.yaml's `drivetrain_model:` block --
                          the digest the smoothness-loss exports carry
        95630b212f03ffc4  2026-10-02  righting.wings.min_pinion_radius out of
                          bike_params.yaml (a constant of the retired geared
                          wings, build_model.MIN_PINION_RADIUS); no physics
        12d9639e3ce90f36  2026-10-05  bike.front_wheel: the measured wheel,
                          102.5 x 24 mm, 7 mm shoulders, the flat tread as
                          an 80 mm crown (was a designed 100 x 28 mm wheel)
        0e0e957e15c0248e  2026-10-09  righting.module: the V2 righting module (the
                          diamond + blades) on the default bike, its linkage
                          and blade inlined from their files, masses and the
                          crank armature GUESS, stroke 128.4 -> 129.3 (level
                          on the blade), the toe 2.2 mm longer (the stop
                          ~130, before the links) (righting-design.md)
        bc66ca20e1af66d5  2026-10-14  righting.module.blade_file: the V3 blade
                          (outer face vertical at stow, curving into V2's
                          toe), 28.6 -> 38.8 g each, stroke 129.3 -> 116.9
                          (its own level point); the linkage unchanged
        4b5355ed44d6ca8c  2026-10-17  righting.module.linkage_friction_nm /
                          _q2: the V2 linkage's measured pin friction on the
                          crank, 51 + 14.7 theta^2 mN m, under the gearbox's
                          (analysis/mechanism/righting_sweep.py, stubs only, unloaded)
        7893a119b19f17d6  2026-10-17  actuators.steer_kp 2.0 -> 2.3, steer_armature
                          0 -> 5.5e-4 kg m2 (kv held at the no-load droop) and
                          righting.module.crank_armature 1e-3 GUESS -> 5.5e-4:
                          open-loop sine sweeps of the steer XC330 (column on)
                          and the bare righting XC330 (analysis/servo/steer_response.py)
        0c0518e9225f399e  2026-10-19  the v2 bike as built: wheelbase 0.2005,
                          rake 20 (was 15), every frame part placed from the
                          v2 CAD (bike.frame_parts; servos on the centreline,
                          the chassis box a 30 g residual), the TM151 tilted
                          45 deg and moved, payload split battery / pi / u2d2 /
                          power_board, righting servo split from the fixed
                          box, and righting.rollcage as the roof; each
                          part shaped from the CAD's tight boxes (rails
                          their extruded outlines, pulleys discs, belts
                          their runs), the chassis residual spread over them,
                          the power board weighed (16 g, was 56 GUESS)
        28946489e64c05de  2026-10-21  no physics: config/ split into folders,
                          so righting.module.linkage_cad / blade_file now
                          name config/cad/ and config/linkage/, and the
                          `source:` notes name the cad/ modules by their
                          new package path (aow_sim.cad.<name>)
        6c0ad5cd33676eb5  2026-10-21  weighed by item: bike.chassis.mass (the
                          cables and fasteners) 30 GUESS -> 61 g measured,
                          bike.frame_parts.drive_belt_* 4 GUESS -> 15 g each
        4327521f0ca7a1cb  2026-10-21  no physics: the studies' blocks (testbed,
                          training_wheels, hockey, righting's roof / bumper /
                          arm / wings and their bike_width / bike_height) moved
                          to config/studies/ and out of the hash
                          (params.STUDY_PATHS); righting.module gained its own
                          servo_kp / kv, the wing pair's same numbers. The
                          default model is bit-identical (test_params_files)
        6446d8fa5b925702  2026-10-21  the XC330s' firmware registers moved in
                          from onboard.yaml (actuators.steer_gains,
                          righting.module.gains); actuators.steer_kp and
                          righting.module.servo_kp/kv now derived from them:
                          2.3 -> 2.30004, 1.48 -> 1.4795, 0.0473 -> 0.04734
                          (the old values were the same derivations, rounded)
        ce559fd6dabcc346  2026-10-31  sim.contact_parts: the front tire's and the
                          rollers' damping from the pivot drops, negative
                          solref at the shipped stiffness (-44321, -249 /
                          -115: 0.59 / 0.27 x critical, the sink unchanged);
                          sim.friction_sliding 0.9 GUESS -> 0.52 measured
                          (the front tire's lateral steady slide)
        2e7aa606d14cf8b7  2026-10-31  wheel_play into the default plant (was only
                          in the RL configs / exports): v5's front axle
                          0.33, headset 0.5, rear axle 2.5, rear sliding
                          1.0 mm total travel
        46c263de90495ac6  2026-10-31  bike.front_wheel.axle_friction_nm 0.015
                          measured (50 g at 30 mm, the loosened axle nut)
        47f14be28a5d6232  2026-11-03  the bike as weighed, 1003 g: the rollcage's
                          unfitted caps and sheet out (the 212 g `roof`
                          capsule -> the two rings, 34.1 g each, their own
                          contact, mass at the CAD centroid, + their 6-32s);
                          cables 41 g as a part up high; the Pi's mass 10 mm
                          to its port end; blades 38.8 -> 38.1 (slicer);
                          wing_hub split (rocker + knuckle, steel pin, the
                          slicer's stub, the wings' 6-32s); every other
                          printed estimate x bike.printed_mass_scale 0.930.
                          CoM 108.4 mm up against 108.9 +-0.5 hung
        d6e4355c56f3495c  2026-11-03  sim.contact_parts.righting.friction_sliding
                          0.10 measured (the bike lying, ~100 g to slide it);
                          the rollcage rings now take the righting part's
                          contact (they had the globals)
        c084bc8ede89f20a  2026-11-04  drivetrain_model: the 10-24 sawtooth
                          detent and filmed roller spring (the overlay every
                          policy since v4 trained on) folded in, and the
                          diff's speed drag past an onset (detent.viscous_*)
        d3cbdf0a564d6a33  2026-11-04  bike.chainstay_contact: the chainstays'
                          ends from the CAD, a contact in the jointed
                          righting build (drawn stubs in every build)
        3631d750142a6d60  2026-11-04  servos.xc330_t181 fitted to ROBOTIS's
                          performance graph (stall 0.80 -> 0.559, current
                          law 0.83/0.0165 -> 0.736/0.0444) and the steer's
                          kp per unit, kv and armature rescaled with it
        cb3c888c5fd58fa4  2026-11-05  servos.xc330_t181.performance_graph:
                          the graph traced (torque a cubic in speed, current
                          a quadratic), which the righting servo runs on; the
                          steer's line refitted over 0.08-0.28 N m (stall
                          0.559 -> 0.586) and its kp / kv / armature with it
        50167a80282fff2e  2026-11-05  servos.xc330_t181.current_law (Present
                          Current a cubic in motor torque through the bench
                          and the graph near stall); the linkage's unloaded
                          friction re-converted with it (0.051 + 0.0147 ->
                          0.0554 + 0.0137) and its pin-load term
                          (linkage_load_mu 0.22, journal / pin radii)
        85c710436332732e  2026-11-07  righting.module.ballast fitted, 72 g
                          (CAD y 78.3, z -20.259 from the rear axle) and
                          fixed.upper_case weighed 12 g, out of the printed
                          scale, at the hand-edited part's CAD centroid:
                          1003 -> 1080 g, CoM 108.4 -> 102.9 mm up
        3fcb5c914b90f460  2026-11-07  omni_wheel.hub.frame_contact: the hub
                          frame's two printed rims (torus dia 78, tube 6,
                          at +-13.5 mm) a righting contact, jointed build
        845030e3236384f8  2026-11-08  sim.contact_parts.righting.friction_rolling
                          2 mm (condim 6 on the righting parts): the bike
                          lying on a blade rocked for ever without it;
                          fitted to the right-side lifts, `model`
        7e666196125a2680  2026-12-06  righting.module: the new horn drive, servo
                          case and crank. Unloaded friction 0.0554 + 0.0137
                          -> 0.0326 + 0.0053 theta^2 (air sweep),
                          linkage_load_mu 0.22 -> 0.05 (the bike's lifts),
                          linkage_journal_radius 7 -> 8 mm (18 and 14 dia)
        7312d4e7d3f77f94  2026-12-07  wheel_play.rear_axle_lateral out: the
                          omni wheel's slide along its axle, +-0.5 mm
        917438ae2452322a  2026-12-07  sim.timestep 4e-4 -> 5e-4
    """
    assert plant_digest(load_params()) == "917438ae2452322a"


def test_every_part_gets_priority_so_it_dictates_its_contact():
    """Priority 1 against the floor's 0. Without it an override would AVERAGE
    with the floor and a soft part could never win."""
    for part in CONTACT_PARTS:
        assert _part_contact(load_params()["sim"], part)["priority"] == 1


def test_unknown_part_name_raises():
    """A typo must not silently fall back to the globals and look like it
    worked -- that is the failure mode this whole file exists to prevent."""
    with pytest.raises(KeyError):
        _part_contact(load_params()["sim"], "fornt_tire")


def test_ground_contacts_are_identical_with_and_without_the_split():
    """End to end: the contacts MuJoCo actually forms are unchanged.

    Compares the built model against one whose priorities are zeroed, i.e. the
    pre-split combination path, on the same settled pose.
    """
    p = load_params()
    with_split = build_model(p)
    without = build_model(p)
    without.geom_priority[:] = 0

    a = _ground_contacts(with_split)
    b = _ground_contacts(without)
    assert a and b, "nothing settled onto the floor"
    assert a == b, f"the split changed the contacts:\n  split={a}\n  plain={b}"


def test_an_override_actually_bites():
    """A front-tire override must reach the contact and NOT be averaged away.

    The floor stays at the global solref; averaging would give the midpoint, so
    reading back the override exactly is what proves priority is doing the work.
    """
    p = load_params()
    p["sim"]["contact_parts"] = {
        "front_tire": {"solref": [0.002, 1.0], "friction_sliding": 1.3}}
    kw = _part_contact(p["sim"], "front_tire")
    assert kw["solref"] == [0.002, 1.0]
    assert kw["friction"][0] == 1.3
    # torsional was not overridden and must still come from the globals
    assert kw["friction"][1] == p["sim"]["friction_torsional"]

    got = _ground_contacts(build_model(p))
    assert "front_tire" in got, "front tire never touched the floor"
    solref, mu = got["front_tire"]
    assert solref == pytest.approx((0.002, 1.0)), (
        f"front tire contact was {solref}; averaging with the floor would give "
        f"the midpoint, so priority is not being applied")
    assert mu == pytest.approx(1.3)


def test_an_override_on_one_part_leaves_the_others_alone():
    p = load_params()
    p["sim"]["contact_parts"] = {"front_tire": {"solref": [0.002, 1.0]}}
    assert _part_contact(p["sim"], "roller")["solref"] == list(
        p["sim"]["contact_solref"])
    assert _part_contact(p["sim"], "righting")["solref"] == list(
        p["sim"]["contact_solref"])


def _driven_rollout(model, n=3000):
    """A deterministic driven rollout -- same ctrl every call, no randomness.

    Driven rather than passive on purpose: the contact has to be LOADED for a
    contact change to show up, and a bike settling under gravity barely loads
    it. The sinusoids are arbitrary but fixed.
    """
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    out = []
    for k in range(n):
        t = k * model.opt.timestep
        data.ctrl[:] = 0.0
        if model.nu >= 3:
            data.ctrl[0] = 3.0 * np.sin(6.0 * t)
            data.ctrl[1] = 3.0 * np.sin(6.0 * t + 0.4)
            data.ctrl[2] = 0.3 * np.sin(2.0 * t)
        mujoco.mj_step(model, data)
        if k % 500 == 499:
            out.append(data.qpos.copy())
    return np.array(out)


def test_trajectory_is_BITWISE_identical_to_the_pre_split_model():
    """The claim the whole no-op rests on, at the level that matters.

    Contact parameters agreeing is necessary but not sufficient -- what has to
    be unchanged is the TRAJECTORY. Compared against the same model with
    priorities zeroed, which is exactly the pre-split combination path.

    Without the shipped FRICTION overrides: combination takes the larger
    friction, so the righting parts' measured 0.10 (2026-11-03) cannot survive
    the floor's 0.52 there -- that is what priority is for, and
    test_an_override_actually_changes_the_trajectory covers it. The wheels'
    negative solref does survive combination, and stays in.
    """
    p = load_params()
    for over in (p["sim"].get("contact_parts") or {}).values():
        over.pop("friction_sliding", None)
        over.pop("friction_torsional", None)
    split = build_model(p)
    pre = build_model(p)
    pre.geom_priority[:] = 0
    assert set(np.unique(split.geom_priority)) == {0, 1}, "split not applied"

    a, b = _driven_rollout(split), _driven_rollout(pre)
    assert np.array_equal(a, b), (
        f"the split moved the trajectory by {np.abs(a - b).max():.3e} -- it is "
        f"no longer a no-op, and every export in moves/ is provisional")


def test_an_override_actually_changes_the_trajectory():
    """The other half: the split is not merely inert plumbing.

    Without this, a bug that ignored `contact_parts` entirely would pass every
    other test in this file by being a perfect no-op.
    """
    p = load_params()
    base = _driven_rollout(build_model(p))

    q = load_params()
    q["sim"]["contact_parts"] = {
        "front_tire": {"solref": [0.002, 1.0], "friction_sliding": 1.3}}
    changed = _driven_rollout(build_model(q))

    assert not np.array_equal(base, changed), (
        "a front_tire override produced an identical trajectory -- the "
        "override is being dropped somewhere between config and geom")
    assert np.abs(base - changed).max() > 1e-3
