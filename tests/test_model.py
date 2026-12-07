"""Model correctness tests: compilation, couplings, geometry, and behavior."""

import copy

import mujoco
import numpy as np
import pytest

from aow_sim import geometry
from aow_sim.build_model import build_model, load_params

# Compilation, couplings, and derived envelopes -- all from bike_params.
# See `pytest --markers` for what each one means.
pytestmark = pytest.mark.geometry


@pytest.fixture(scope="module")
def params():
    # The IDEAL drive (drivetrain_model.base_params). These tests pin the
    # ideal build -- 3 actuators, 10 equalities, the rigid roller ratio, the
    # velocity-PI drive -- which the default detailed drivetrain changes on
    # purpose (two motor actuators, slop tendons, a firmware loop stepped from
    # Python). Its structure and behaviour: tests/test_drivetrain_model.py.
    from aow_sim.drivetrain_model import base_params
    return base_params(load_params())


@pytest.fixture(scope="module")
def full_model(params):
    return build_model(params, variant="full")


@pytest.fixture(scope="module")
def testbed_model(params):
    return build_model(params, variant="testbed")


def _step_for(model, data, seconds):
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
    assert np.all(np.isfinite(data.qacc)), "simulation blew up"


def test_variants_compile_with_expected_dofs(full_model, testbed_model, params):
    # full: free(6) + steer + front + hub + ring + 8 rollers + 2 inputs = 20,
    # + the righting module (2026-10-09): crank, 2 couplers, 2 wings = 25,
    # + the wheel play (2026-10-31): headset tilt, each axle's yaw and camber
    # = 30 (the rear axle's slide, the 31st, out 2026-12-07)
    assert full_model.nv == 30
    assert full_model.nu == 4  # drive_a, drive_b, steer, swing
    plain = build_model(params, variant="full", swing_linkage=False)
    assert (plain.nv, plain.nu) == (25, 3)
    # testbed: hub + ring + 8 rollers + 2 inputs = 12, + the rear axle's play
    # (yaw, camber) = 14
    assert testbed_model.nv == 14
    assert testbed_model.nu == 2
    # 8 roller couplings + 2 gearbox tendon constraints (+ the module's two
    # four-bar loop closures on the default bike)
    assert plain.neq == 10
    assert full_model.neq == 12


def test_steering_joint_unlimited(full_model):
    j = full_model.joint("steer_joint")
    assert not j.limited[0], "steering must allow continuous 360°+ rotation"


def _held_lead_speed(params, clip, lead_deg, seconds=0.6):
    """Steady steer speed with the target held `lead_deg` ahead of the wheel,
    bike held still in the air -- the unwind regime of steer.py's rock test."""
    p = copy.deepcopy(params)
    p["actuators"]["steer_clip"] = clip
    m = build_model(p)
    m.opt.gravity[:] = 0.0
    d = mujoco.MjData(m)
    d.qpos[2] += 0.5
    mujoco.mj_forward(m, d)
    aid = m.actuator("steer").id
    j = m.joint("steer_joint")
    qa, da = j.qposadr[0], j.dofadr[0]
    w = []
    for _ in range(int(seconds / m.opt.timestep)):
        d.qvel[:6] = 0.0
        d.ctrl[aid] = d.qpos[qa] + np.radians(lead_deg)
        mujoco.mj_step(m, d)
        w.append(d.qvel[da])
    return float(np.mean(w[len(w) // 2:]))


def test_steer_cannot_outrun_its_motor(params):
    """actuators.steer_clip: duty is the firmware's mode-4 law, clip(kp e) -
    kv w: identical to the old clip below saturation, and capped at the
    no-load speed above it. The `total` arm must outrun the motor at the
    45 deg lead bound, or this test is not reaching the limit at all."""
    assert params["actuators"]["steer_clip"] == "duty"
    w0 = params["servos"]["xc330_t181"]["no_load_rpm"] * 2 * np.pi / 60
    assert _held_lead_speed(params, "duty", 10) == pytest.approx(
        _held_lead_speed(params, "total", 10), rel=1e-3)
    assert _held_lead_speed(params, "total", 45) > 1.5 * w0
    assert _held_lead_speed(params, "duty", 45) == pytest.approx(w0, rel=0.01)


def test_steer_acts_on_the_command_from_one_delay_ago(params):
    """actuators.steer_command_delay_s, as MuJoCo's native actuator delay: a
    goal step moves no force until the delay has passed, and a reset clears
    the history rather than replaying the last command."""
    delay = params["actuators"]["steer_command_delay_s"]
    assert delay > 0.0
    m = build_model(params)
    m.opt.gravity[:] = 0.0
    d = mujoco.MjData(m)
    aid = m.actuator("steer").id
    n = int(round(delay / m.opt.timestep))

    def run(steps, ctrl):
        out = []
        for _ in range(steps):
            d.qvel[:6] = 0.0
            d.ctrl[aid] = ctrl
            mujoco.mj_step(m, d)
            out.append(float(d.actuator_force[aid]))
        return np.array(out)

    d.qpos[2] += 0.5
    mujoco.mj_forward(m, d)
    run(5, 0.0)
    f = run(n + 3, 0.2)
    assert np.abs(f[:n]).max() < 1e-9
    assert abs(f[n + 1]) > 0.1
    mujoco.mj_resetData(m, d)
    d.qpos[2] += 0.5
    mujoco.mj_forward(m, d)
    assert abs(run(1, 0.0)[0]) < 1e-9


def test_envelope_matches_outer_radius(params):
    ow = params["omni_wheel"]
    dev = geometry.envelope_deviation(
        ow["outer_radius"], ow["axle_mount_radius"], ow["roller"]
    )
    assert dev < 0.001, f"cone envelope deviates {dev*1000:.2f} mm from wheel outer radius"


def test_roller_coupling_ratio(params, testbed_model):
    """Drive the ring input: every roller spins by the identical angle, k x ring."""
    m = testbed_model
    d = mujoco.MjData(m)
    d.ctrl[m.actuator("drive_b").id] = 5.0
    _step_for(m, d, 1.0)
    ring = d.qpos[m.joint("ring_spin").qposadr[0]]
    rollers = np.array(
        [d.qpos[m.joint(f"roller_spin_{i}").qposadr[0]] for i in range(8)]
    )
    assert abs(ring) > 1.0, "ring did not spin"
    assert np.ptp(rollers) < 1e-9, "rollers out of sync (rigid gearing violated)"
    k = params["drivetrain"]["k_roller"]
    assert rollers[0] / ring == pytest.approx(k, rel=0.01)


def test_gearbox_mixing(params, testbed_model):
    """Differential: hub (carrier) tracks mix_hub_a * input A when B is held."""
    m = testbed_model
    d = mujoco.MjData(m)
    d.ctrl[m.actuator("drive_a").id] = 4.0
    _step_for(m, d, 1.0)
    hub_v = d.qvel[m.joint("hub_spin").dofadr[0]]
    in_v = d.qvel[m.joint("input_a_spin").dofadr[0]]
    assert hub_v == pytest.approx(in_v * params["drivetrain"]["mix_hub_a"], rel=0.02)


@pytest.mark.contact
def test_rest_stability(params):
    """With training wheels, the bike stands still: no jitter, drift, or sinking.

    Speeds are the max over the last 0.5 s, in two groups. The bike (free
    joint, steer, drivetrain, wings) must hold still. The rollers, the ring
    they gear to and the wheel-play joints get a looser bound of their own:
    since the rear axle's play (either its hinges or its slide, alone) went
    into bike_params on 2026-10-31, the one roller on the floor chatters at
    ~277 Hz, peak 0.53 rad/s (0.009 without play), the camber hinge 0.09 --
    micrometres at that frequency, the chassis under 0.001. It shrinks with
    the timestep (0.36 at 0.2 ms, 0.27 at 0.1 ms) and barely with hinge
    damping, so it is the solver, not a mode of the bike. The bound is ~2x
    what it is now: a growing chatter still fails here. The slide came out on
    2026-12-07: 0.51 -> 0.47, so the hinges alone do it (0.011 without them).
    """
    m = build_model(params, variant="full", training_wheels=True)
    d = mujoco.MjData(m)
    names = [m.joint(m.dof_jntid[i]).name for i in range(m.nv)]
    chatter = np.array([n.startswith("roller_spin") or n == "ring_spin" or "_play" in n
                        for n in names])
    _step_for(m, d, 1.5)
    peak = np.zeros(m.nv)
    for _ in range(int(0.5 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        peak = np.maximum(peak, np.abs(d.qvel))
    assert np.all(np.isfinite(d.qacc)), "simulation blew up"
    assert np.linalg.norm(d.qpos[:2]) < 0.005, "bike drifted at rest"
    r_rear = params["omni_wheel"]["outer_radius"]
    assert d.qpos[2] > r_rear - 0.002, "bike sank into the floor"
    worst = lambda mask: max(np.flatnonzero(mask), key=lambda i: peak[i])
    i = worst(~chatter)
    assert peak[i] < 0.05, f"bike jitters at rest: {names[i] or 'free joint'} {peak[i]:.3f} rad/s"
    i = worst(chatter)
    assert peak[i] < 1.0, f"roller / wheel-play chatter grew: {names[i]} {peak[i]:.3f} rad/s"


@pytest.mark.contact
def test_falls_without_support(params, full_model):
    """No training wheels, no control: the bike tips over like a real bike."""
    d = mujoco.MjData(full_model)
    d.qvel[3] = 0.1  # small roll-rate nudge off the unstable equilibrium
    _step_for(full_model, d, 2.0)
    up_z = np.zeros(9)
    mujoco.mju_quat2Mat(up_z, d.qpos[3:7])
    assert up_z[8] < 0.5, "bike should have fallen over (chassis z-axis tilted > 60°)"


@pytest.mark.contact
def test_forward_roll(params):
    """Equal drive input rolls the bike forward near the rigid-rolling speed."""
    m = build_model(params, variant="full", training_wheels=True)
    d = mujoco.MjData(m)
    for tag in ("drive_a", "drive_b"):
        d.ctrl[m.actuator(tag).id] = 6.0
    _step_for(m, d, 2.0)
    assert d.qpos[0] > 0.4, f"only advanced {d.qpos[0]:.3f} m"
    assert abs(d.qpos[1]) < 0.05, "veered sideways under symmetric drive"


@pytest.mark.contact
def test_lateral_crawl(params):
    """Opposed inputs = pure differential: rollers spin, rear wheel crawls
    sideways with (almost) no forward roll (hub = mean of the ring gears = 0)."""
    m = build_model(params, variant="full", training_wheels=True)
    d = mujoco.MjData(m)
    d.ctrl[m.actuator("drive_a").id] = 4.0
    d.ctrl[m.actuator("drive_b").id] = -4.0
    _step_for(m, d, 2.0)
    assert abs(d.qpos[1]) > 0.05, "no lateral crawl (AOW signature behavior missing)"
    # Trail makes the front end self-steer slightly during crawl, so some
    # forward arc is physical; it must just not dominate the lateral motion.
    assert abs(d.qpos[0]) < 0.7 * abs(d.qpos[1]), "opposed drive should mostly crawl, not roll"


def test_sensors_present(full_model):
    for name in ("ahrs_gyro", "ahrs_accel", "ahrs_quat",
                 "steer_pos", "steer_vel",
                 "input_a_pos", "input_a_vel", "input_b_pos", "input_b_vel"):
        assert full_model.sensor(name) is not None


# --------------------------------------------------------------------------
# The self-righting mechanisms (docs/plans/self-righting.md). Both are opt-in
# and mutually exclusive; neither may touch the bike every other test uses.


@pytest.fixture(scope="module")
def wing_model(params):
    return build_model(params, variant="full", righting=True, wings=True)


def test_righting_mechanisms_are_exclusive(params):
    """`righting=True` is the single arm, `wings=True` swaps it for the pair,
    and neither leaks into the plain bike -- nor does the righting MODULE
    (the default bike since 2026-10-09) leak into either study. The arm's
    mass would otherwise land in every wing torque reading and make the two
    studies incomparable."""
    from aow_sim.build_model import build_spec

    plain = build_spec(params, swing_linkage=False).to_xml()
    default = build_spec(params).to_xml()
    arm = build_spec(params, righting=True).to_xml()
    wings = build_spec(params, righting=True, wings=True).to_xml()
    assert "wing" not in plain and "righting" not in plain
    assert "swing_wing_right_toe" in default and "righting_arm" not in default
    assert "bumper_left" not in default         # the module has none (user)
    assert "swing_wing" not in arm and "swing_wing" not in wings
    assert "wing" not in arm and "righting_arm" in arm
    assert "righting_arm" not in wings and "wing_left_joint" in wings
    # Both mechanisms share the bumper pads that set the resting attitude.
    assert "bumper_left" in arm and "bumper_left" in wings


def test_wings_build(wing_model, params):
    w = params["righting"]["wings"]
    for name in ("wing_left_joint", "wing_right_joint"):
        assert wing_model.joint(name) is not None
    for name in ("wings_pos", "wings_vel"):
        assert wing_model.sensor(name) is not None
    # One actuator for the PAIR: the gear train is what makes a single servo
    # enough, so a second actuator here would be modelling a second servo.
    act = wing_model.actuator("wings")
    tau = params["servos"]["xc330_t181"]["stall_torque"] * w["gear_ratio"]
    assert act.forcerange == pytest.approx([-tau, tau])
    assert wing_model.joint(act.trnid[0]).name == "wing_right_joint"
    # Mechanical stops, per side: the pair can never be driven backwards
    # through stow into the chassis.
    assert np.degrees(wing_model.joint("wing_right_joint").range) == \
        pytest.approx([w["stow_deg"], w["deploy_deg"]])
    assert np.degrees(wing_model.joint("wing_left_joint").range) == \
        pytest.approx([-w["deploy_deg"], w["stow_deg"]])


def test_wings_mirror_through_the_reversal_gear(wing_model, params):
    """The equality constraint IS the reversal gear: driving the right wing
    must carry the left one through an equal and opposite angle.

    Run on a chassis pinned in place, so what is measured is the coupling and
    not a bike toppling out from under it. Free-flying, the pair still mirrors
    to ~0.7 deg once one wing is loaded against the floor and the other is in
    the air -- soft-constraint compliance, which is roughly what real gear
    backlash would look like anyway.
    """
    w = params["righting"]["wings"]
    d = mujoco.MjData(wing_model)
    mujoco.mj_forward(wing_model, d)
    pose, vel = d.qpos[:7].copy(), np.zeros(6)
    aid = wing_model.actuator("wings").id
    right = wing_model.joint("wing_right_joint").qposadr[0]
    left = wing_model.joint("wing_left_joint").qposadr[0]
    cmd, worst = 0.0, 0.0
    for _ in range(int(2.0 / wing_model.opt.timestep)):
        cmd = min(cmd + 0.7 * wing_model.opt.timestep, np.deg2rad(w["deploy_deg"]))
        d.ctrl[aid] = cmd
        mujoco.mj_step(wing_model, d)
        d.qpos[:7], d.qvel[:6] = pose, vel      # pin the chassis
        worst = max(worst, abs(d.qpos[left] - w["mirror"] * d.qpos[right]))
    assert np.degrees(d.qpos[right]) > 60, "the pair never deployed"
    # Loose on purpose: this catches a coupling that is MISSING or has the
    # wrong sign/coefficient, which is wrong by tens of degrees. Tightening it
    # to fractions of a degree only makes it brittle to geometry sweeps -- a
    # longer crank swings more inertia and loads the soft equality harder.
    assert np.degrees(worst) < 0.5, \
        f"wings drifted apart by {np.degrees(worst):.3f} deg"


def test_stowed_wings_clear_the_recoverable_set(params, wing_model):
    """Stowed, the wings are the lowest outboard thing on the bike, so they
    decide the lean at which something other than a tyre touches down. That
    has to stay outside the policy's recoverable set (up to 30.9 deg, see
    analysis/policy/no_return.py) or a savable lean turns into a scrape.

    Same construction as analysis/mechanism/self_righting.py's `landscape`: hold the bike
    clear of the floor at each roll angle and ask which geom is nearest it,
    rather than rotating about a fixed axle and hoping the wheel stays put."""
    d = mujoco.MjData(wing_model)
    floor = wing_model.geom("floor").id
    dyn = [i for i in range(wing_model.ngeom)
           if wing_model.geom_contype[i] and i != floor]
    wheels = {"front_tire"} | {f"roller_{i}_{s}" for i in range(8) for s in "ab"}
    touch = None
    for deg in range(0, 61):
        a = np.deg2rad(deg) / 2
        d.qpos[:] = 0.0
        d.qpos[2] = 0.5                          # clear of the floor
        d.qpos[3:7] = [np.cos(a), np.sin(a), 0.0, 0.0]
        mujoco.mj_forward(wing_model, d)
        gaps = [mujoco.mj_geomDistance(wing_model, d, floor, g, 2.0, None)
                for g in dyn]
        nearest = mujoco.mj_id2name(wing_model, mujoco.mjtObj.mjOBJ_GEOM,
                                    dyn[int(np.argmin(gaps))])
        if nearest not in wheels:
            touch = (deg, nearest)
            break
    assert touch is not None and touch[0] > 35, \
        f"stowed mechanism touches down at {touch} of roll"


def test_stowed_wings_park_outboard_of_the_drive_servos(wing_model, params):
    """The dogleg must crank OUTBOARD, so the stowed leg parks alongside the
    bike rather than converging on the centreline.

    This is the one wing constraint the physics cannot enforce: the wings
    collide with the floor and with nothing else, so an inboard crank puts the
    stowed leg straight through the drive servos (|y| = 15.75..44.25 mm) and
    the simulation runs perfectly happily."""
    d = mujoco.MjData(wing_model)
    mujoco.mj_forward(wing_model, d)
    servo = params["bike"]["frame_parts"]["servo_drive_right"]["geoms"][0]   # box y: across the bike
    face = abs(servo["pos"][1]) + servo["size"][1] / 2
    for tag in ("left", "right"):
        for part in ("leg", "foot"):
            y = abs(float(d.geom_xpos[wing_model.geom(f"wing_{tag}_{part}").id][1]))
            assert y >= face, \
                f"stowed wing_{tag}_{part} at |y|={y * 1000:.1f} mm is inboard " \
                f"of the drive servo face at {face * 1000:.1f} mm"


def test_wing_gear_train_fits(params):
    """The two wing gears MESH EACH OTHER and the servo drives one of them, so
    each disc is half the pivot spacing and the ratio only sizes the pinion.

    The property worth pinning is the DECOUPLING: with a central pinion the
    disc grew with the ratio, so buying torque widened the bike. Here the
    envelope is ratio-independent."""
    from aow_sim.build_model import wing_fit

    w = params["righting"]["wings"]
    f = wing_fit(params)
    # Equal discs on pivots 2*half_span apart -> each radius IS the half-span.
    assert f["disc_radius"] == pytest.approx(w["pivot"][1])
    assert f["disc_radius"] / f["pinion_radius"] == pytest.approx(w["gear_ratio"])
    assert not f["pinion_too_small"], "configured ratio needs an unprintable pinion"
    assert not f["grounds_out"], "the driven disc is bigger than the pivot height"
    assert w["gear_ratio"] <= f["max_ratio"]

    # More reduction still means a smaller pinion, and that is now the ONLY
    # ceiling on the ratio...
    lo, hi = copy.deepcopy(params), copy.deepcopy(params)
    lo["righting"]["wings"]["gear_ratio"] = 2.0
    hi["righting"]["wings"]["gear_ratio"] = 8.0
    assert wing_fit(hi)["pinion_radius"] < wing_fit(lo)["pinion_radius"]
    assert wing_fit(hi)["pinion_too_small"]
    # ...while the disc, and therefore the whole envelope, does not move at all.
    assert wing_fit(hi)["disc_radius"] == pytest.approx(wing_fit(lo)["disc_radius"])
    assert wing_fit(hi)["min_bike_width"] == pytest.approx(wing_fit(lo)["min_bike_width"])
    # The envelope is wide enough for the crank to clear its own disc.
    assert params["righting"]["bike_width"] >= f["min_bike_width"] - 1e-9


def test_wing_crank_clears_the_driven_disc(params):
    """The crank exists to carry the leg past the rim of its own gear. Below
    the disc radius the wing stands on the gear instead of on the floor --
    which the physics will not catch, since the discs are non-colliding."""
    from aow_sim.build_model import wing_fit

    short, long = copy.deepcopy(params), copy.deepcopy(params)
    disc = wing_fit(params)["disc_radius"]
    # Crank reach is the OUTBOARD component, so it depends on angle as well as
    # length -- swinging the crank inboard of 90 deg shortens the reach.
    short["righting"]["wings"].update(crank_length=disc * 0.5, crank_deg=90.0)
    long["righting"]["wings"].update(crank_length=disc * 1.5, crank_deg=90.0)
    assert wing_fit(short)["leg_stands_on_gear"]
    assert not wing_fit(long)["leg_stands_on_gear"]
    # Same length, cranked inboard -> reach shrinks by sin, and it can fail
    # even when the length alone would have cleared.
    tilted = copy.deepcopy(long)
    tilted["righting"]["wings"]["crank_deg"] = 30.0
    assert wing_fit(tilted)["crank_reach"] < wing_fit(long)["crank_reach"]
    assert wing_fit(tilted)["leg_stands_on_gear"]


def test_righting_envelope_is_derived_and_tangent(params):
    """The roof and the stowed wings are ONE envelope: the roof is the circle
    circumscribing the stowed wing tips, so the tips lie exactly on it.

    That tangency is the whole point -- upside down, tips ON the rolling
    surface cannot prop the bike up, while tips OUTSIDE it become outriggers
    and catch the bike part-way over (it stuck at 154 deg before the two were
    coupled). It is a geometric identity, so it is pinned here rather than
    left to a sweep to rediscover."""
    from aow_sim.params import derive_righting

    rg = params["righting"]
    w, roof = rg["wings"], rg["roof"]
    tip_y = w["pivot"][1] + w["crank_length"] * np.sin(np.deg2rad(w["crank_deg"]))
    tip_z = (w["pivot"][2] + w["crank_length"] * np.cos(np.deg2rad(w["crank_deg"]))
             + w["length"])
    assert tip_y == pytest.approx(rg["bike_width"] / 2)
    assert tip_z + roof["radius"] == pytest.approx(rg["bike_height"])
    assert np.hypot(tip_y, tip_z - roof["height"]) == pytest.approx(roof["radius"])

    # Driving the envelope moves all four derived dimensions together.
    wider = copy.deepcopy(params)
    for k in ("radius", "height"):
        wider["righting"]["roof"].pop(k)
    for k in ("crank_length", "length"):
        wider["righting"]["wings"].pop(k)
    wider["righting"]["bike_width"] = 0.150
    derive_righting(wider)
    w2, r2 = wider["righting"]["wings"], wider["righting"]["roof"]
    assert r2["radius"] == pytest.approx(0.075)
    assert w2["crank_length"] > w["crank_length"]      # tip pushed outboard
    tip2_y = w2["pivot"][1] + w2["crank_length"] * np.sin(np.deg2rad(w2["crank_deg"]))
    tip2_z = (w2["pivot"][2] + w2["crank_length"] * np.cos(np.deg2rad(w2["crank_deg"]))
              + w2["length"])
    assert np.hypot(tip2_y, tip2_z - r2["height"]) == pytest.approx(r2["radius"])


# -- drive velocity servo: the P-only / PI branch ---------------------------

def _pi_params(params, kv=0.016016, ki=0.6):
    p = copy.deepcopy(params)
    p["actuators"]["drive_kv"] = kv
    p["actuators"]["drive_ki"] = ki
    return p


def test_drive_ki_zero_is_still_the_p_only_plant(params):
    """ki = 0 must stay bit-exact with the pre-PI velocity actuator.

    The PI branch evaluated at ki = 0 would DROP the kv*ctrl term rather than
    reduce to the velocity actuator, so build_model branches instead of
    folding the two together. This is the test that says the branch is still
    there. It builds ki = 0 explicitly rather than reading the shipped value:
    the plant was armed to ki 0.6 on 2026-08-21, and the P-only form has to go
    on working regardless, because it is what every pre-2026-08-21 run and
    every `moves/` export was trained against.
    """
    kv = 0.5
    m = build_model(_pi_params(params, kv=kv, ki=0.0), variant="full")
    assert m.na == 0, "no activation state at ki = 0"
    aid = m.actuator("drive_a").id
    assert m.actuator_dyntype[aid] == mujoco.mjtDyn.mjDYN_NONE
    assert m.actuator_gainprm[aid][0] == pytest.approx(kv)
    assert m.actuator_biasprm[aid][:3] == pytest.approx([0.0, 0.0, -kv])


def test_shipped_plant_is_the_pi_form(params, full_model):
    """The armed default, so a silent revert to P-only is caught."""
    assert params["actuators"]["drive_ki"] > 0.0, "the shipped plant is PI"
    assert full_model.na == 2, "one activation per drive actuator"


def test_drive_ki_builds_the_pi_form(params, full_model):
    """force = ki*(act - theta) - kv*w, with act = integral(ctrl) dt."""
    kv, ki = 0.016016, 0.6
    m = build_model(_pi_params(params, kv, ki), variant="full")
    assert m.na == 2, "one activation per drive actuator"
    assert m.nu == full_model.nu, "ctrl still means commanded input-shaft speed"
    aid = m.actuator("drive_a").id
    assert m.actuator_dyntype[aid] == mujoco.mjtDyn.mjDYN_INTEGRATOR
    assert m.actuator_dynprm[aid][0] == pytest.approx(1.0)
    assert m.actuator_gainprm[aid][0] == pytest.approx(ki)
    assert m.actuator_biasprm[aid][:3] == pytest.approx([0.0, -ki, -kv])


@pytest.mark.contact
def test_pi_drive_holds_against_back_drive(params):
    """The integral term is what earns the low, physical drive_kv.

    At the derived droop gain (0.016016) the P-only actuator is open-loop
    voltage control: a steady disturbance torque back-drives it to a standing
    velocity error of tau/kv, and the bike creeps. That is why
    aow-contact-approximations.md section 6b could not simply lower drive_kv.
    The integrator removes the steady-state error, which is the whole reason
    the PI form exists.
    """
    def creep(ki, tau_d=0.02, secs=2.0):
        m = build_model(_pi_params(params, ki=ki), variant="full",
                        training_wheels=True)
        d = mujoco.MjData(m)
        dofs = [m.joint(f"input_{t}_spin").dofadr[0] for t in ("a", "b")]
        for _ in range(int(secs / m.opt.timestep)):
            d.qfrc_applied[dofs] = tau_d      # steady back-drive, both shafts
            mujoco.mj_step(m, d)
        assert np.all(np.isfinite(d.qacc)), "simulation blew up"
        return float(np.abs(d.qvel[dofs]).max()), float(d.qpos[0])

    w_p, x_p = creep(0.0)
    w_pi, x_pi = creep(0.6)
    # Measured 2026-08-21: 0.598 rad/s / 84 mm against 0.0004 rad/s / 0.8 mm.
    # The margins are loose because the point is the ORDER, not the value.
    assert w_p > 0.3, f"P-only should back-drive at kv 0.016, got {w_p:.4f} rad/s"
    assert w_pi < 0.01 * w_p, (
        f"integral term did not hold: P-only {w_p:.4f} rad/s, PI {w_pi:.4f}")
    assert abs(x_pi) < 0.05 * abs(x_p), (
        f"bike still crept under PI: {x_p:.4f} m vs {x_pi:.4f} m")


def test_reset_actuator_state_is_safe_to_call_unconditionally(params, full_model):
    """Every hand-rolled reset calls it; at ki = 0 there is nothing to reset."""
    from aow_sim.build_model import reset_actuator_state
    d = mujoco.MjData(full_model)
    reset_actuator_state(full_model, d)          # na == 0: must not raise
    m = build_model(_pi_params(params), variant="full")
    d = mujoco.MjData(m)
    d.act[:] = 3.0
    reset_actuator_state(m, d)
    assert np.all(d.act == 0.0), "default restores the at-rest equilibrium"
    reset_actuator_state(m, d, np.full(m.na, 1.5))
    assert np.all(d.act == 1.5), "an explicit activation is restored verbatim"


def test_bare_look_hides_the_mass_shapes_and_leaves_the_physics(params):
    """`--look bare` (teleop's and the mirror's default) only zeroes alpha:
    the wheels, wings and rollcage stay drawn, every mass shape and marker
    goes, and a fall is bit-identical to the fully drawn bike."""
    from aow_sim.build_model import strip_visuals
    full, bare = build_model(params), build_model(params)
    hidden = set(strip_visuals(bare))
    drawn = {bare.geom(g).name for g in range(bare.ngeom)
             if bare.geom_rgba[g][3] > 0 and bare.geom_bodyid[g] != 0}
    assert {"servo_drive_left", "payload_battery", "fork", "ahrs_site"} <= hidden
    assert {"front_tire", "front_tire_q0", "roller_0_a_q0", "hub_drawn",
            "rollcage_rear", "rollcage_front",
            "swing_wing_left", "swing_wing_right_toe"} <= drawn
    assert not any(n.startswith(("servo_", "payload_", "drive_")) for n in drawn)
    qpos = []
    for m in (full, bare):
        d = mujoco.MjData(m)
        d.qpos[3:7] = [0.996, 0.087, 0.0, 0.0]
        d.qpos[2] = 0.2
        _step_for(m, d, 0.5)
        qpos.append(d.qpos.copy())
    np.testing.assert_array_equal(*qpos)
