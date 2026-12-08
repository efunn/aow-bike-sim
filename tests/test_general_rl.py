"""General command-conditioned policy tests.

The spec tests are dependency-free and always run; env tests need gymnasium;
the trainer test needs stable-baselines3; the replay test skips until a
policy has been trained.
"""

import numpy as np
import pytest

from aow_sim.control.general_spec import (ACT_DIM, OBS_DIM, ActionBounds,
                                          build_obs, command_to_body,
                                          scale_action)

# general_spec's obs/action layout, shared by the trainer and the replay.
# See `pytest --markers` for what each one means.
pytestmark = pytest.mark.spec


def _obs(**kw):
    """build_obs with a nominal argument set; override by keyword."""
    a = dict(roll=0.02, roll_rate=-0.1, yaw_rate=0.3, steer=0.4,
             steer_rate=0.5, v_lon=0.8, v_lat=-0.05,
             v_cmd_lon=1.0, v_cmd_lat=0.0, psi_err=0.25,
             prev_action=[0.1, -0.2, 0.3])
    a.update(kw)
    return build_obs(**a)


def test_obs_spec_shape_and_encodings():
    obs = _obs()
    assert obs.shape == (OBS_DIM,)
    assert np.all(np.isfinite(obs))
    assert ACT_DIM == 3
    # sin/cos pairs live on the unit circle: 2*steer at (3,4), psi_err at (10,11)
    for i, j in ((3, 4), (10, 11)):
        assert obs[i]**2 + obs[j]**2 == pytest.approx(1.0, abs=1e-6)
    # prev_action is fed back (the last ACT_DIM slots)
    # prev_action occupies 12..14. It is NOT `obs[-3:]` any more: a policy
    # trained with a velocity window appends v_bar after it, deliberately, so
    # that the un-windowed layout stays a strict PREFIX of the windowed one.
    assert obs[12:15] == pytest.approx([0.1, -0.2, 0.3], abs=1e-6)


def test_obs_is_stationary():
    """The defining property of a general policy: the observation carries no
    notion of elapsed time or of when the policy was engaged. Identical state
    + identical command must give an identical obs, always.

    This is what `phase` (present in every finite-horizon move spec) breaks,
    and why those specs cannot be reused for an always-on controller."""
    import inspect
    from aow_sim.control import general_spec

    src = inspect.getsource(general_spec.build_obs)
    assert "phase" not in src, "general obs must not carry an episode clock"
    # calling twice with the same arguments is identical by construction;
    # the real content of this test is that build_obs takes no time/step
    # argument at all
    sig = inspect.signature(general_spec.build_obs).parameters
    for banned in ("phase", "t", "tau", "step", "elapsed", "horizon"):
        assert banned not in sig, f"build_obs must not take `{banned}`"
    assert _obs() == pytest.approx(_obs(), abs=0.0)


def test_steer_encoding_is_winding_invariant():
    """sin/cos(2*steer): the wheel is front-back symmetric, so a pi shift and
    any multi-turn winding must encode identically — this is what lets the
    general policy read raw multi-turn qpos with no pi-park rebasing."""
    base = _obs(steer=0.4)
    for shift in (np.pi, -np.pi, 2 * np.pi, 6 * np.pi):
        assert _obs(steer=0.4 + shift)[3:5] == pytest.approx(base[3:5], abs=1e-4)


def test_heading_is_mod_two_pi():
    """Unlike steer, the chassis has a front: heading must NOT be pi-symmetric
    (facing backward is not the same as facing forward)."""
    fwd, back = _obs(psi_err=0.0), _obs(psi_err=np.pi)
    assert not np.allclose(fwd[10:12], back[10:12], atol=1e-3)
    assert _obs(psi_err=2 * np.pi)[10:12] == pytest.approx(fwd[10:12], abs=1e-5)


def test_command_to_body_frame():
    """The command is a velocity VECTOR in the body frame, so stop and
    reverse are continuous rather than singular (a polar course/speed command
    is undefined at zero speed and flips discontinuously on reverse)."""
    # facing +x, commanded +x at 1 m/s -> pure longitudinal
    v_lon, v_lat, err = command_to_body((1.0, 0.0), 0.0, 0.0)
    assert (v_lon, v_lat) == pytest.approx((1.0, 0.0), abs=1e-9)
    assert err == pytest.approx(0.0)
    # facing +x, commanded +y -> pure lateral (+Y is left)
    v_lon, v_lat, _ = command_to_body((0.0, 1.0), 0.0, 0.0)
    assert (v_lon, v_lat) == pytest.approx((0.0, 1.0), abs=1e-9)
    # yaw-equivariance: rotate bike and command together -> same body command
    for psi in (0.3, 1.9, -2.7):
        c, s = np.cos(psi), np.sin(psi)
        got = command_to_body((c * 0.7 - s * 0.2, s * 0.7 + c * 0.2), psi, psi)
        assert got[:2] == pytest.approx((0.7, 0.2), abs=1e-9)
    # stop and reverse are ordinary points, not singularities
    assert command_to_body((0.0, 0.0), 0.0, 0.0)[:2] == pytest.approx((0.0, 0.0))
    assert command_to_body((-0.6, 0.0), 0.0, 0.0)[:2] == pytest.approx((-0.6, 0.0))
    # heading error wraps to (-pi, pi]
    assert command_to_body((0, 0), 3.0 * np.pi, 0.0)[2] == pytest.approx(np.pi)
    assert abs(command_to_body((0, 0), 0.0, 3.0)[2]) <= np.pi + 1e-9


@pytest.mark.policy
def test_action_contract_shared_with_moves():
    b = ActionBounds(8.0, 1.4, 40.0)
    sr, hub, diff = scale_action([2.0, -2.0, 0.5], b)      # clips to [-1, 1]
    assert (sr, hub, diff) == pytest.approx((8.0, -1.4, 20.0))
    assert scale_action([0.5, 0.5], b)[2] == 0.0           # feedforward form


# -- env ------------------------------------------------------------------

def _env(**env_over):
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config()
    cfg = {**cfg, "env": {**cfg["env"], "ball_prob": 0.0, **env_over}}
    return GeneralEnv(rl_cfg=cfg, seed=0)


def test_env_reset_step():
    env = _env()
    assert env.observation_space.shape == (OBS_DIM,)
    obs, _ = env.reset(seed=0)
    assert obs.shape == (OBS_DIM,) and np.all(np.isfinite(obs))
    rng = np.random.default_rng(1)
    term = trunc = False
    steps = 0
    while not (term or trunc) and steps < env.max_steps + 1:
        obs, r, term, trunc, info = env.step(rng.uniform(-1, 1, 3))
        assert np.all(np.isfinite(obs)) and np.isfinite(r)
        steps += 1
    assert term or trunc
    # determinism
    o1, _ = _env().reset(seed=5)
    o2, _ = _env().reset(seed=5)
    assert np.allclose(o1, o2)


def test_obs_carries_the_action_just_applied():
    """prev_action in the obs returned by step(a) is `a` -- what
    drive._general_compute feeds on the bike. Until 2026-10-14 it was the
    action before `a` (the obs was built before _prev_a was updated)."""
    env = _env()
    obs, _ = env.reset(seed=0)
    assert np.array_equal(obs[12:15], np.zeros(3))
    rng = np.random.default_rng(2)
    for _ in range(5):
        a = rng.uniform(-1, 1, 3).astype(np.float32)
        obs, *_ = env.step(a)
        assert np.allclose(obs[12:15], a, atol=1e-7)


def test_reset_obs_reads_the_ahrs_not_truth():
    """The obs `reset` returns carries the AHRS's attitude and rates, as
    every later one does. Until 2026-10-14 its cache was still empty when
    the obs read it, and entries 0-2 / 15-16 were MuJoCo truth."""
    from aow_sim.sim_ahrs import rpy_from_quat
    env = _env(ahrs_level="tm151_filter", obs_odometry=True,
               odometry_encoder="counts", obs_pitch=True)
    obs, _ = env.reset(seed=0)
    c = env._ahrs._cache
    assert c is not None
    roll, pitch, _ = rpy_from_quat(c["quat"])
    assert obs[0] == pytest.approx(roll, abs=1e-6)
    assert obs[1] == pytest.approx(c["gyro"][0], abs=1e-6)
    assert obs[2] == pytest.approx(c["gyro"][2], abs=1e-6)
    assert obs[-2] == pytest.approx(-pitch, abs=1e-6)
    assert obs[-1] == pytest.approx(-c["gyro"][1], abs=1e-6)
    # and it is not truth: the gyro's noise alone moves the rates
    assert obs[2] != env.data.qvel[5]


def test_smoothness_prices_the_step_between_successive_actions():
    """Moving the prev_action update must not move the w_smooth term: it
    still charges a_k - a_{k-1}."""
    rng = np.random.default_rng(3)
    acts = rng.uniform(-1, 1, (4, 3)).astype(np.float32)
    rewards = {}
    for w in (0.0, 1.0):
        env = _env()
        env.rw = {**env.rw, "w_smooth": w}
        env.w_smooth = np.full(3, w)
        env.reset(seed=0)
        rewards[w] = [env.step(a)[1] for a in acts]
    prev = np.zeros(3)
    for k, a in enumerate(acts):
        charged = rewards[0.0][k] - rewards[1.0][k]
        assert charged == pytest.approx(float(np.sum((a - prev) ** 2)), rel=1e-5)
        prev = a


def test_terminates_only_on_fall():
    """An always-on controller has no success state to stop at — the only
    early exit is falling over."""
    env = _env()
    env.reset(seed=0)
    term = trunc = False
    info = {}
    for _ in range(env.max_steps + 1):
        _o, _r, term, trunc, info = env.step(np.zeros(3))
        if term or trunc:
            break
    assert not (term and not info["fell"]), "terminated without falling"
    if term:
        assert info["fell"]


def test_command_resamples_mid_episode_as_step_change():
    """The operator can stop or reverse instantly, so commands are redrawn as
    step changes mid-episode — not ramped.

    Resampling is forced fast here (the shipped 1.5-4.0 s is longer than an
    untrained policy survives) so the mechanism is exercised on the real
    step() path rather than by poking internals."""
    env = _env(resample_s=[0.06, 0.08])
    env.reset(seed=3)
    env.set_difficulty(1.0)
    jumps, sizes = 0, []
    prev = env._v_cmd_w.copy()
    for _ in range(env.max_steps):
        _o, _r, term, trunc, _i = env.step(np.zeros(3))
        if not np.allclose(env._v_cmd_w, prev):
            jumps += 1
            sizes.append(float(np.linalg.norm(env._v_cmd_w - prev)))
            prev = env._v_cmd_w.copy()
        if term or trunc:
            break
    assert jumps >= 1, "command never resampled"
    # a step change, not a ramp: each jump is a finite discontinuity
    assert max(sizes) > 1e-2


def test_eval_options_hold_a_fixed_command():
    """The deterministic eval grid pins one command for a whole episode."""
    env = _env()
    env.reset(seed=0, options={"v_cmd": (0.5, 0.0), "psi_cmd_rel": np.pi / 2,
                               "difficulty": 1.0})
    v0, psi0 = env._v_cmd_w.copy(), env._psi_cmd
    for _ in range(40):
        _o, _r, term, trunc, _i = env.step(np.zeros(3))
        if term or trunc:
            break
    assert np.allclose(env._v_cmd_w, v0) and env._psi_cmd == pytest.approx(psi0)


def _rw_env(w_smooth, **env_over):
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config()
    cfg = {**cfg,
           "env": {**cfg["env"], "ball_prob": 0.0, **env_over},
           "reward": {**cfg["reward"], "w_smooth": w_smooth},
           "randomization": {**cfg["randomization"], "enabled": False}}
    return GeneralEnv(rl_cfg=cfg, seed=0)


def test_per_channel_w_smooth_reduces_to_the_scalar():
    """The three action channels are not interchangeable -- under a uniform
    weight `steer` and `hub` gave up their chatter and `diff` did not -- so
    w_smooth may be given per channel. The list form must be a strict
    generalisation: all three entries equal has to reproduce the scalar
    reward EXACTLY, or every config predating the change silently moves.
    """
    rng = np.random.default_rng(0)
    acts = rng.uniform(-1, 1, (60, 3))

    def rewards(w):
        env = _rw_env(w)
        env.reset(seed=11)
        env.set_difficulty(1.0)
        out = []
        for a in acts:
            _o, r, term, trunc, _i = env.step(a)
            out.append(r)
            if term or trunc:
                break
        return np.array(out)

    scalar = rewards(0.05)
    assert rewards([0.05, 0.05, 0.05]) == pytest.approx(scalar, abs=0.0)
    # ... and pricing one channel differently actually changes the reward, in
    # the direction of a bigger penalty on a channel that is moving.
    diff_priced = rewards([0.05, 0.05, 0.25])
    assert not np.allclose(diff_priced, scalar)
    assert np.all(diff_priced <= scalar + 1e-12)


def _copper_run(w_copper, n=40, **rand_over):
    """Random actions from one seed; per step (obs, reward, info, idle, env),
    where idle is the w_hub_idle fade at THAT step's state (env is the one
    live object, so its state is only the final step's).
    w_copper None = the key absent, as in every config predating it."""
    from aow_sim.control.balance import extract_state
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config()
    rw = dict(cfg["reward"])
    if w_copper is not None:
        rw["w_copper"] = w_copper
    cfg = {**cfg, "env": {**cfg["env"], "ball_prob": 0.0}, "reward": rw,
           "randomization": {**cfg["randomization"], "enabled": False,
                             **rand_over}}
    env = GeneralEnv(rl_cfg=cfg, seed=0)
    env.reset(seed=11)
    env.set_difficulty(1.0)
    acts = np.random.default_rng(0).uniform(-1, 1, (n, 3))
    out = []
    for a in acts:
        o, r, term, trunc, info = env.step(a)
        st = extract_state(env.data, env._p0)
        out.append((o, r, info, env._idle_frac(np.hypot(st.v_lon, st.v_lat)),
                    env))
        if term or trunc:
            break
    return out


def test_w_copper_zero_is_the_absent_key():
    """0.0 must reproduce a config without the key EXACTLY -- nothing is even
    accumulated then -- or every existing config silently moves."""
    absent, zero = _copper_run(None), _copper_run(0.0)
    assert len(absent) == len(zero)
    for (o0, r0, i0, _, _), (o1, r1, i1, _, _) in zip(absent, zero):
        assert np.array_equal(o0, o1)
        assert r1 == r0
        assert i0["copper"] == i1["copper"] == 0.0


def test_w_copper_prices_the_reward_and_nothing_else():
    """The term may only move the REWARD: physics and observations are
    bit-identical, and the reward drops by exactly w * copper * idle_frac,
    the same fade w_hub_idle uses. copper is a sum of three squared stall
    fractions on force-limited actuators, so it lies in (0, 3]."""
    w = 2.0
    base, priced = _copper_run(None), _copper_run(w)
    assert len(base) == len(priced)
    for (o0, r0, _, _, _), (o1, r1, info, idle, _) in zip(base, priced):
        assert np.array_equal(o0, o1)
        expect = w * info["copper"] * idle
        assert r0 - r1 == pytest.approx(expect, rel=1e-12, abs=1e-12)
        assert 0.0 < info["copper"] <= 3.0 + 1e-9


def test_w_copper_normalises_by_the_nominal_stall_torque():
    """actuator_frac rescales forcerange per episode (battery voltage). The
    stall scale must stay NOMINAL, or a weak-battery episode would price the
    same torque as cheaper."""
    run = _copper_run(1.0, n=1, enabled=True, actuator_frac=0.15)
    env = run[0][4]
    ids = env._cu_ids
    nominal = 1.0 / env._rand._forcerange0[ids, 1]
    moved = False
    for seed in range(4):
        env.reset(seed=seed)
        moved |= not np.allclose(env.model.actuator_forcerange[ids, 1],
                                 env._rand._forcerange0[ids, 1])
        assert np.array_equal(env._cu_inv_stall, nominal)
    assert moved, "actuator_frac never moved forcerange -- the test is vacuous"


def test_axle_friction_range_draws_the_front_axle_and_restores_it():
    """axle_friction_range (2026-10-31): the front axle's frictionloss drawn
    per episode inside [lo, hi]; randomization off puts bike_params' own back.
    Absent, nothing about the draws changes (it is the last one)."""
    pytest.importorskip("gymnasium")
    from aow_sim.build_model import load_params
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config()
    rnd = {**cfg["randomization"], "enabled": True, "axle_friction_range": [0.0, 0.035]}
    env = GeneralEnv(rl_cfg={**cfg, "env": {**cfg["env"], "ball_prob": 0.0},
                             "randomization": rnd}, seed=0)
    dof = env.model.joint("front_spin").dofadr[0]
    nominal = env._rand._axle0
    assert nominal == pytest.approx(load_params()["bike"]["front_wheel"]["axle_friction_nm"])
    seen = set()
    for seed in range(6):
        env.reset(seed=seed)
        v = float(env.model.dof_frictionloss[dof])
        assert 0.0 <= v <= 0.035
        seen.add(round(v, 6))
    assert len(seen) > 1, "never drew -- the test is vacuous"
    env._rand.reset_nominal()
    assert env.model.dof_frictionloss[dof] == nominal


def test_per_channel_w_smooth_rejects_a_short_list():
    """A 2-list against 3 channels would quietly leave `diff` unpriced --
    which is exactly the experiment being run, so it must never happen by
    accident."""
    from aow_sim.control.general_env import _per_channel

    assert _per_channel(0.05, 3, "w") == pytest.approx([0.05] * 3)
    assert _per_channel([0.05, 0.05, 0.25], 2, "w") == pytest.approx([0.05] * 2)
    with pytest.raises(ValueError, match="action channels"):
        _per_channel([0.05, 0.05], 3, "w")


def test_curriculum_widens_command_range():
    """Difficulty scales the sampled command envelope: gentle at 0, full at 1."""
    env = _env()
    env.reset(seed=0)
    rng = np.random.default_rng(0)

    def spread(diff, n=200):
        env.set_difficulty(diff)
        env._psi = 0.0
        env._step = 0
        speeds, heads = [], []
        for _ in range(n):
            env._sample_command(rng)
            speeds.append(np.linalg.norm(env._v_cmd_w))
            heads.append(abs(env._psi_cmd))
        return max(speeds), max(heads)

    v_lo, h_lo = spread(0.0)
    v_hi, h_hi = spread(1.0)
    assert v_hi > v_lo and h_hi > h_lo
    assert v_hi <= env.v_max * 1.5 + 1e-6      # within the configured envelope
    assert h_lo <= np.deg2rad(30.0) + 1e-6     # gentle heading steps at diff 0


def test_p_v_zero_alone_cannot_produce_the_eval_grids_hold():
    """`p_v_zero` zeroes v_lon only, so its draws are not the HOLD command.

    train_general_rl's eval grid carries a `hold` family -- v_lon, v_lat and
    the heading step all exactly zero -- and it is the only family where drift
    is defined. This pins WHY that command needs its own draw: at any live
    difficulty the lateral term is a continuous variate and the heading step
    is another, so a zero-forward draw still crabs and still turns.
    """
    env = _env(p_v_zero=1.0, p_cmd_hold=0.0)
    env.reset(seed=0)
    env.set_difficulty(0.15)      # the shipped curriculum `start`
    rng = np.random.default_rng(0)
    for _ in range(200):
        env._psi = 0.0
        env._sample_command(rng)
        assert np.linalg.norm(env._v_cmd_w) > 0.0, (
            "a zero-forward draw came out as a full hold, which would make "
            "p_cmd_hold redundant -- check v_lat_frac and the difficulty")


def test_p_cmd_hold_draws_the_eval_grids_hold_command():
    """`p_cmd_hold` produces exactly (0, 0) velocity and freezes the heading.

    Freezing rather than re-anchoring is the contract: `drive.set_command`
    leaves `_gen_psi_cmd` alone when the operator releases the stick, so the
    trained idle state must be "converge to the last commanded heading and
    stay there", not "adopt whatever heading I happen to have".
    """
    env = _env(p_cmd_hold=1.0)
    env.reset(seed=0)
    env.set_difficulty(1.0)       # hardest case: crab and +-pi both wide open
    rng = np.random.default_rng(0)

    env._psi_cmd = 0.7            # a command the bike has not reached yet
    for psi in (0.0, 0.3, -1.2):
        env._psi = psi
        env._sample_command(rng)
        assert np.all(env._v_cmd_w == 0.0)
        assert env._psi_cmd == 0.7, "the heading command must not be re-anchored"

    # At reset there is no previous command to freeze, so it anchors.
    env._psi = 0.42
    env._sample_command(rng, first=True)
    assert np.all(env._v_cmd_w == 0.0)
    assert env._psi_cmd == pytest.approx(0.42)


def test_p_cmd_hold_defaults_off_so_existing_configs_are_unchanged():
    """Every config written before the knob must describe the run it trained."""
    env = _env()
    assert env.p_cmd_hold == 0.0
    assert env.families is None, "the family sampler must be opt-in too"


# -- the family sampler (cmd_families) ------------------------------------

_FAMILIES = {"hold_min": 0.10, "hold_decay": 3.0,
             "straight":      {"onset": 0.00, "full": 0.30, "weight": 1.5},
             "turn_in_place": {"onset": 0.05, "full": 0.45, "weight": 1.0},
             "moving_turn":   {"onset": 0.20, "full": 0.70, "weight": 2.0}}


def _fam_env(**over):
    return _env(cmd_families=_FAMILIES, v_lat_frac=0.0, **over)


def _draw_families(env, d, n=8000, seed=0):
    """Classify n draws at difficulty `d` into the four cells."""
    rng = np.random.default_rng(seed)
    env.set_difficulty(d)
    counts = dict(hold=0, in_place=0, straight=0, moving_turn=0)
    for _ in range(n):
        env._psi = env._psi_cmd = 0.0
        env._sample_family_command(rng)
        moving = np.linalg.norm(env._v_cmd_w) > 0.0
        turning = env._psi_cmd != 0.0
        counts["moving_turn" if (moving and turning) else "straight" if moving
               else "in_place" if turning else "hold"] += 1
    return {k: v / n for k, v in counts.items()}


def test_the_four_families_partition_the_command_space():
    """With the lateral command dropped, every draw is exactly one family.

    That is what makes the weights readable against the eval grid: its
    sixteen non-crab commands split 1 / 5 / 3 / 7 across these same cells.
    A non-zero `v_lat_frac` would break the partition silently.
    """
    env = _fam_env()
    env.reset(seed=0)
    for d in (0.0, 0.3, 0.7, 1.0):
        assert sum(_draw_families(env, d).values()) == pytest.approx(1.0)


def test_hold_ramps_out_and_the_others_ramp_in():
    """Difficulty 0 is a PURE hold stage; hold decays to its floor at d=1."""
    env = _fam_env()
    env.reset(seed=0)
    lo, hi = _draw_families(env, 0.0), _draw_families(env, 1.0)

    assert lo["hold"] == 1.0, "difficulty 0 must be nothing but holds"
    assert hi["hold"] == pytest.approx(_FAMILIES["hold_min"], abs=0.02)
    # Each of the other three is absent at d=0 and present at d=1.
    for k in ("straight", "in_place", "moving_turn"):
        assert lo[k] == 0.0 and hi[k] > 0.1, k
    # `straight` opens first and `moving_turn` last -- the onsets, observed.
    mid = _draw_families(env, 0.15)
    assert mid["straight"] > 0.0 and mid["moving_turn"] == 0.0


def test_family_magnitudes_respect_their_floors():
    """A non-zero draw is never small enough to impersonate its neighbour.

    Without floors a 2 deg "turn in place" is a hold and a 0.01 m/s "straight"
    is one too, which would put the families back to overlapping -- the exact
    failure the explicit mix exists to remove.
    """
    env = _fam_env()
    env.reset(seed=0)
    env.set_difficulty(1.0)
    rng = np.random.default_rng(1)
    for _ in range(4000):
        env._psi = env._psi_cmd = 0.0
        env._sample_family_command(rng)
        speed = float(np.linalg.norm(env._v_cmd_w))
        step = abs(env._psi_cmd)
        assert speed == 0.0 or speed >= env.v_lo - 1e-9
        assert step == 0.0 or step >= env.step_lo - 1e-9


def test_signed_magnitude_is_two_sided_and_shaped():
    """Sign is a coin flip; the density leans on the exponent, not the range.

    Exponent 0 is the flat draw the legacy sampler used. Raising it must move
    mass toward the ceiling -- that is the whole reason it exists, since a
    widening uniform dilutes its own large-turn tail as the span grows.
    """
    from aow_sim.control.general_env import GeneralEnv
    rng = np.random.default_rng(0)
    flat = np.array([GeneralEnv._signed_magnitude(rng, 10.0, 180.0, 0.0)
                     for _ in range(20000)])
    lean = np.array([GeneralEnv._signed_magnitude(rng, 10.0, 180.0, 1.0)
                     for _ in range(20000)])
    for x in (flat, lean):
        assert np.mean(x > 0) == pytest.approx(0.5, abs=0.02)
        assert np.all(np.abs(x) >= 10.0 - 1e-9) and np.all(np.abs(x) <= 180.0)
    assert np.mean(np.abs(lean)) > np.mean(np.abs(flat)) + 15.0


def test_hold_max_keeps_a_motion_command_in_the_mix_at_difficulty_zero():
    """`hold_max` < 1 is what stops difficulty 0 being a pure standstill.

    Arm 1 ran at 100% hold there, learned a hold drifting backwards at
    0.192 m/s, and that scores `0.5*(exp(-(0.192/0.35)^2) + 1) = 0.87` against
    `advance_score: 0.6` -- so the gate certified it and forward motion never
    appeared in 20M steps. With `straight` in the mix from step 0, clearing the
    gate needs hub in both directions.
    """
    fam = {**_FAMILIES, "hold_max": 0.4,
           "straight": {"onset": 0.0, "full": 0.0, "weight": 1.5}}
    env = _env(cmd_families=fam, v_lat_frac=0.0)
    env.reset(seed=0)
    at_zero = _draw_families(env, 0.0)
    assert at_zero["hold"] == pytest.approx(0.4, abs=0.02)
    assert at_zero["straight"] == pytest.approx(0.6, abs=0.02)
    # and the d=1 end is untouched by the new knob
    assert _draw_families(env, 1.0)["hold"] == pytest.approx(0.1, abs=0.02)


def test_a_crab_command_is_sideways_of_the_commanded_heading_and_takes_its_share():
    """Optional family: the heading asked for stays, the speed is across it and
    inside the family's own v_max, and the other four shrink in proportion."""
    fam = {**_FAMILIES, "crab": {"onset": 0.0, "full": 0.0, "weight": 1.0, "v_max": 0.3}}
    env = _env(cmd_families=fam, v_lat_frac=0.0)
    env.reset(seed=0)
    env.set_difficulty(1.0)
    w = env._family_weights()
    assert len(w) == 5 and sum(w) == pytest.approx(1.0)
    rng, n, signs = np.random.default_rng(0), 0, set()
    for _ in range(4000):
        psi = env._psi_cmd
        env._sample_family_command(rng)
        c, s = np.cos(env._psi_cmd), np.sin(env._psi_cmd)
        lon, lat = np.array([[c, s], [-s, c]]) @ env._v_cmd_w
        if abs(lat) > 1e-9:
            n += 1
            signs.add(np.sign(lat))
            assert abs(lon) < 1e-9 and env.v_lo <= abs(lat) <= 0.3
            assert env._psi_cmd == psi
    assert n / 4000 == pytest.approx(w[4], abs=0.03) and signs == {1.0, -1.0}


def test_hold_max_defaults_to_one_so_arm_one_is_unchanged():
    env = _env(cmd_families=_FAMILIES, v_lat_frac=0.0)
    env.reset(seed=0)
    assert env.families["hold_max"] == 1.0
    assert _draw_families(env, 0.0)["hold"] == 1.0


def test_speed_ratio_is_signed_so_a_reversing_policy_is_legible():
    """The floor at 0.0 made every wrong-direction policy read exactly 0.000.

    `general_rl_cmd_curriculum` reported `speed_ratio_fwd` 0.000 at all twenty
    evals; underneath it was reversing at ~40% of the commanded forward speed.
    "Achieves nothing" and "drives the other way" need different fixes.
    """
    from aow_sim.train_general_rl import _behaviour_metrics

    def row(cmd, v_ach):
        return {"cmd": cmd, "v_ach": v_ach, "t_head_s": 1.0, "drift_m": 0.0,
                "steer_deg": 0.0, "track": 0.5, "fell": False,
                "vel_err": 0.0, "head_err_deg": 0.0, "steps": 750}

    m = _behaviour_metrics([
        row((0.0, 0.0, 0), 0.0),
        row((0.8, 0.0, 0), -0.32),   # told forward, drives BACKWARD
        row((-0.5, 0.0, 0), -0.5),   # reverse on target
    ])
    assert m["speed_ratio_fwd"] == pytest.approx(-0.4)
    assert m["speed_ratio_rev"] == pytest.approx(1.0)


def test_the_family_arm_config_is_wired_end_to_end():
    """The shipped arm must actually select the family sampler."""
    from aow_sim.build_model import load_params
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config("config/rl/archive/rl_general_cmd_curriculum.yaml")
    assert cfg["env"]["v_lat_frac"] == 0.0, "the partition needs no lateral"
    assert cfg["curriculum"]["start"] == 0.0, "d=0 is the pure-hold stage"
    assert "w_pitch" not in cfg["reward"] and cfg["env"]["obs_pitch"] is True
    # This arm reads the onboard estimate, so the env needs real params.
    env = GeneralEnv(load_params(), rl_cfg=cfg, seed=0)
    assert env.families is not None
    assert env.resample_s == (2.0, 6.0)



def _fade_env(fade):
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config()
    env = {**cfg["env"], "ball_prob": 0.0}
    if fade is not None:
        env["diff_fade"] = fade
    cfg = {**cfg, "env": env,
           "randomization": {**cfg["randomization"], "enabled": False}}
    return GeneralEnv(rl_cfg=cfg, seed=0)


def test_diff_fade_ramps_the_differential_out_with_difficulty():
    """`diff_fade: [lo, hi]` is full authority below lo, none above hi."""
    env = _fade_env([0.3, 0.9])
    got = []
    for d in (0.0, 0.3, 0.6, 0.9, 1.0):
        env.set_difficulty(d)
        got.append(env.diff_scale())
    assert got == pytest.approx([1.0, 1.0, 0.5, 0.0, 0.0])
    # Absent key: no fade at any difficulty, so existing configs are unchanged.
    plain = _fade_env(None)
    plain.set_difficulty(1.0)
    assert plain.diff_scale() == 1.0


def test_faded_differential_is_dead_and_reads_back_as_zero():
    """At full fade the diff output must change nothing, and prev_action must
    carry 0 there -- what replay feeds back for a zero bound."""
    def run(diff):
        env = _fade_env([0.3, 0.9])
        env.reset(seed=11)
        env.set_difficulty(1.0)
        out = []
        for _ in range(20):
            o, r, *_ = env.step(np.array([0.2, 0.1, diff], np.float32))
            out.append((o, r))
        return out, env
    a, env = run(1.0)
    b, _ = run(-1.0)
    for (oa, ra), (ob, rb) in zip(a, b):
        assert np.array_equal(oa, ob) and ra == rb
    assert env._prev_a[2] == 0.0


def test_diff_fade_must_end_by_difficulty_one():
    with pytest.raises(ValueError, match="diff_fade"):
        _fade_env([0.5, 1.2])


def test_export_bounds_pin_a_faded_differential():
    """The .npz carries the bounds replay scales by, so a faded differential
    is exported as diff_max 0; without a fade the bounds are the config's."""
    pytest.importorskip("stable_baselines3")
    from aow_sim.control.general_env import _load_rl_config
    from aow_sim.train_general_rl import export_bounds
    cfg = _load_rl_config("config/rl/archive/rl_general_nodiff.yaml")
    b = export_bounds(cfg)
    assert b["diff_max"] == 0.0
    assert b["steer_rate_max"] == cfg["env"]["action_bounds"]["steer_rate_max"]
    assert cfg["env"]["action_bounds"]["diff_max"] > 0, "config left alone"
    base = _load_rl_config("config/rl/rl_general_smooth_temporal.yaml")
    assert export_bounds(base) == base["env"]["action_bounds"]


def test_nodiff_config_is_smooth_temporal_plus_its_listed_changes():
    """The arm differs from the pointer's config in exactly the blocks its
    header lists, so the comparison stays readable."""
    from aow_sim.control.general_env import _load_rl_config
    a = _load_rl_config("config/rl/rl_general_smooth_temporal.yaml")
    b = _load_rl_config("config/rl/archive/rl_general_nodiff.yaml")
    ea, eb = a["env"], b["env"]
    added = {k: eb[k] for k in eb if k not in ea}
    assert added == {"obs_swing": True, "act_swing": True,
                     "swing_linkage": True, "righting_module": "v2",
                     "swing_tip_mass_kg": 0.1,
                     "wing_max_deg": 129.3, "wing_touch_fails": True,
                     "diff_fade": [0.3, 0.9]}
    assert eb["action_bounds"] == {**ea["action_bounds"], "wing_rate_max": 12.0}
    assert eb["cmd_families"] == {**ea["cmd_families"],
                                  "hold_min": 0.5, "hold_max": 0.8}
    assert b["reward"] == {**a["reward"], "w_smooth": [0.05, 0.05, 0.25, 0.05]}
    # Not one of nodiff's changes: temporal's ball went to 0 on 2026-10-13,
    # after both trained at 0.25, so a copy would not carry it. nodiff's
    # config still records what its run had.
    assert (ea["ball_prob"], eb["ball_prob"]) == (0.0, 0.25)
    strip = lambda c: {**c, "env": {k: v for k, v in c["env"].items()
                                    if k not in (*added, "action_bounds",
                                                 "cmd_families", "ball_prob")},
                       "reward": None}
    assert strip(a) == strip(b)


def _linkage_env(tip=0.1, touch=True):
    pytest.importorskip("gymnasium")
    from aow_sim.build_model import load_params
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config("config/rl/archive/rl_general_nodiff.yaml")
    env = {**cfg["env"], "ball_prob": 0.0, "swing_tip_mass_kg": tip,
           "wing_touch_fails": touch}
    cfg = {**cfg, "env": env,
           "randomization": {**cfg["randomization"], "enabled": False}}
    return GeneralEnv(load_params(), rl_cfg=cfg, seed=0)


def test_linkage_env_builds_the_four_bar_with_tip_masses():
    from aow_sim.build_model import load_params
    from aow_sim.params import wing_hub_mass
    e = _linkage_env()
    mod = load_params()["righting"]["module"]
    m, w = e.model, mod["blade"]["mass"] + wing_hub_mass(mod)
    assert e.righting_module == "v2"
    for side in ("right", "left"):
        assert m.body_mass[m.body(f"swing_wing_{side}").id] == \
            pytest.approx(w + 0.1)
    # The channel and its observation are the crank, on the firmware model.
    assert e._wj == m.joint("swing_crank_joint").qposadr[0]
    assert e._crank is not None
    assert e.action_space.shape == (4,)
    assert e.wing_max <= m.actuator_ctrlrange[m.actuator("swing").id, 1]


def test_swing_channel_drives_the_crank_at_servo_speed():
    """Regression: the env wrote the wing command only for the MIRRORED pair,
    so a swing policy's 4th action moved nothing in training. And the crank
    must not outrun the XC330 the way the bare position actuator did."""
    e = _linkage_env(touch=False)
    e.reset(seed=1)
    peak = 0.0
    for _ in range(10):
        e.step(np.array([0, 0, 0, 1.0], np.float32))
        peak = max(peak, abs(float(e.data.qvel[e._wd])))
    assert e.data.ctrl[e._aid["wings"]] > 0.5
    assert np.degrees(e.data.qpos[e._wj]) > 30.0
    assert peak < 14.0, f"crank at {peak:.1f} rad/s; the XC330 no-load is 11.8"


def test_geared_swing_channel_is_commanded_too():
    """The same regression on the geared stand-in."""
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    cfg = _load_rl_config("config/rl/archive/rl_general_swing.yaml")
    cfg = {**cfg, "env": {**cfg["env"], "ball_prob": 0.0},
           "randomization": {**cfg["randomization"], "enabled": False}}
    e = GeneralEnv(rl_cfg=cfg, seed=0)
    e.reset(seed=1)
    e.set_difficulty(1.0)
    for _ in range(5):
        e.step(np.array([0, 0, 0, 1.0], np.float32))
    assert e.data.ctrl[e._aid["wings"]] > 0.0


def test_a_wing_on_the_floor_is_a_fall():
    """Full stroke one way at standstill throws the bike onto that wing;
    with wing_touch_fails the episode ends there, flagged as a wing touch."""
    e = _linkage_env()
    e.reset(seed=1)
    for _ in range(100):
        _o, _r, term, _t, info = e.step(np.array([0, 0, 0, 1.0], np.float32))
        if term:
            break
    assert term and info["fell"] and info["wing_touch"]
    e.reset(seed=1)
    assert not e._wing_touched


def test_policy_env_overrides_carry_the_swing_mechanism():
    """Same layout on both swing mechanisms, so the move's flags are the only
    record of which one -- and of the tip masses."""
    from types import SimpleNamespace
    from aow_sim.control.general_spec import policy_env_overrides
    pol = SimpleNamespace(obs_swing=True, act_swing=True, swing_linkage=True,
                          swing_tip_mass_kg=0.1, wing_touch_fails=True)
    o = policy_env_overrides(pol)
    assert (o["swing_linkage"], o["swing_tip_mass_kg"],
            o["wing_touch_fails"]) == (True, 0.1, True)
    old = policy_env_overrides(SimpleNamespace())
    assert (old["swing_linkage"], old["swing_tip_mass_kg"]) == (False, 0.0)


# -- trainer / replay -----------------------------------------------------

def test_eval_cmds_scale_with_v_max():
    pytest.importorskip("stable_baselines3")
    from aow_sim.train_general_rl import eval_cmds

    cmds = eval_cmds(1.2)
    assert len(cmds) >= 8
    assert max(abs(v) for v, _, _ in cmds) == pytest.approx(1.2)
    assert max(abs(d) for _, _, d in cmds) == pytest.approx(np.pi)
    # scales rather than being pinned
    assert max(abs(v) for v, _, _ in eval_cmds(0.6)) == pytest.approx(0.6)


def test_eval_grid_is_mirrored():
    """The grid must exercise both turn directions and both crab directions.
    It used to only ever turn right and crab left, so a one-handed policy
    scored flawlessly and snapshot selection could not see the asymmetry."""
    pytest.importorskip("stable_baselines3")
    from aow_sim.train_general_rl import _is_self_mirror, _mirror, _mirrored_grid

    grid = _mirrored_grid()
    assert len(grid) == len(set(grid)), "duplicate commands in the eval grid"
    for c in grid:
        if not _is_self_mirror(c):
            assert _mirror(c) in grid, f"{c} has no mirror in the grid"
    # both signs actually present, not just self-mirror rows
    assert any(d < 0 for _, _, d in grid) and any(d > 0 for _, _, d in grid)
    assert any(b < 0 for _, b, _ in grid) and any(b > 0 for _, b, _ in grid)
    # +-180 wraps to the same psi_err, so it cannot measure handedness; the
    # directional large turn does.
    assert (0.0, 0.0, 170.0) in grid and (0.0, 0.0, -170.0) in grid
    assert _is_self_mirror((0.0, 0.0, 180.0))


def test_score_penalises_an_abandoned_command():
    """Geometric mean, not arithmetic: a policy that gives up on one command
    (e.g. refuses to reverse) must not hide behind the ones it does well."""
    pytest.importorskip("stable_baselines3")
    from aow_sim.train_general_rl import _score

    uniform = {"survive_rate": 1.0, "track": 0.8, "track_geo": 0.8}
    assert _score(uniform) == pytest.approx(0.8)

    # Ten commands done well, two abandoned. The arithmetic mean barely
    # notices (0.8 -> 0.67); the geometric mean collapses (0.8 -> 0.26).
    import numpy as np
    abandoned = [0.8] * 10 + [0.0, 0.0]
    geo = lambda t: float(np.exp(np.mean(np.log(np.clip(t, 1e-3, 1.0)))))
    arith, g = float(np.mean(abandoned)), geo(abandoned)
    assert arith > 0.65, "arithmetic mean is what let this hide"
    assert g < 0.5 * arith, "geometric mean must not let it hide"
    assert _score({"survive_rate": 1.0, "track": arith, "track_geo": g}) < 0.3

    # metrics dicts written before track_geo existed still score
    assert _score({"survive_rate": 0.5, "track": 0.6}) == pytest.approx(0.3)


def test_behaviour_metrics_report_both_speed_directions():
    """A policy good at reverse but sluggish forward must be as visible as the
    reverse-refusing one -- a single 'reverse speed' number would reward
    exactly the failure mode being hunted."""
    pytest.importorskip("stable_baselines3")
    from aow_sim.train_general_rl import _behaviour_metrics

    def row(cmd, v_ach, t_head=1.0, drift=0.0, steer=0.0):
        return {"cmd": cmd, "v_ach": v_ach, "t_head_s": t_head, "drift_m": drift,
                "steer_deg": steer, "track": 0.5, "fell": False,
                "vel_err": 0.0, "head_err_deg": 0.0, "steps": 750}

    m = _behaviour_metrics([
        row((0.0, 0.0, 0), 0.0, drift=1.4, steer=12.0),   # hold station
        row((0.8, 0.0, 0), 0.2),                          # forward: sluggish
        row((-0.5, 0.0, 0), -0.5),                        # reverse: on target
        row((0.0, 0.0, 90), 0.0, t_head=2.0),             # right turn: quick
        row((0.0, 0.0, -90), 0.0, t_head=6.0),            # left turn: slow
    ])
    assert m["speed_ratio_fwd"] == pytest.approx(0.25)
    assert m["speed_ratio_rev"] == pytest.approx(1.0)
    assert m["drift_m"] == pytest.approx(1.4)
    assert m["steer_rest_deg"] == pytest.approx(12.0)
    assert m["turn_asym"] == pytest.approx((6.0 - 2.0) / 6.0, abs=1e-3)  # 3dp


def test_plot_command_branch_is_non_directional():
    """A heading command is only meaningful mod 2*pi (the policy sees
    sin/cos of the error), so a 180 deg snap is deliberately non-directional.
    The trace plot must resolve the command onto the turn the bike actually
    made instead of inventing a 360 deg tracking error."""
    from aow_sim.rollout_move import _cmd_branch

    # commanded +90 then +270; the bike satisfies the second the short way
    cmd = np.concatenate([np.full(50, np.pi / 2), np.full(50, 3 * np.pi / 2)])
    act = np.concatenate([np.full(50, np.pi / 2),
                          np.linspace(np.pi / 2, -np.pi / 2, 50)])
    out = _cmd_branch(cmd, act)
    assert out[:50] == pytest.approx(np.pi / 2)
    assert out[-1] == pytest.approx(-np.pi / 2), "should show -90, not +270"
    # one branch per held command (no mid-turn jump), and still the same
    # command modulo a whole turn
    assert np.allclose(out[50:], out[50])
    assert np.allclose(np.remainder(out - cmd, 2 * np.pi), 0.0, atol=1e-9)
    # a command already on the nearest branch is untouched
    same = _cmd_branch(np.full(10, 0.3), np.full(10, 0.25))
    assert same == pytest.approx(0.3)


@pytest.mark.policy
def test_general_move_replays():
    """THE CONFIGURED move loads and replays without NaN.

    Named for `control.general_move` and now actually reading it. It used to
    load `general_rl` by hand, so it passed whatever the config pointed at --
    including at a policy that did not exist.
    """
    from aow_sim.build_model import load_params
    from aow_sim.control.flick import MOVES_DIR, load_move
    from aow_sim.control.general_spec import obs_layout_for
    name = load_params()["control"].get("general_move", "general_rl")
    if not (MOVES_DIR / f"{name}.npz").exists():
        pytest.skip(f"control.general_move names {name}, which is not exported")
    # load_move, not load_policy_npz: the yaml carries the optional-block
    # flags, and the width is judged against the policy's own layout. The
    # 15-wide OBS_DIM skipped every pitch- or window-observing policy.
    pol = load_move(name)
    if pol.obs_dim != len(obs_layout_for(pol)):
        pytest.skip(f"moves/{name} predates the current obs spec — retrain")
    obs = np.zeros(pol.obs_dim)
    obs[:OBS_DIM] = _obs()                 # optional blocks left at zero
    act = pol.action(obs)
    assert len(act) == 3 and np.all(np.isfinite(act))


@pytest.mark.policy
def test_move_file_carries_the_lateral_envelope(tmp_path):
    """v_lat_frac rides in the move yaml so teleop clamps the crab command to
    what THIS policy trained on; files written before the field default to
    0.4, which is what every existing general_rl was trained with."""
    import yaml
    from aow_sim.control.flick import MOVES_DIR, load_move
    if not (MOVES_DIR / "general_rl.npz").exists():
        pytest.skip("run `python -m aow_sim.train_general_rl` first")

    doc = yaml.safe_load((MOVES_DIR / "general_rl.yaml").read_text())
    for frac, expect in ((None, 0.4), (0.25, 0.25)):
        d = dict(doc, policy_file=str(MOVES_DIR / "general_rl.npz"))
        d.pop("v_lat_frac", None)
        if frac is not None:
            d["v_lat_frac"] = frac
        p = tmp_path / "m.yaml"
        p.write_text(yaml.safe_dump(d))
        assert load_move("m", moves_dir=tmp_path).v_lat_frac == expect


def test_crab_command_is_perpendicular_to_heading():
    """A course_rel of +-pi/2 is a pure crab: the commanded world velocity is
    perpendicular to the commanded heading, and the heading itself is
    untouched. This is the whole basis of the teleop crab keys."""
    mujoco = pytest.importorskip("mujoco")  # noqa: F841
    from aow_sim.build_model import build_model, load_params
    from aow_sim.control import DriveController
    from aow_sim.control.flick import MOVES_DIR
    from aow_sim.control.linearize import settle_upright
    from aow_sim.run_drive import _command_ref, _fresh
    if not (MOVES_DIR / "general_rl.npz").exists():
        pytest.skip("run `python -m aow_sim.train_general_rl` first")

    params = load_params()
    model = build_model(params, variant="full")
    data = _fresh(model, settle_upright(model).qpos)
    c = DriveController(params, model)
    c.reset(model, data)
    try:
        c.engage_general(data, name="general_rl")
    except ValueError:
        pytest.skip("moves/general_rl predates the current obs spec — retrain")

    for psi, course, want in (
            (0.0, np.pi / 2, (0.0, 0.3)),        # facing +X, crab left -> +Y
            (0.0, -np.pi / 2, (0.0, -0.3)),      # ... crab right      -> -Y
            (np.pi / 2, np.pi / 2, (-0.3, 0.0)),  # facing +Y, left     -> -X
    ):
        c.set_command_polar(0.3, course, psi_cmd=psi)
        h, v = _command_ref(c, data)
        assert np.allclose(v, want, atol=1e-9), (psi, course, v)
        assert h == pytest.approx(psi)

    # Combined: teleop sends one vector as (hypot, atan2) off the heading.
    v_lon, v_lat = 0.5, 0.3
    c.set_command_polar(float(np.hypot(v_lon, v_lat)),
                        float(np.arctan2(v_lat, v_lon)), psi_cmd=0.0)
    _, v = _command_ref(c, data)
    assert np.allclose(v, (v_lon, v_lat), atol=1e-9)


# -- velocity window (windowed velocity tracking) --------------------------

def test_vel_filter_alpha_is_rate_independent():
    """The env filters at 50 Hz and drive.py at the controller rate, so alpha
    must encode a CONTINUOUS time constant. `1 - exp(-dt/tau)` does; the naive
    `dt/tau` does not, and the two paths would then disagree about what the
    policy was trained on."""
    from aow_sim.control.general_spec import vel_filter_alpha, vel_filter_step

    for hz in (50, 200, 1000):
        v = np.zeros(2)
        a = vel_filter_alpha(1.0 / hz, 1.0)
        for _ in range(hz):                    # exactly one time constant
            v = vel_filter_step(v, [1.0, 0.0], a)
        assert v[0] == pytest.approx(1 - 1 / np.e, abs=1e-4)
    # a non-positive window is EXACTLY 1.0, not approximately: that is what
    # makes the un-windowed path bit-for-bit identical
    assert vel_filter_alpha(0.02, 0.0) == 1.0
    assert vel_filter_alpha(0.02, -1.0) == 1.0


def test_base_layout_is_a_prefix_of_every_optional_layout():
    """Every positional index into the base observation stays valid whatever
    optional blocks are on. analysis/policy/mirror_equivariance.py slices FLIP_OBS on
    exactly this."""
    from aow_sim.control.general_spec import (OBS_MIRROR_PARITY, OBS_NAMES,
                                              obs_dim_for, obs_layout)
    base = _obs()
    assert base.shape == (OBS_DIM,)
    for kw, flags in ((dict(v_bar=(0.7, -0.04)), (1.0, False, False)),
                      (dict(pitch=(0.1, 0.4)), (0.0, True, False)),
                      (dict(wings=(1.2, 0.3)), (0.0, False, True)),
                      (dict(v_bar=(0.7, -0.04), pitch=(0.1, 0.4)),
                       (1.0, True, False)),
                      (dict(v_bar=(0.7, -0.04), pitch=(0.1, 0.4),
                            wings=(1.2, 0.3)), (1.0, True, True))):
        o = _obs(**kw)
        assert o.shape == (obs_dim_for(*flags),)
        assert o[:OBS_DIM] == pytest.approx(base, abs=0.0)
        assert obs_layout(*flags)[:OBS_DIM] == OBS_NAMES[:OBS_DIM]
    assert len(OBS_NAMES) == len(OBS_MIRROR_PARITY)
    # A filter is linear and time-invariant, so a filtered quantity mirrors
    # exactly like its source. Getting this wrong does not raise -- it
    # silently corrupts every handedness number.
    i = OBS_NAMES.index
    assert OBS_MIRROR_PARITY[i("v_bar_lon")] == OBS_MIRROR_PARITY[i("v_lon")]
    assert OBS_MIRROR_PARITY[i("v_bar_lat")] == OBS_MIRROR_PARITY[i("v_lat")]
    # Pitch is a SAGITTAL quantity: the mirror leaves it alone, unlike roll.
    assert OBS_MIRROR_PARITY[i("pitch")] == +1
    assert OBS_MIRROR_PARITY[i("pitch_rate")] == +1
    # Wings are +1 for a DIFFERENT reason: one actuator drives the pair
    # through an equality with mirror = -1, so left = -right and every
    # reachable wing state is symmetric. Only true while they are coupled.
    assert OBS_MIRROR_PARITY[i("wing_angle")] == +1
    assert OBS_MIRROR_PARITY[i("wing_rate")] == +1


def test_observation_width_is_ambiguous_so_layout_is_the_contract():
    """A velocity-windowed policy and a pitch-observing one are BOTH 17 wide
    with different meanings in slots 15-16. A width check would load either as
    the other and feed the net nonsense with nothing raised, so replay
    compares the layout element-wise."""
    from aow_sim.control.general_spec import obs_dim_for, obs_layout
    # THREE distinct 17-wide layouts now, which is the whole point.
    assert (obs_dim_for(1.0, False, False) == obs_dim_for(0.0, True, False)
            == obs_dim_for(0.0, False, True) == 17)
    assert len({obs_layout(1.0, False, False), obs_layout(0.0, True, False),
                obs_layout(0.0, False, True)}) == 3


def test_pitch_sign_is_nose_up():
    """extract_state negates the textbook ZYX pitch so +ve means nose up.
    Reported raw, `max(pitch)` picks the nose-DOWN tail and a 23 deg wheelie
    reads as 0.4 deg -- which is exactly what it did."""
    mujoco = pytest.importorskip("mujoco")
    from aow_sim.control.balance import extract_state

    class _D:
        qpos = np.zeros(7)
        qvel = np.zeros(6)
    d = _D()
    d.qpos = np.zeros(7)
    ang = np.deg2rad(20.0)                    # nose up by 20 deg
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.array([0.0, -1.0, 0.0]), ang)
    d.qpos[3:7] = q
    d.qvel = np.zeros(6)
    d.qvel[4] = -1.0                          # nose rising
    s = extract_state(d, np.zeros(2))
    assert np.degrees(s.pitch) == pytest.approx(20.0, abs=0.5)
    assert s.pitch_rate > 0


def test_vel_window_zero_reproduces_the_instantaneous_reward():
    """The back-compat contract: a config without the field, or with 0.0, is
    the pre-window env exactly -- same width, same reward argument."""
    env = _env(vel_window_s=0.0)
    assert env.obs_dim == OBS_DIM
    obs, _ = env.reset(seed=1)
    rng = np.random.default_rng(0)
    for _ in range(40):
        obs, _r, term, trunc, info = env.step(rng.uniform(-1, 1, 3))
        # v_bar IS v, so the windowed and instantaneous errors coincide
        assert info["vel_err_win"] == pytest.approx(info["vel_err"], abs=0.0)
        if term or trunc:
            break


def test_windowed_reward_admits_an_oscillating_gait():
    """THE point of the whole change.

    A wriggle produces net lateral motion by oscillating fore/aft, so its
    instantaneous speed is much larger than the commanded speed. Scored
    instant by instant it loses to standing still; scored on its time average
    it does not. Pure arithmetic on the filter so it cannot go flaky."""
    from aow_sim.control.general_spec import vel_filter_alpha, vel_filter_step

    dt, sigma, cmd_lat = 0.02, 0.35, 0.144
    t = np.arange(0, 8.0, dt)
    # net lateral drift at exactly the commanded speed, carried by a 2 Hz
    # fore/aft oscillation of +-0.45 m/s
    v = np.stack([0.45 * np.sin(2 * np.pi * 2.0 * t),
                  np.full_like(t, cmd_lat)], axis=1)

    def mean_r(window):
        a = vel_filter_alpha(dt, window)
        vb = v[0].copy()
        out = []
        for k in range(len(t)):
            vb = vel_filter_step(vb, v[k], a)
            e2 = (0.0 - vb[0]) ** 2 + (cmd_lat - vb[1]) ** 2
            out.append(np.exp(-e2 / sigma ** 2))
        return float(np.mean(out[len(t) // 2:]))       # after the flush

    idle = np.exp(-(cmd_lat ** 2) / sigma ** 2)        # ignore the command
    assert mean_r(0.0) < idle, "instantaneous reward should punish the gait"
    assert mean_r(1.0) > idle, "windowed reward should admit it"
    assert mean_r(1.0) > 0.9


def test_velocity_filter_survives_a_command_resample():
    """The filter is a property of the bike's motion, not of the command.
    Resetting it on resample would be a hidden state jump the policy cannot
    see, and hardware has no resample event to match."""
    env = _env(vel_window_s=1.0, resample_s=[0.06, 0.08])
    env.reset(seed=3)
    env.set_difficulty(1.0)
    prev_cmd = env._v_cmd_w.copy()
    jumped = False
    for _ in range(env.max_steps):
        before = env._v_bar_w.copy()
        _o, _r, term, trunc, _i = env.step(np.zeros(3))
        if not np.allclose(env._v_cmd_w, prev_cmd):
            jumped = True
            # one filter tick of movement, not a reset to zero or to v
            assert np.linalg.norm(env._v_bar_w - before) < 0.05
            prev_cmd = env._v_cmd_w.copy()
        if term or trunc:
            break
    assert jumped, "command never resampled"


def test_shipped_general_policy_matches_its_declared_width():
    """Fails rather than skips. Every other general-policy test skips on an
    obs-dim mismatch, so after a spec change the whole suite would go green by
    absence -- this is the one that goes red instead."""
    from aow_sim.control.flick import MOVES_ARCHIVE, MOVES_DIR, load_move
    from aow_sim.control.general_spec import obs_layout_for
    names = sorted(p.stem for d in (MOVES_DIR, MOVES_ARCHIVE)
                   for p in d.glob("general_*.yaml"))
    if not names:
        pytest.skip("no general policies exported yet")
    for name in names:
        pol = load_move(name)
        want = obs_layout_for(pol)
        assert pol.obs_dim == len(want), (
            f"moves/{name}: obs_dim {pol.obs_dim} but its declared flags "
            f"imply {len(want)}: {want}")
        declared = tuple(getattr(pol, "obs_layout", ()) or ())
        assert not declared or declared == want, (
            f"moves/{name}: declared layout disagrees with its own flags")


def test_policy_env_overrides_carries_the_ahrs():
    """The AHRS is part of the env a policy must be rebuilt in, and nothing
    about the OBSERVATION says so.

    `ahrs_level` corrupts roll, roll_rate and yaw_rate IN PLACE -- entries 0,
    1 and 2 -- so the width is identical with and without it and `obs_layout`,
    the contract the rest of this file leans on, cannot see the difference.
    That is the same hole `obs_zero_lat` and `obs_odometry` are carried for,
    and it went unplugged for the AHRS until 2026-09-11: every analysis script
    that built an env through `analysis/policy/rsa_policies.env_for` without patching
    its own config evaluated `general_rl_odo_ahrs` on MuJoCo attitude.

    A policy that declares nothing must come back "none", or every export
    predating the field would start being scored against an error model it
    never trained on -- the mirror image of the bug, and just as wrong.
    """
    from aow_sim.control.general_spec import policy_env_overrides
    from aow_sim.sim_ahrs import TAU_ORIENT_S

    class P:
        pass

    bare = policy_env_overrides(P())
    assert bare["ahrs_level"] == "none"
    assert bare["ahrs_tau_s"] == TAU_ORIENT_S
    assert bare["ahrs_channels"] == "both"

    p = P()
    p.ahrs_level, p.ahrs_tau_s, p.ahrs_channels = "tm151", 2.0, "orient"
    over = policy_env_overrides(p)
    assert over["ahrs_level"] == "tm151"
    assert over["ahrs_tau_s"] == 2.0
    assert over["ahrs_channels"] == "orient"


def test_an_ahrs_move_declares_it_and_rebuilds_an_env_that_has_it():
    """END TO END, on the files actually on disk: yaml -> load_move ->
    policy_env_overrides -> GeneralEnv._ahrs.

    The unit test above pins the overlay; this pins the thing that was
    actually broken, which is that the yaml never carried the field at all.
    `general_rl_odo_ahrs` is NAMED for the AHRS, trained with it, and was
    being evaluated without it -- `env._ahrs` came back None and nothing
    raised, because the observation was the right shape the whole time.

    Asserted over EVERY move that declares a level rather than one exemplar:
    the 21 backfilled here were recovered by matching each move's recorded env
    fields against its training config, and a single-exemplar test would not
    notice a future export dropping the field again.
    """
    pytest.importorskip("gymnasium")
    from aow_sim.control.flick import MOVES_ARCHIVE, MOVES_DIR, load_move
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.control.general_spec import policy_env_overrides

    import yaml
    names = sorted(p.stem for d in (MOVES_DIR, MOVES_ARCHIVE)
                   for p in d.glob("*.yaml")
                   if str(yaml.safe_load(p.read_text()).get("ahrs_level",
                                                            "none")) != "none")
    if not names:
        pytest.skip("no AHRS-trained policy exported yet")

    cfg = _load_rl_config()
    # The base config names NO ahrs, which is the point: if the level only
    # ever arrived from the cfg this test would pass on a policy that declares
    # nothing, and prove nothing.
    assert cfg["env"].get("ahrs_level", "none") == "none"

    for name in names:
        pol = load_move(name)
        over = policy_env_overrides(pol)
        assert over["ahrs_level"] != "none", f"moves/{name}: lost its level"

    # Building one model is seconds; one exemplar is enough to pin the wiring
    # since the loop above pins the declaration for all of them.
    pol = load_move("general_rl_odo_ahrs")
    env = GeneralEnv(rl_cfg={**cfg, "env": {**cfg["env"], "ball_prob": 0.0,
                                            **policy_env_overrides(pol)}},
                     seed=0)
    assert env._ahrs is not None, "an AHRS policy rebuilt without its AHRS"
    assert env._ahrs.level == "tm151"
    # 2.0, not sim_ahrs.TAU_ORIENT_S: this policy pinned the old GUESS, and
    # the export has to carry the number rather than inherit today's constant.
    assert env._ahrs.tau_orient_s == 2.0


def test_the_policys_ahrs_wins_over_the_config():
    """PRECEDENCE, pinned because the wrong answer is silent both ways.

    `policy_env_overrides` is applied as an overlay ON TOP OF `cfg["env"]`, so
    a caller cannot select a sensor mode by patching the config -- an
    AHRS-trained policy overrides it straight back. Six callers used to do
    exactly that (chatter.py, per_command.py, ahrs_tau.py, eval_video.py,
    reverse_flip.py and tests/test_sensor_modes.py); all of them now set the
    field ON THE POLICY, which is the route `--encoder` has always taken.

    If this ever inverts, `analysis/sensing/ahrs_tau.py` is the script that breaks
    worst and least visibly: it sweeps tau, and a policy-loses rule would pin
    every cell to the policy's training tau and print a flat table as a
    finding.
    """
    from aow_sim.control.general_spec import policy_env_overrides

    class P:
        pass

    p = P()
    p.ahrs_level, p.ahrs_tau_s, p.ahrs_channels = "tm151", 0.19, "both"
    env_cfg = {"ahrs_level": "tm171", "ahrs_tau_s": 5.0,
               "ahrs_channels": "gyro"}
    merged = {**env_cfg, **policy_env_overrides(p)}
    assert merged["ahrs_level"] == "tm151"
    assert merged["ahrs_tau_s"] == 0.19
    assert merged["ahrs_channels"] == "both"

    # ...and the way a caller forces a mode is to set it on the policy.
    p.ahrs_level, p.ahrs_tau_s = "tm171", 5.0
    assert {**env_cfg, **policy_env_overrides(p)}["ahrs_level"] == "tm171"


def test_wing_channel_is_optional_and_appended():
    """ACT_DIM stays the SHARED move contract at 3; the wing channel is a
    general-policy-only fourth entry. scale_action's return arity follows its
    input arity, so every move policy still unpacks three."""
    from aow_sim.control.general_spec import ACT_DIM, act_dim_for
    from aow_sim.control.flick_spec import ActionBounds, scale_action

    assert ACT_DIM == 3
    assert act_dim_for(False) == 3 and act_dim_for(True) == 4
    b = ActionBounds(8.0, 1.4, 40.0)
    assert b.wing_rate_max == 0.0            # defaulted: moves are unchanged
    assert len(scale_action([0.5, 0.5], b)) == 3
    assert len(scale_action([1.0, -1.0, 0.5], b)) == 3
    bw = ActionBounds(8.0, 1.4, 40.0, 4.0)
    assert scale_action([1.0, -1.0, 0.5, 0.25], bw) == pytest.approx(
        (8.0, -1.4, 20.0, 1.0))
    # a bounds list written before the wing channel existed still loads
    assert ActionBounds.from_list([8.0, 1.4, 40.0]).wing_rate_max == 0.0
    assert ActionBounds.from_list([8.0, 1.4, 40.0, 4.0]).wing_rate_max == 4.0


def test_wing_command_is_clipped_to_the_no_lift_cap():
    """Past ~96 deg the deployed foot goes under the floor and jacks the bike
    off its wheels. The integrator must clamp at the cap and never below 0."""
    env = _env(obs_wings=True, act_wings=True, wing_max_deg=90.0,
               action_bounds=dict(steer_rate_max=8.0, hub_max=1.4,
                                  diff_max=40.0, wing_rate_max=4.0))
    assert env.action_space.shape == (4,)
    env.reset(seed=1)
    a = np.zeros(4)
    a[3] = 1.0                                # drive it hard open
    for _ in range(80):
        _o, _r, term, trunc, info = env.step(a)
        assert info["wing_deg"] <= 90.0 + 1e-6
        if term or trunc:
            break
    assert info["wing_deg"] == pytest.approx(90.0, abs=1e-6)
    a[3] = -1.0                               # ...and hard shut
    for _ in range(80):
        _o, _r, term, trunc, info = env.step(a)
        assert info["wing_deg"] >= -1e-9
        if term or trunc:
            break


def test_wings_off_flies_the_righting_module_held_at_stow():
    """Without the wing flags the policy still has 3 channels and the base
    observation -- but since 2026-10-09 the bike CARRIES its righting module
    (V2), its crank held at stow by the firmware model. `righting_module:
    none` is the wingless bike every earlier export trained on. Without the
    wheel play: with it the unpowered bike tips within the 25 steps (falls
    at 0.46 s, 2026-10-31) and the module swings with it."""
    env = _env(wheel_play=False)
    assert env.obs_dim == OBS_DIM and env.action_space.shape == (3,)
    # 3 commands + the crank; the detailed drivetrain appends two more.
    from aow_sim import drivetrain_model as dm
    assert not env.wings and not env.swing
    assert env.righting_module == "v2" and env._crank is not None
    assert env.model.nu == 4 + 2 * dm.enabled(env.p, "servo")
    env.reset(seed=0)
    for _ in range(25):
        env.step(np.zeros(3, np.float32))
    crank = env.model.joint("swing_crank_joint").qposadr[0]
    assert abs(np.degrees(env.data.qpos[crank])) < 1.0, "held at stow"

    bare = _env(righting_module="none")
    assert bare.model.nu == 3 + 2 * dm.enabled(bare.p, "servo")
    assert all("wing" not in bare.model.joint(i).name
               for i in range(bare.model.njnt))


def test_righting_rigid_carries_the_module_with_no_servo_to_run():
    """`righting_rigid: true`: the module welded at stow (build_model
    righting_rigid) -- no crank, so no crank servo and no `swing` actuator;
    the env steps, and a policy that wants to DRIVE the crank is refused."""
    from aow_sim import drivetrain_model as dm
    env = _env(righting_rigid=True, wheel_play=False)   # the play tips it in 25 steps
    assert env.righting_module == "v2" and env._crank is None
    assert env.model.nu == 3 + 2 * dm.enabled(env.p, "servo")
    assert all("swing" not in env.model.joint(i).name
               for i in range(env.model.njnt))
    assert env.model.body("swing_wing_right").id > 0, "the bodies stay"
    env.reset(seed=0)
    for _ in range(25):
        _o, _r, term, _t, _i = env.step(np.zeros(3, np.float32))
        assert not term
    with pytest.raises(ValueError, match="righting_rigid"):
        _env(righting_rigid=True, righting_module="none")
    with pytest.raises(ValueError, match="righting_rigid"):
        _env(righting_rigid=True, swing_linkage=True, obs_swing=True,
             act_swing=True)


def test_a_rigid_trained_policy_replays_rigid():
    """The export records `righting_rigid` and the replay overlay rebuilds
    it; a policy exported before the field replays jointed."""
    from types import SimpleNamespace
    from aow_sim.control.general_spec import policy_env_overrides
    assert policy_env_overrides(SimpleNamespace(righting_rigid=True))[
        "righting_rigid"] is True
    assert policy_env_overrides(SimpleNamespace())["righting_rigid"] is False


def test_drift_is_decomposed_in_the_commanded_heading_frame():
    """`drift_m` is a hypot, so it cannot say WHICH failure the drift is.

    Backing out from under itself and sliding sideways are different problems
    with different fixes and identical `drift_m`. The decomposition is in the
    COMMANDED-heading frame (+lon along the command, +lat to its left), which
    is fixed for the episode -- `s.e_lon`/`s.e_lat` are in the live bike-yaw
    frame and rotate with the thing being measured.
    """
    from aow_sim.train_general_rl import _behaviour_metrics

    def hold_row(lon, lat):
        return {"cmd": (0.0, 0.0, 0), "v_ach": 0.0, "t_head_s": 1.0,
                "drift_m": float(np.hypot(lon, lat)), "drift_lon": lon,
                "drift_lat": lat, "steer_deg": 0.0, "track": 0.5,
                "fell": False, "vel_err": 0.0, "head_err_deg": 0.0,
                "steps": 750}

    back = _behaviour_metrics([hold_row(-0.9, 0.0)])
    side = _behaviour_metrics([hold_row(0.0, 0.9)])
    # Identical under the old metric...
    assert back["drift_m"] == pytest.approx(side["drift_m"])
    # ...and distinguishable under the new one.
    assert back["drift_lon"] == pytest.approx(-0.9)
    assert back["drift_bearing_deg"] == pytest.approx(180.0)
    assert side["drift_lat"] == pytest.approx(0.9)
    assert side["drift_bearing_deg"] == pytest.approx(90.0)


def test_drift_decomposition_tolerates_rows_without_it():
    """`_behaviour_metrics` is pure and callers hand it minimal row dicts."""
    from aow_sim.train_general_rl import _behaviour_metrics
    m = _behaviour_metrics([{"cmd": (0.0, 0.0, 0), "v_ach": 0.0,
                             "t_head_s": 1.0, "drift_m": 0.4, "steer_deg": 0.0,
                             "track": 0.5, "fell": False, "vel_err": 0.0,
                             "head_err_deg": 0.0, "steps": 750}])
    assert m["drift_m"] == pytest.approx(0.4)
    assert m["drift_lon"] == 0.0 and m["drift_lat"] == 0.0


def test_speed_ratio_ignores_commands_that_require_a_turn():
    """Drive direction is only measurable where no turn is commanded.

    A command is a world velocity plus a heading, so the velocity half is
    satisfied body-forward (yaw = psi_cmd) OR body-backward (yaw = psi_cmd +
    180). `general_rl_cmd_curriculum2` on (0.804, 0, -90) turned LEFT +87 deg
    and reversed, landing within 3 deg of the commanded direction -- a heading
    failure the old selector scored as -1.009, i.e. as a refusal to drive
    forward. Six positive rows and three such rows cancelled to +0.027.
    """
    from aow_sim.train_general_rl import _behaviour_metrics

    def row(cmd, v_ach):
        return {"cmd": cmd, "v_ach": v_ach, "t_head_s": 1.0, "drift_m": 0.0,
                "steer_deg": 0.0, "track": 0.5, "fell": False,
                "vel_err": 0.0, "head_err_deg": 0.0, "steps": 750}

    m = _behaviour_metrics([
        row((0.0, 0.0, 0), 0.0),
        row((0.8, 0.0, 0), 0.8),      # straight forward, on target
        row((0.8, 0.0, -90), -0.8),   # turned the wrong way and reversed
        row((-0.5, 0.0, 0), -0.5),    # straight reverse, on target
        row((-0.5, 0.0, 90), 0.5),    # ditto, on the reverse side
    ])
    assert m["speed_ratio_fwd"] == pytest.approx(1.0), "the -90 row must not count"
    assert m["speed_ratio_rev"] == pytest.approx(1.0), "nor the +90 one"


def test_the_eval_env_has_no_ball():
    """`ball_prob` is training DR and was leaking into the eval, scoring five
    of twenty commands against an obstacle the metrics never mention."""
    pytest.importorskip("gymnasium")
    from aow_sim.build_model import load_params
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.train_general_rl import _eval_cfg
    cfg = _load_rl_config("config/rl/archive/rl_general_cmd_curriculum2.yaml")
    assert cfg["env"]["ball_prob"] > 0.0, "the fixture wants a ball to remove"
    env = GeneralEnv(load_params(), rl_cfg=_eval_cfg(cfg), seed=0)
    assert env.ball_prob == 0.0 and env.hockey is False
