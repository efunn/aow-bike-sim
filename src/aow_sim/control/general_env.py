"""Gymnasium environment for the GENERAL command-conditioned policy
(training only).

One always-on controller tracking a live (velocity vector, heading) command —
see general_spec for the observation contract and why the command is a vector
rather than (course, speed). Three structural differences from the move envs,
all forced by "always-on":

  * The command is RESAMPLED MID-EPISODE as a step change (no ramp), every
    U(resample_s) seconds, because that is what a real operator does: stop,
    reverse, snap to a new heading. The policy must recover from a
    discontinuous setpoint, not track a smooth reference.
  * Episodes terminate ONLY on a fall. There is no "success" to stop at.
  * Reward is bounded-positive tracking plus an alive bonus, not the moves'
    penalty-dominated form. Over a 15 s episode a penalty-only reward makes
    falling early strictly rational; exp(-err^2) tracking plus w_alive
    removes that incentive while staying bounded.

Difficulty is a single scalar `_diff` in [0, 1] scaling the command sampling
ranges (speed, lateral fraction, heading step). It advances when the running
tracking score clears a threshold — the repo's first curriculum.

Optional hockey scene: on a fraction of episodes a ball is parked nearby with
NO ball-specific reward, purely so the policy is robust to striking one. The
shot itself is whatever command sequence a higher level issues.
"""

from __future__ import annotations

import itertools

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from .. import drivetrain_model, gearbox_friction
from ..build_model import (SWING_LINKAGE_CFG, build_model, load_params,
                           reset_actuator_state)
from .balance import extract_state, mix
from .general_spec import (ACT_DIM, ActionBounds, act_dim_for, build_obs,
                           command_to_body, crank_goal, crank_side, detent_angle,
                           obs_dim_for, obs_layout,
                           righting_module_for, style_active,
                           wheel_err, wheel_world_heading,
                           rotate_to_body, scale_action, vel_filter_alpha,
                           vel_filter_step, wrap_pi)
from .down_starts import drop_pool
from .linearize import design_crawl_fallback, settle_upright
from .steer import advance_target
from .randomize import DomainRandomizer
from ..sim_ahrs import rpy_from_quat

_PARKED = np.array([100.0, 100.0])   # off-scene ball position (as ball_env)


def _load_rl_config(path=None) -> dict:
    import yaml
    from pathlib import Path
    p = path or Path(__file__).resolve().parents[3] / "config" / "rl" / "rl_general.yaml"
    with open(p) as f:
        return yaml.safe_load(f)


def _log_uniform(rng, rng_range):
    """A draw from [lo, hi] uniform in the LOG, or None if there is no range.

    None in, None out, and the caller passes that straight through to
    `SimAhrs.set_error_params`, which leaves the parameter alone -- so an
    absent config key consumes no random numbers and every run predating this
    reproduces bit for bit.
    """
    if not rng_range:
        return None
    lo, hi = (float(x) for x in rng_range)
    if not (lo > 0.0 and hi >= lo):
        raise ValueError(f"log-uniform range must be 0 < lo <= hi, got "
                         f"[{lo}, {hi}]")
    return float(np.exp(rng.uniform(np.log(lo), np.log(hi))))


def _per_channel(value, act_dim: int, name: str) -> np.ndarray:
    """A reward weight that may be one number or one number per action channel.

    A scalar broadcasts, so every config written before this existed keeps its
    exact reward -- and setting a per-channel list to a single repeated value
    reproduces the scalar bit for bit. The list form exists because the three
    channels are not interchangeable: under a UNIFORM w_smooth of 0.05 the
    steer and hub channels came off their bounds (mean squared step change
    1.52 -> 0.41 and 0.51 -> 0.18) while `diff` did not move at all
    (1.27 -> 1.23), which is the evidence that the differential is doing
    balance work the other two are not. Pricing it separately is the only way
    to ask how much of that chatter is load-bearing.

    A wrong-length list is an error rather than a silent broadcast: a 2-list
    against 3 channels would quietly leave `diff` unpriced, which is exactly
    the experiment being run and must not happen by accident.
    """
    a = np.atleast_1d(np.asarray(value, float))
    if a.size == 1:
        return np.full(act_dim, float(a[0]))
    if a.size < act_dim:
        raise ValueError(f"{name} has {a.size} entries for {act_dim} action "
                         f"channels; give one value or one per channel")
    return a[:act_dim].copy()


class GeneralEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, params=None, rl_cfg=None, seed=None):
        super().__init__()
        self.p = params or load_params()
        self.cfg = rl_cfg or _load_rl_config()
        env = self.cfg["env"]
        # The detailed drivetrain, when the config (or a policy's own export,
        # through policy_env_overrides) asks for it. Params that already carry
        # one win -- see drivetrain_model.from_env_config.
        self.p = drivetrain_model.from_env_config(self.p, env)
        self.hockey = bool(env.get("ball_prob", 0.0) > 0.0)
        # Wings are GATED. Building them is not a small addition: it pulls in
        # the righting shell, adds ~143 g to a ~1016 g bike, raises the CoM
        # ~1.9 mm, and flips the chassis lumps to COLLIDABLE -- a materially
        # different robot, whose numbers never compare to the wingless arms.
        # Off by default so every existing policy and comparison is untouched.
        self.obs_wings = bool(env.get("obs_wings", False))
        self.act_wings = bool(env.get("act_wings", False))
        self.wings = self.obs_wings or self.act_wings
        # The co-rotating pair (build_model _add_swing_wings). An ALTERNATIVE
        # to `wings`, never an addition -- build_spec refuses both, and so does
        # this, loudly, because a config with both set silently builds only one
        # and the run answers nothing about either.
        self.obs_swing = bool(env.get("obs_swing", False))
        self.act_swing = bool(env.get("act_swing", False))
        self.swing = self.obs_swing or self.act_swing
        if self.wings and self.swing:
            raise ValueError("obs/act_wings and obs/act_swing are alternative "
                             "mechanisms -- set one, not both")
        # THE RIGHTING MODULE on the bike (2026-10-09): `righting_module`
        #   v2    the bike's own -- the diamond four-bar with its blades
        #         (bike_params righting.module). THE DEFAULT: every config
        #         flies it, its crank held at stow unless the policy drives it.
        #   v1    the earlier four-bar (swing_linkage_smaller.yaml, flat
        #         panels), what general_rl_nodiff_2 trained on.
        #   none  the wingless bike every export before 2026-10-09 trained on.
        # A config that predates the key and sets `swing_linkage` meant V1.
        # `wings` / geared `swing` replace the module entirely, as before.
        # `swing_linkage` puts the swing CHANNEL on the module's crank (what
        # the servo commands and its encoder reads) instead of the geared
        # stand-in; it needs v1 or v2. Optional point masses at the wing tips.
        self.swing_linkage = bool(env.get("swing_linkage", False))
        self.righting_module = righting_module_for(env)
        self.swing_tip_mass = float(env.get("swing_tip_mass_kg", 0.0))
        if self.swing_linkage and not self.swing:
            raise ValueError("swing_linkage needs obs_swing/act_swing")
        if self.swing_linkage and self.righting_module == "none":
            raise ValueError("swing_linkage drives the righting module's crank: "
                             "righting_module v1 or v2")
        if self.swing_tip_mass and self.righting_module == "none":
            raise ValueError("swing_tip_mass_kg goes on the righting module's "
                             "wings: righting_module v1 or v2")
        # `righting_rigid`: the module's mass and inertia, welded at stow, with
        # no floor contact -- no joints, no crank servo (build_model
        # righting_rigid). For
        # a policy that does not drive it: the jointed module costs ~1.27x per
        # mj_step and ~1.3x per env step (M4, 2026-10-13). Applies to whichever
        # module `righting_module` picks.
        self.righting_rigid = bool(env.get("righting_rigid", False))
        if self.righting_rigid and self.righting_module == "none":
            raise ValueError("righting_rigid welds the righting module: "
                             "righting_module v1 or v2")
        if self.righting_rigid and self.swing_linkage:
            raise ValueError("righting_rigid has no crank to drive: it "
                             "excludes swing_linkage")
        # The module's crank is THERE, driven or not -- unless welded.
        self.four_bar = self.righting_module != "none"
        # A wing touching the floor ENDS the episode as a fall: the wings are
        # there for their inertia, and standing on one is a kickstand.
        self.wing_touch_fails = bool(env.get("wing_touch_fails", False))
        # THE CRANK AS A GOAL (`crank:`), and EPISODES THAT GO ON THROUGH A
        # FALL (`fall_continues`), 2026-12-07: one policy that rides and gets
        # up (docs/plans/wings-in-the-policy.md). Both off by default, and
        # every line they add is then a no-op.
        #   crank           general_spec.crank_goal's block, plus `current`
        #                   (Goal Current) and `overload` (the XC330's trip
        #                   law, righting_env): a trip ENDS the episode, as it
        #                   ends the crank on the bike until a reboot.
        #   fall_continues  past fall_roll_deg the bike is DOWN, charged
        #                   penalty_fall once, until it is up again (`up_deg`
        #                   and `up_rate` for `up_hold_s`). What it earns is scaled by how upright
        #                   it is (reward.upright_fade_deg).
        #   start_down      a share `p` of episodes start mid-fall, lying, propped or
        #                   partway up a lift
        #                   (down_starts.drop_pool).
        #
        # `randomization.crank_offset_deg` (2026-12-07): WHERE A BLADE TOUCHES
        # IS NOT WHERE THE SERVO SAYS. Per episode and per blade, the servo
        # reads the crank that many degrees off, and its goals are in the same
        # shifted frame (`_crank_off_at`). general_rl_rules stands close to the
        # top: in the sim its slapping goes from 6 deg/s of crank with the
        # blades 4 deg further in than they read to 117 with them 4 further out
        # (the bike: 110; analysis/policy/blade_slap.py).
        self._crank_off = np.zeros(2)      # (left, right) [rad], servo - crank
        self.crank_cfg = env.get("crank")
        if self.crank_cfg and not (self.swing_linkage and self.act_swing):
            raise ValueError("crank: needs swing_linkage and act_swing")
        self.fall_continues = bool(env.get("fall_continues", False))
        self.start_down = env.get("start_down")
        if self.fall_continues and self.wing_touch_fails:
            raise ValueError("fall_continues and wing_touch_fails disagree: "
                             "one ends the episode where the other goes on")
        if (self.fall_continues or self.start_down) and self.righting_rigid:
            raise ValueError("fall_continues / start_down need the live "
                             "righting module: righting_rigid false")
        if self.start_down and not (self.fall_continues and self.crank_cfg):
            raise ValueError("start_down needs fall_continues (the episode "
                             "would end on its first step) and crank (the "
                             "only way up)")
        if self.wing_touch_fails and self.righting_rigid:
            raise ValueError("wing_touch_fails needs the wings' floor contact, "
                             "which righting_rigid switches off")
        geared = self.wings or (self.swing and not self.swing_linkage)
        self.model = build_model(
            self.p, variant="full", hockey=self.hockey,
            righting=geared, wings=self.wings,
            swing=self.swing and not self.swing_linkage,
            swing_linkage=self.four_bar,
            swing_linkage_cfg=(SWING_LINKAGE_CFG if self.righting_module == "v1"
                               else None),
            swing_tip_mass=self.swing_tip_mass,
            righting_rigid=self.righting_rigid)
        # The opt-in detailed drivetrain (drivetrain_model.py), present only
        # when the params carry the overlay. None otherwise, and every line
        # below that reads it is then a no-op -- the default env is unchanged.
        self._drive = drivetrain_model.DrivetrainSim.attach(self.model, self.p)
        # The XC330s' measured gearbox friction (steer, and the swing crank
        # when present), load-proportional: re-limited before every substep.
        self._gearbox = gearbox_friction.attach_native(self.model, self.p)
        # Settled BEFORE the crank servo attaches: it zeroes the native
        # actuator, and settle_upright steps without our pre_step.
        self._eq = settle_upright(self.model).qpos.copy()
        # The four-bar's crank on its FIRMWARE model (current-based position,
        # back-EMF inside the loop), as teleop flies it. The bare position
        # actuator spins the crank at 23-32 rad/s against the XC330's 11.8
        # no-load (measured 2026-10-09, 0 and 100 g tips), and the wings'
        # SPEED is the thing this mechanism is being asked about. The model
        # carries its own gearbox friction, so the native one comes off.
        self._crank = None
        if self.four_bar and not self.righting_rigid:
            from ..righting_servo import CurrentBasedPositionServo
            self._crank = CurrentBasedPositionServo.attach(
                self.model, self.p, torque_nm=float(
                    self.model.actuator_forcerange[
                        self.model.actuator("swing").id, 1]),
                at_output=True)
            self._gearbox = [g for g in (
                gearbox_friction.attach_steer(self.model, self.p),) if g]
        self.data = mujoco.MjData(self.model)
        # Crawl-balance fallback gain from the ball-free model, as ball_env.
        # Designed on the IDEAL drivetrain: the detailed one replaces the
        # native drive actuation with a Python loop that linearize cannot see.
        _ideal = drivetrain_model.base_params(self.p)
        # The crawl fallback alone: exactly what DriveController(...)._K0 is, without
        # the balance LQR and full gain schedule it would design and discard
        # (~1.5 s per env; bit-identical K0 and rollouts, checked 2026-09-29).
        self._K0 = design_crawl_fallback(
            _ideal, build_model(_ideal, variant="full"))

        self.full = env["action_space"] == "full"
        self.bounds = ActionBounds(**env["action_bounds"])
        self.ctrl_dt = 1.0 / env["control_rate_hz"]
        self.substeps = max(1, round(self.ctrl_dt / self.model.opt.timestep))
        self.max_steps = int(env["max_episode_s"] / self.ctrl_dt)
        self.v_max = float(env["v_max"])
        self.v_lat_frac = float(env["v_lat_frac"])
        self.p_v_zero = float(env["p_v_zero"])
        # Optional, defaulting OFF so every config written before it keeps
        # describing the run it trained. See `_sample_command`: `p_v_zero`
        # alone cannot produce the eval grid's `hold` command.
        self.p_cmd_hold = float(env.get("p_cmd_hold", 0.0))
        # THE FAMILY SAMPLER, opt-in. Absent, `_sample_command` takes the
        # legacy path bit for bit, so every config written before this one
        # still describes the run it trained. See `_family_weights`.
        fam = env.get("cmd_families")
        self.families = None if fam is None else {
            "hold_min": float(fam["hold_min"]),
            # 1.0 -- a pure-hold difficulty 0 -- is arm 1's behaviour, kept as
            # the default so that config still describes the run it trained.
            "hold_max": float(fam.get("hold_max", 1.0)),
            "hold_decay": float(fam["hold_decay"]),
            **{k: (float(fam[k]["onset"]), float(fam[k]["full"]),
                   float(fam[k]["weight"]))
               for k in ("turn_in_place", "straight", "moving_turn", "crab")
               if k in fam},
        }
        # `crab` (2026-12-08), optional: sideways and nothing else, cmd_v_lo to
        # `v_max` of its own [m/s]. Scripted on a blade the bike does 0.33-0.45.
        self.crab_v = float((fam or {}).get("crab", {}).get("v_max", 0.0))
        # The eval grid from standing on a blade, left and right in turn, where
        # this bike's commands start, and not from upright (eval_general).
        # general_rl_rate lost the standing 180 between 5M and 10M steps and the
        # upright grid, which picks the snapshot, did not see it.
        self.eval_on_blade = bool(env.get("eval_on_blade", False))
        self.v_lo = float(env.get("cmd_v_lo", 0.1))
        self.step_lo = np.deg2rad(float(env.get("cmd_step_lo_deg", 10.0)))
        self.v_exponent = float(env.get("cmd_v_exponent", 1.0))
        self.step_exponent = float(env.get("cmd_step_exponent", 1.0))
        self.resample_s = tuple(env["resample_s"])
        self.ball_prob = float(env.get("ball_prob", 0.0))
        self.ball_radius = float(env.get("ball_place_radius", 0.5))
        # FLOOR TILT, per episode (docs/plans/wishlist.md, "ramps"). OFF by
        # default (0): no draw is made, so the rng stream -- and every run
        # before this existed -- is unchanged. Tilt uniform in [0, max] (x the
        # difficulty when `floor_tilt_curriculum`), downhill bearing uniform.
        # The FLOOR geom turns, not gravity, so world Z stays vertical and the
        # AHRS reads the standing roll a real cross-slope gives (see
        # build_model's floor block); the bike spawns rotated onto the plane.
        self.tilt_max = np.deg2rad(float(env.get("floor_tilt_max_deg", 0.0)))
        self.tilt_cur = bool(env.get("floor_tilt_curriculum", True))
        self.floor_tilt_deg = 0.0
        self._floor_g = self.model.geom("floor").id
        if self.tilt_max > 0:
            # The level floor compiles with geom_sameframe = 1 ("its frame IS
            # its body's"), and MuJoCo then poses it from the BODY and ignores
            # geom_quat entirely: measured, a turned geom_quat left the
            # floor's xmat level through mj_forward and mj_step, and the bike
            # spawned 28.9 mm into it at 9.7 deg. Clearing the flag makes
            # mj_kinematics use geom_quat. (MJWarp differs: it never re-poses
            # world-body geoms after make_data at all.)
            self.model.geom_sameframe[self._floor_g] = 0
        self.rw = self.cfg["reward"]
        self.rand = self.cfg["randomization"]
        if self.rand.get("crank_offset_deg") and not self.crank_cfg:
            raise ValueError("crank_offset_deg needs the crank: block")
        self._rand = DomainRandomizer(self.model, self.rand)
        self.fall = np.deg2rad(self.rw["fall_roll_deg"])
        if self.fall_continues:
            self.fade = tuple(np.deg2rad(x) for x in self.rw["upright_fade_deg"])
            self.clear = np.deg2rad(self.crank_cfg["clear_deg"]) if self.crank_cfg else 0.0
            self.up_roll = np.deg2rad(float(env.get("up_deg", 15.0)))
            self.up_rate = float(env.get("up_rate", 0.5))
            self.up_hold = max(1, round(float(env.get("up_hold_s", 0.3)) / self.ctrl_dt))
            if self.tilt_max > 0:
                raise ValueError("fall_continues is not built for a tilted floor")
        # `down_max_s`: an episode over `up_deg` for this long is cut short (the
        # value bootstraps, as at max_episode_s). Absent: never. A policy that
        # cannot get up yet otherwise lies out its 15 s: 89 % of the steps of a
        # 1.5M smoke run were past 45 deg of roll.
        self.down_max = max(1, round(float(env["down_max_s"]) / self.ctrl_dt)
                            ) if env.get("down_max_s") else float("inf")
        self._pool = None              # start_down's states, made on first use
        self.sigma_v = float(self.rw["sigma_v"])
        self.sigma_psi = np.deg2rad(self.rw["sigma_psi_deg"])
        self.w_smooth = _per_channel(
            self.rw["w_smooth"],
            act_dim_for(bool(env.get("act_wings", False)),
                        bool(env.get("act_swing", False))) if
            env["action_space"] == "full" else 2, "w_smooth")
        # Velocity window. Lives under `env:` rather than `reward:` because it
        # changes the OBSERVATION CONTRACT, not just a weight -- and `env:` is
        # where the fields that get exported into the move yaml live. Absent
        # or 0.0 reproduces the instantaneous reward bit for bit.
        self.vel_window_s = float(env.get("vel_window_s", 0.0))
        # See general_spec.build_obs. Pairs with v_lat_frac: 0.0.
        self.zero_lat = bool(env.get("obs_zero_lat", False))
        # THE ONBOARD ESTIMATE, IN THE TRAINING LOOP. The policy sees what
        # hw/odometry.py reconstructs from the simulated encoders and AHRS --
        # what the Pi will actually hand it -- instead of MuJoCo truth.
        #
        # This is the version of the question that zeroing could not answer. A
        # constant 0 carries NO information, and measured 2026-08-26 that is
        # not enough: v_lat is 95% predictable from the other entries near a
        # competent policy's operating point, but not during exploration, so
        # the policy cannot infer what it needs before it can balance. The
        # estimate is wrong but CORRELATED (0.88-0.96 by regime), which is a
        # different thing entirely -- and training on it lets the policy learn
        # this estimator's real error rather than meet it at deployment.
        #
        # Physics is untouched: only the OBSERVATION is replaced.
        self.obs_odometry = bool(env.get("obs_odometry", False))
        # TM151 ERROR MODEL, INDEPENDENT OF THE ODOMETRY. It corrupts roll,
        # roll_rate and yaw_rate -- observation entries 0, 1 and 2, the FAST
        # loop -- which a policy reads whether or not its VELOCITY comes from
        # the estimator. Built before SimOdometry so it can be handed over as
        # the single source for the shared ahrs_* channels.
        # Default "none" so every policy trained before it reproduces.
        self._ahrs = None
        if env.get("ahrs_level", "none") != "none":
            from ..sim_ahrs import SimAhrs
            # `self.p`, NOT the `params` argument: it is None whenever the
            # caller passed only an rl_cfg (every GeneralEnv in
            # tests/test_general_rl.py does), and `self.p` is the resolved
            # one. SimOdometry below took the same wrong name, which is why an
            # odometry env could not be built that way at all.
            self._ahrs = SimAhrs(self.model, self.p, level=env["ahrs_level"],
                                 # None: the level's own (0.19 s, or the
                                 # tm151_filter wander's 2 s)
                                 tau_orient_s=(None if env.get("ahrs_tau_s") is None
                                               else float(env["ahrs_tau_s"])),
                                 channels=env.get("ahrs_channels", "both"))
        self._ahrs_acc = 0.0        # AHRS clock, used when there is no odometry
        # THE PARAMETERS of the AHRS error, randomised per episode. The
        # REALISATION was already fresh every episode (see reset); these are
        # the two numbers the distribution itself is built from, and both were
        # one fixed point. That is how `general_rl_odo_ahrs` specialised to
        # tau 2.0 and gave back half its gain at the measured 0.19.
        #
        # Read off `randomization:` rather than `env:` because they are a
        # training-time distribution, not part of the observation contract --
        # so an eval with randomization off runs at the nominal point and
        # every table in docs/status.md stays comparable. Absent keys leave
        # the rng stream untouched, so pre-2026-08-28 configs reproduce.
        self._ahrs_rms_range = self.rand.get("ahrs_orient_rms_deg_range")
        self._ahrs_tau_range = self.rand.get("ahrs_tau_s_range")
        self._odo = None
        if self.obs_odometry:
            from ..sim_odometry import SimOdometry
            self._odo = SimOdometry(
                self.model, self.p,
                mode=env.get("odometry_mode", "front"),
                # "ideal" reads instantaneous joint velocity; "counts"
                # quantises to 4096/rev and differences through RateFilter, as
                # the Pi does. Default stays "ideal" so every policy trained
                # before 2026-08-27 reproduces bit for bit.
                encoder=env.get("odometry_encoder", "ideal"),
                ahrs=self._ahrs)
        # THE STEER RATE, AS THE PI FORMS IT. "joint" (the default, every
        # policy before 2026-10-17) observes MuJoCo's exact steer velocity;
        # "counts" observes what hw/bike_bus.py computes: Present Position
        # counts, differenced per 100 Hz tick, RateFilter(25 ms, 0.5). Width
        # unchanged, so like obs_odometry it is invisible to obs_layout and
        # the move yaml's `steer_rate_encoder` is the only record. See
        # sim_odometry.SimSteerRate for why it exists.
        self.steer_rate_encoder = str(env.get("steer_rate_encoder", "joint"))
        self._steer_rate = None
        if self.steer_rate_encoder != "joint":
            from ..sim_odometry import SimSteerRate
            self._steer_rate = SimSteerRate(self.model, self.p,
                                            encoder=self.steer_rate_encoder)
        self._vbar_alpha = vel_filter_alpha(self.ctrl_dt, self.vel_window_s)
        self._settle_steps = int(round(self.vel_window_s / self.ctrl_dt))
        # Pitch. Observed as well as penalized: charging w_pitch against a
        # state the policy cannot see is the defect general_spec documents for
        # prev_action. Unlike world position, pitch and pitch rate come
        # straight off the AHRS on hardware (hw/state.set_orientation), so
        # observing them costs nothing in transfer.
        # Hub magnitude at LOW COMMANDED SPEED. Holding station needs no net
        # wheel rotation -- the LQR does it with 0.0 hub rpm and 0.00 m of rim
        # travel over 15 s, on [differential, steer] alone -- but every RL
        # policy saws the wheel anyway: 79-131 hub rpm and 6.4-10.5 m of rim
        # past the contact patch while the bike goes nowhere.
        #
        # It is not the task. A policy trained on hold ALONE still ran 88 rpm
        # and 7.07 m. It is that nothing prices the channel: `w_effort` is
        # 0.001 and `w_smooth` prices CHANGE, not magnitude, so a large steady
        # hub command is free. Pinning hub_max to 0 removes it entirely (0.6
        # rpm, 0.05 m) and HALVES hold drift, which is what says the motion is
        # gratuitous rather than load-bearing.
        #
        # Priced rather than clamped, deliberately: a hard clamp would also
        # remove the channel during a disturbance recovery, where using the
        # wheel may be exactly right. This fades the charge out as the
        # commanded speed rises, so it bites only where the LQR says it should.
        # 0.0 by default, so every config predating it is bit-identical.
        self.w_hub_idle = float(self.rw.get("w_hub_idle", 0.0))
        # The speed at which a MEASURED motion fully cancels the hub charge.
        # Defaults to sigma_v, which is what arm 5 used, so an absent key
        # reproduces general_rl_glide_pitch_hub2 exactly. It is a knob because
        # the two arms bracket it and neither end is right:
        #   v_max 1.2  (arm 4) -- too stingy. A 0.3 m/s disturbance left 75% of
        #                the charge standing, and the policy stopped reaching
        #                for the wheel to recover (mean |hub| 0.19 vs 0.53).
        #   sigma_v 0.35 (arm 5) -- too generous. Recovery came back and beat
        #                the baseline (7/8 at dv 0.40 vs 0/8), but hold-time
        #                wheel motion went most of the way back to baseline
        #                (rim travel 2.27 -> 6.76 m).
        self.hub_idle_v_scale = float(
            self.rw.get("hub_idle_v_scale", self.sigma_v))
        # COPPER LOSS, priced at the physics step. sum_i (tau_i / tau_stall_i)^2
        # over steer, drive_a and drive_b, averaged over the substeps of one
        # policy step: I is proportional to tau, so this is each motor's I^2 R
        # as a fraction of its stall dissipation (1.0 = one motor stalled).
        # At these speeds copper loss is most of a Dynamixel's draw.
        #
        # Why at the PHYSICS rate rather than on the action: w_smooth sees
        # |a_t - a_{t-1}| at 50 Hz and cannot see what the servo does between
        # policy steps. Measured at hold (2026-10-01, MuJoCo actuator force x
        # velocity): the RL policies put 1.7-5.3 W into the actuators, more
        # than half of it in fluctuation faster than ~10 Hz; the analytic LQR
        # holds with 0.002 W.
        #
        # tau_stall is the NOMINAL forcerange, captured before actuator_frac
        # rescales it per episode -- a weak-battery episode must not make the
        # same torque look cheaper. It is the stall torque with or without the
        # detailed drivetrain (whose drive actuators are not force-limited but
        # keep the range).
        #
        # Faded by `_idle_frac`, the same fade and the same `hub_idle_v_scale`
        # knob as w_hub_idle: full charge while genuinely still, free once the
        # bike moves, so driving and disturbance recovery are not taxed.
        # 0.0 by default, and then nothing is accumulated at all, so every
        # config predating it is bit-identical.
        self.w_copper = float(self.rw.get("w_copper", 0.0))
        self._cu_ids = np.array([self.model.actuator(a).id
                                 for a in ("steer", "drive_a", "drive_b")])
        self._cu_inv_stall = 1.0 / self._rand._forcerange0[self._cu_ids, 1]
        self._cu_sum = 0.0
        # MOTOR POWER, every motor at any speed: the same I^2 R share of stall,
        # with the drives' own motors and the crank. w_copper reads the drives'
        # VELOCITY actuators, which carry no force under the detailed
        # drivetrain (default since 2026-10-02): there it only prices the steer.
        self.w_power = float(self.rw.get("w_power", 0.0))
        if self.w_power and (self._drive is None or not self._drive.servo
                             or self._crank is None):
            raise ValueError("w_power needs the detailed drivetrain's servo "
                             "and the crank's")
        # SCRAPING: how hard a blade is pressed on the floor times how fast it
        # slides there, what wears it (`_scrape`, m/s at the bike's weight).
        # A still prop pays nothing, a blade dragged at 0.6 m/s does. Faded
        # with the roll like everything earned, so a get-up is nearly free.
        self.w_scrape = float(self.rw.get("w_scrape", 0.0))
        if self.w_scrape and not self.fall_continues:
            raise ValueError("w_scrape needs fall_continues (its blade sensors)")
        # HELD DOWN BY ITS OWN WING (`_STUCK`): past 78 deg with the lower wing out,
        # times how far out it is, 0-1. Lying is 69-74 deg and a lift starts there,
        # so it prices no get-up. Without it nothing says that bringing the wing in
        # is better than pushing: 1M steps from stuck starts alone, 0 got free.
        self.w_held = float(self.rw.get("w_held", 0.0))
        if self.w_held and not self.fall_continues:
            raise ValueError("w_held needs fall_continues")
        self._is_blade = np.array([(self.model.geom(g).name or "").startswith(
            "swing_wing_") for g in range(self.model.ngeom)])
        self._inv_weight = 1.0 / float(self.model.body_mass.sum()
                                       * np.linalg.norm(self.model.opt.gravity))
        self._scrape_sum = 0.0
        self.obs_pitch = bool(env.get("obs_pitch", False))
        # THE STYLE BIT (general_spec.wheel_err): one command entry, drawn
        # with every command, on with probability style_p x difficulty so it
        # arrives with the curriculum -- and only ACTIVE at a zero speed
        # command (style_active). While on, w_style pays for the front wheel
        # staying at the world heading it had when the bit came on. Off by
        # default, and then nothing is drawn, so every config before it keeps
        # its rng stream.
        self.obs_style = bool(env.get("obs_style", False))
        self.style_p = float(env.get("style_p", 0.0))
        self.w_style = float(self.rw.get("w_style", 0.0))
        self.sigma_style = np.deg2rad(float(self.rw.get("sigma_style_deg", 25.0)))
        # How it pays. "add" (run 1, 10-17): + w_style x r_style, which a
        # policy collected by NOT turning -- it learned to refuse in-place
        # turns. "mult": the heading term becomes w_head x r_head x (1 +
        # w_style x r_style), so the bit pays only as far as the turn is
        # done: pivot > steered spin > refusing, at any discount.
        self.style_form = str(self.rw.get("style_form", "add"))
        if self.style_form not in ("add", "mult"):
            raise ValueError(f"reward.style_form: 'add' or 'mult', got {self.style_form!r}")
        if (self.style_p or self.w_style) and not self.obs_style:
            raise ValueError("style_p / w_style without obs_style: the policy "
                             "would be paid on a bit it cannot see")
        # What the crank was last told: its action, as the base layout has the
        # other three, and how far its goal is ahead of it.
        self.obs_prev_swing = bool(env.get("obs_prev_swing", False))
        if self.obs_prev_swing and not self.act_swing:
            raise ValueError("obs_prev_swing needs act_swing: there is no "
                             "crank action to show")
        # THE DETENT PHASE (general_spec.detent_angle): sin/cos of where
        # ring-vs-hub sits in its notch, and the measured diff rate. Needs
        # the detailed drivetrain's detent (the flip it measures from) and
        # the odometry (the rate is its differenced encoders).
        self.obs_detent = bool(env.get("obs_detent", False))
        if self.obs_detent and (self._drive is None or not self._drive.detent
                                or not self.obs_odometry
                                or not self.bounds.diff_max):
            raise ValueError("obs_detent needs drivetrain_model with its detent, "
                             "obs_odometry, and a non-zero diff_max")
        self._rake = np.deg2rad(float(self.p["bike"]["rake_deg"]))
        self._style = 0.0          # the bit as the policy sees it (gated)
        self._latch_obs = 0.0      # wheel heading at the bit's edge, the bike's psi
        self._latch_true = 0.0     # ...and from truth, for the reward
        # Cap on the wing command. 90 deg keeps the deployed foot 11 mm clear
        # of the floor with the bike upright, while the full 105 deg stroke
        # puts it 15 mm BELOW and jacks the bike off its wheels -- that stroke
        # belongs to control/righting.py, not to the policy.
        self.wing_max = np.deg2rad(float(env.get("wing_max_deg", 90.0)))
        # Curriculum gate on the wing RANGE, as [open_lo, open_hi] in
        # difficulty. Below open_lo the cap is 0 -- the wings are pinned stowed
        # and the bike must balance on two wheels; above open_hi it is the full
        # wing_max. Absent => open from the start, which is what the first two
        # wings runs did.
        if self.swing_linkage:
            # The commanded stroke is the cap, the crank angle where a blade is
            # level (116.9). A crank whose action is a rate may go on to the
            # blades' toes meeting (130): a blade 4 deg off its reading
            # (`crank_offset_deg`) is level at 121.
            stroke = float(self.model.actuator_ctrlrange[
                self.model.actuator("swing").id, 1])
            if (env.get("crank") or {}).get("rate"):
                stroke = np.deg2rad(130.0)
            self.wing_max = min(self.wing_max, stroke)
        self.wing_open = tuple(env.get("wing_open", (0.0, 0.0)))
        # Curriculum FADE-OUT of the rear differential, as [fade_lo, fade_hi]
        # in difficulty: full authority below fade_lo, none above fade_hi.
        # The mirror image of wing_open -- balance is learned first with the
        # differential, then the policy has to move it onto steer and hub as
        # the channel goes away. Absent => no fade. fade_hi must be <= 1 so the
        # eval (difficulty 1) and the export (diff_max written as 0) both see
        # the channel gone.
        self.diff_fade = tuple(env.get("diff_fade", (0.0, 0.0)))
        if self.diff_fade[1] > self.diff_fade[0] and self.diff_fade[1] > 1.0:
            raise ValueError(f"diff_fade {self.diff_fade}: the upper end must "
                             "be <= 1, or the eval keeps part of the channel")

        cur = self.cfg["curriculum"]
        self.cur_on = bool(cur["enabled"])
        self.diff_start = float(cur["start"])
        self.diff_step = float(cur["step"])
        self.diff_thresh = float(cur["advance_score"])
        self._diff = self.diff_start if self.cur_on else 1.0

        act_dim = act_dim_for(self.act_wings, self.act_swing) if self.full else 2
        self.action_space = spaces.Box(-1.0, 1.0, (act_dim,), np.float32)
        self.obs_dim = obs_dim_for(self.vel_window_s, self.obs_pitch,
                                   self.obs_wings, self.obs_swing, self.obs_style,
                                   self.obs_detent, self.obs_prev_swing)
        self.obs_layout = obs_layout(self.vel_window_s, self.obs_pitch,
                                     self.obs_wings, self.obs_swing, self.obs_style,
                                     self.obs_detent, self.obs_prev_swing)
        self.observation_space = spaces.Box(-np.inf, np.inf, (self.obs_dim,),
                                            np.float32)
        self._aid = {n: self.model.actuator(n).id
                     for n in ("drive_a", "drive_b", "steer")}
        if self.wings or self.swing:
            # ONE code path, two mechanisms: the actuator and joint names are
            # the only thing that differs, and the signed clip below is the
            # only behavioural difference.
            act = "swing" if self.swing else "wings"
            jnt = ("swing_crank_joint" if self.swing_linkage else
                   "swing_right_joint" if self.swing else "wing_right_joint")
            self._aid["wings"] = self.model.actuator(act).id
            self._wj = self.model.joint(jnt).qposadr[0]
            self._wd = self.model.joint(jnt).dofadr[0]
        self._sj = self.model.joint("steer_joint").qposadr[0]
        self._sd = self.model.joint("steer_joint").dofadr[0]
        self._chassis = self.model.body("chassis").id
        # The wings' floor-contact sensors, for wing_touch_fails.
        if self.wing_touch_fails and not self.four_bar:
            raise ValueError("wing_touch_fails is built for the four-bar "
                             "(its swing_wing_*_floor contact sensors)")
        self._touch_adr = (np.array([self.model.sensor(
            f"swing_wing_{t}_floor").adr[0] for t in ("right", "left")])
            if self.wing_touch_fails else None)
        if self.fall_continues:
            self._blade_adr = np.array([self.model.sensor(
                f"swing_wing_{t}_floor").adr[0] for t in ("right", "left")])
        self._wing_touched = False
        self._r_rear = self.p["omni_wheel"]["outer_radius"]
        if self.hockey:
            bjid = int(self.model.body("ball").jntadr[0])
            self._ball_q = int(self.model.jnt_qposadr[bjid])
            self._ball_v = int(self.model.jnt_dofadr[bjid])
            self._ball_r = self.p["hockey"]["ball"]["radius"]
        self._np_random, _ = gym.utils.seeding.np_random(seed)

    # -- helpers -----------------------------------------------------------

    #: Between the blades' own offsets the reading goes over linearly, this far
    #: either side of stow [rad], so it stays one-to-one with the crank.
    CRANK_OFF_BLEND = np.deg2rad(30.0)

    def _crank_off_at(self, crank: float) -> float:
        """What the servo reads minus where the crank is, there [rad]."""
        lo, hi = self._crank_off
        f = 0.5 * (1.0 + min(1.0, max(-1.0, crank / self.CRANK_OFF_BLEND)))
        return float(lo + f * (hi - lo))

    def _crank_read(self) -> float:
        """The crank as its servo reads it: the policy's, and crank_goal's."""
        q = float(self.data.qpos[self._wj])
        return q + self._crank_off_at(q)

    def _apply_randomization(self):
        self._rand.apply(self._np_random)

    def _idle_frac(self, v_meas: float = 0.0) -> float:
        """1 when the bike is asked to stand still AND is standing still,
        0 at v_max, linear between. Faded on max(commanded, measured) speed.

        CORRECTION. This first faded on the COMMAND alone, reasoning that the
        charge should be predictable from something in the observation and
        that a measured-speed fade would let the policy duck the penalty by
        moving. Both halves were wrong in the way that mattered:

        - A hold command means full charge, and a disturbance ARRIVES during a
          hold command. So the first version priced the wheel hardest at
          exactly the moment recovery might need it. Measured on
          general_rl_glide_pitch_hub: hold-time wheel motion fell 70% (good),
          but it also stopped reaching for the channel under a lateral kick
          (mean |hub| 0.19 vs the baseline's 0.59) and lost the recoveries
          that go with it.
        - The "duck it by moving" loophole is already closed, by arithmetic,
          by `w_vel`. Drifting at 0.3 m/s under a hold command puts r_vel at
          exp(-0.3^2/0.35^2) = 0.48, i.e. it gives up ~0.78/step of w_vel to
          dodge at most 0.40/step of hub charge. Moving to escape this term is
          a losing trade whichever way the policy plays it.

        So: while the bike is genuinely still, the wheel is expensive; the
        instant it is moving -- commanded OR not -- the charge fades and the
        channel is free for recovery.

        TWO SCALES, because the two speeds mean different things. The COMMAND
        is faded against `v_max`, the span of the channel it is drawn from.
        The MEASURED speed is faded against `sigma_v` -- the reward's own
        notion of "a velocity error that matters" -- because "idle" has to
        mean actually stationary, and against v_max a 0.3 m/s disturbance
        still leaves 75% of the charge standing, which is no relief at the
        moment relief is the whole point. Against sigma_v it leaves 14%.
        Whichever gives MORE relief wins.
        """
        if self.v_max <= 0.0:
            return 1.0
        by_cmd = 1.0 - float(np.linalg.norm(self._v_cmd_w)) / self.v_max
        by_meas = 1.0 - abs(float(v_meas)) / max(self.hub_idle_v_scale, 1e-9)
        return float(np.clip(min(by_cmd, by_meas), 0.0, 1.0))

    def _family_weights(self) -> tuple[float, ...]:
        """(hold, turn_in_place, straight, moving_turn), and crab when the
        config has it, summing to 1.

        THE MIX IS A PARAMETER HERE, NOT A SIDE EFFECT. Under the legacy
        sampler the family a draw lands in falls out of three envelope ramps
        interacting, and measured that is not a small effect: across the
        curriculum the share of commands with a lateral component went 0% ->
        76% while straight-line cruise went 62% -> 15%, and the eval grid's
        in-place families (v_lon 0 AND v_lat 0) were never drawn at all.

        `hold` ramps OUT, from `hold_max` at difficulty 0 down to `hold_min`.
        The other three ramp IN over their own `[onset, full]` windows and
        share whatever budget hold leaves, in proportion to their `weight`.

        `hold_max: 1.0` makes difficulty 0 a PURE standstill stage. Arm 1 ran
        that way and it is what broke it: the policy learned a hold that
        drifts backwards at 0.19 m/s, which scores
        `0.5*(exp(-(0.19/0.35)^2) + 1.0) = 0.87` against `advance_score: 0.6`
        -- so the gate certified it, the curriculum advanced, and the negative
        hub bias became structural. Forward motion never appeared in 20M
        steps. Keeping some `straight` in the mix from step 0 means clearing
        the gate REQUIRES producing both hub signs, which the bias cannot do.

        A family with `full <= onset` is open at full weight from the start
        (`d >= full` is tested first), which is how `straight` is asked for at
        difficulty 0 without inventing a separate knob.
        """
        f = self.families
        p_hold = f["hold_min"] + (f["hold_max"] - f["hold_min"]) * (
            1.0 - self._diff) ** f["hold_decay"]
        raw = []
        keys = ("turn_in_place", "straight", "moving_turn",
                *(("crab",) if "crab" in f else ()))
        for key in keys:
            onset, full, weight = f[key]
            if self._diff >= full:
                frac = 1.0
            elif self._diff <= onset:
                frac = 0.0
            else:
                frac = (self._diff - onset) / (full - onset)
            raw.append(weight * frac)
        total = sum(raw)
        if total <= 0.0:
            return (1.0,) + (0.0,) * len(keys)
        share = (1.0 - p_hold) / total
        return (p_hold, *(r * share for r in raw))

    @staticmethod
    def _signed_magnitude(rng, lo: float, hi: float, exponent: float) -> float:
        """+-|x| with |x| drawn from a density proportional to |x|**exponent
        on [lo, hi]. Sign is a coin flip.

        A FLOOR AND A SHAPE, and both earn their place. The floor is what
        keeps a family honest: with `straight` and `turn_in_place` drawn as
        their own families, a magnitude allowed near zero re-samples the
        neighbouring family under a different name -- a 2 deg "turn" is a
        straight command, and the legacy uniform spent ~6% of its heading
        draws below 10 deg doing exactly that.

        The shape is what stops a widening uniform diluting its own tail.
        Measured against the eval grid's twelve turn commands (45x2, 90x6,
        170x2, 180x2, i.e. 33% about-face): a flat draw over +-180 gives 5.9%
        of turns at >=170 deg, exponent 1 gives 10.9%, and its mean magnitude
        (120 deg) lands close to the grid's 111. No smooth density reaches
        33% without starving small turns -- exponent 4 gets 24.9% and leaves
        0.4% below 60 deg against the grid's 17% -- because the grid is three
        discrete magnitudes chosen to SEPARATE POLICIES, not a distribution to
        imitate. Exponent 1 is the honest default; an about-face BUCKET is the
        answer if that regime needs more than the tail of a density.
        """
        u = rng.random()
        k = exponent + 1.0
        mag = (lo ** k + u * (hi ** k - lo ** k)) ** (1.0 / k)
        return float(mag if rng.random() < 0.5 else -mag)

    def _sample_family_command(self, rng, first=False) -> None:
        """The family sampler: pick a family, then draw within it.

        The four families PARTITION the command space once the lateral
        component is out (`v_lat_frac: 0.0`), which is what makes the weights
        readable against the eval grid -- its sixteen non-crab commands split
        1 / 5 / 3 / 7 across exactly these cells.
        """
        p_hold, p_tip, p_str, p_mov, *crab = self._family_weights()
        u = rng.random()
        d = self._diff
        if crab and u >= p_hold + p_tip + p_str + p_mov:
            # Sideways of the heading it has been asked for, which stays.
            if first:
                self._psi_cmd = self._psi
            v = self._signed_magnitude(rng, self.v_lo, self.crab_v, self.v_exponent)
            self._v_cmd_w = v * np.array([-np.sin(self._psi_cmd), np.cos(self._psi_cmd)])
            return
        v_hi = self.v_max * (0.25 + 0.75 * d)
        step_hi = self.step_lo + (np.pi - self.step_lo) * d

        # Cumulative edges, in the family order the weights are returned in.
        c_hold = p_hold
        c_tip = c_hold + p_tip
        c_str = c_tip + p_str
        want_v = u >= c_tip                      # straight, or moving turn
        want_step = (c_hold <= u < c_tip) or u >= c_str   # in place, or moving

        # `max(hi, lo)` guards the low end of the curriculum, where the ramped
        # ceiling can still be under the floor -- the draw then collapses to
        # the floor rather than inverting the interval.
        v_lon = (self._signed_magnitude(rng, self.v_lo, max(v_hi, self.v_lo),
                                        self.v_exponent) if want_v else 0.0)
        # `first` forces a zero heading step, as the legacy path does: an
        # episode opens with the target on the bike's own heading.
        step = (self._signed_magnitude(rng, self.step_lo, max(step_hi, self.step_lo),
                                       self.step_exponent)
                if (want_step and not first) else 0.0)

        if v_lon == 0.0 and step == 0.0:
            # A hold, and the same freeze rule as the legacy path: `psi_cmd`
            # stays where it was, because `drive.set_command` touches
            # `_gen_psi_cmd` only when the operator moves the stick. At reset
            # there is no previous command to freeze, so anchor.
            self._v_cmd_w = np.zeros(2)
            if first:
                self._psi_cmd = self._psi
            return
        psi_cmd = self._psi + step
        c, s = np.cos(psi_cmd), np.sin(psi_cmd)
        self._v_cmd_w = np.array([c * v_lon, s * v_lon])
        self._psi_cmd = psi_cmd

    def _sample_command(self, rng, first=False):
        """Draw a fresh (world velocity, heading) command as a STEP change.

        Scaled by the curriculum difficulty: at _diff = 0 the commands are
        gentle (small speed, small heading step); at 1 they span the full
        envelope including reverse, lateral crab, and +-180 deg snaps.

        A FULL HOLD -- every component exactly zero -- is drawn separately,
        because the ordinary path CANNOT produce one. `p_v_zero` zeroes
        v_lon alone; v_lat is a continuous draw that vanishes only at
        _diff == 0 or v_lat_frac == 0, and the heading step is continuous
        too. With the shipped curriculum (`start: 0.15`) neither is ever
        exactly zero, so what `p_v_zero` actually samples is "stop, crab
        sideways, and turn to face somewhere else" -- not what a released
        stick asks for. Meanwhile train_general_rl's eval grid carries a
        `hold` family that is the only place drift is defined at all, and
        `p_cmd_hold` is what puts that command in the training distribution.

        `cmd_families` replaces all of the above with an explicit four-way
        mix -- see `_sample_family_command`. This path is what every config
        written before it uses, and is kept unchanged for that reason.
        """
        if self.families is not None:
            self._sample_family_command(rng, first=first)
            self._sample_style(rng)
            self._schedule_resample(rng)
            return
        d = self._diff
        v_lim = self.v_max * (0.25 + 0.75 * d)
        if rng.random() < self.p_cmd_hold:
            # psi_cmd is deliberately LEFT WHERE IT WAS rather than
            # re-anchored to the current heading. `drive.set_command` touches
            # _gen_psi_cmd only when the operator moves the stick, so
            # releasing it freezes the last commanded heading and lets
            # psi_err decay as the bike converges -- which trains the
            # converging transient AND the standstill it settles into.
            # Re-anchoring would train an event hardware cannot produce.
            # At reset there is no previous command to freeze, so anchor.
            self._v_cmd_w = np.zeros(2)
            if first:
                self._psi_cmd = self._psi
        else:
            if rng.random() < self.p_v_zero:
                v_lon_w = 0.0
            else:
                v_lon_w = float(rng.uniform(-v_lim, v_lim))
            # Lateral command only opens up with difficulty (crab/pivot-glide).
            v_lat_w = float(rng.uniform(-1, 1) * self.v_lat_frac * v_lim * d)
            # Heading: a step relative to the CURRENT heading, growing to +-pi.
            span = np.deg2rad(30.0) + (np.pi - np.deg2rad(30.0)) * d
            step = 0.0 if first else float(rng.uniform(-span, span))
            psi_cmd = self._psi + step
            # The velocity command is expressed in the world frame, anchored on
            # the heading the operator is asking for (drive "forward" = along
            # the commanded heading, not the current one).
            c, s = np.cos(psi_cmd), np.sin(psi_cmd)
            self._v_cmd_w = np.array([c * v_lon_w - s * v_lat_w,
                                      s * v_lon_w + c * v_lat_w])
            self._psi_cmd = psi_cmd
        self._sample_style(rng)
        self._schedule_resample(rng)

    def _sample_style(self, rng) -> None:
        """The style bit, redrawn with every command (after it, before the
        resample time). Drawn whatever the family, so the stream does not
        depend on it; ACTIVE only on a zero speed command (a hold or an
        in-place turn), see `_set_style`."""
        if self.obs_style:
            self._set_style(rng.random() < self.style_p * self._diff)

    def _set_style(self, bit) -> None:
        """Apply the bit through the zero-speed gate; LATCH the front wheel's
        world heading on its rising edge. on -> on keeps the latch, so a chain
        of in-place turns holds one wheel heading -- as on the bike, where the
        operator's toggle is the edge (drive.py)."""
        on = 1.0 if (self.obs_style and style_active(bit, self._v_cmd_w)) else 0.0
        if on and not self._style:
            steer = float(self.data.qpos[self._sj])
            self._latch_obs = wheel_world_heading(self._psi, steer, self._rake)
            self._latch_true = wheel_world_heading(
                extract_state(self.data, self._p0).yaw, steer, self._rake)
        self._style = on

    def _schedule_resample(self, rng) -> None:
        """When the next step change lands, and the filter's flush marker.

        NOTE the velocity filter state itself is deliberately NOT reset here:
        it is a property of the bike's motion, not of the command. Resetting
        it would be a hidden state jump the policy cannot see in its own
        observation, and there is no "resample" event on hardware at all (the
        operator just moves a stick), so drive.py could never match it.
        """
        self._next_resample = self._step + max(
            1, round(float(rng.uniform(*self.resample_s)) / self.ctrl_dt))
        self._resample_step = self._step

    def _tilt_floor(self, rng):
        """Draw this episode's floor tilt, turn the floor, and put the bike on
        it LEVEL TO THE GROUND, as teleop's `place_bike` does: the plane passes
        through the origin, where the rear contact sits at spawn, so rotating
        the spawn pose about the origin by the floor's own rotation lands both
        contacts on it. On a cross-slope that is not upright to gravity, and
        the difference is a disturbance the policy has to reject -- the same
        one teleop gives it."""
        frac = self._diff if self.tilt_cur else 1.0
        tilt = rng.uniform(0.0, 1.0) * self.tilt_max * frac
        bearing = rng.uniform(-np.pi, np.pi)
        axis = np.array([-np.sin(bearing), np.cos(bearing), 0.0])  # as build_model
        q = np.array([np.cos(tilt / 2), *(np.sin(tilt / 2) * axis)])
        self.model.geom_quat[self._floor_g] = q
        self.floor_tilt_deg = float(np.degrees(tilt))
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, q)
        d = self.data
        R = R.reshape(3, 3)
        d.qpos[0:3] = R @ d.qpos[0:3]
        out = np.zeros(4)
        mujoco.mju_mulQuat(out, q, d.qpos[3:7].copy())
        d.qpos[3:7] = out
        d.qvel[0:3] = R @ d.qvel[0:3]     # world-frame linear velocity

    def _floor_z(self, xy) -> float:
        """Height of the (possibly tilted) floor plane at world `xy`."""
        n = np.zeros(9)
        mujoco.mju_quat2Mat(n, self.model.geom_quat[self._floor_g])
        nx, ny, nz = n.reshape(3, 3)[:, 2]
        return float(-(nx * xy[0] + ny * xy[1]) / nz)

    def _place_ball(self, rng):
        if not self.hockey:
            return
        q = self._ball_q
        if rng.random() < self.ball_prob:
            ang = rng.uniform(-np.pi, np.pi)
            rad = rng.uniform(0.15, self.ball_radius)
            xy = self.data.qpos[:2] + rad * np.array([np.cos(ang), np.sin(ang)])
        else:
            xy = _PARKED
        self.data.qpos[q:q + 2] = xy
        self.data.qpos[q + 2] = self._ball_r + (
            self._floor_z(xy) if self.tilt_max > 0 else 0.0)
        self.data.qpos[q + 3:q + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[self._ball_v:self._ball_v + 6] = 0.0

    def _wing_cap(self) -> float:
        """Wing range allowed at the current difficulty [rad].

        REVERSED from the first attempt. Runs 1 and 2 had the wings available
        from step 0 and tried to price them away later; both ended unable to
        balance without them (20/20 falls when forced stowed), because a
        policy that learns wing-dependent balance first has to UNLEARN it, and
        a penalty just buys the cheapest escape -- run 2 deployed less but let
        roll reach 43 deg and got caught harder (24% of weight on the feet vs
        9%).

        Opening the range late instead means wingless balance is learned while
        it is the only option, and the wings arrive as an extra capability
        rather than a crutch to be taken away. A cap also cannot be traded
        against tracking reward the way a penalty can.
        """
        lo, hi = self.wing_open
        if hi <= lo:
            return self.wing_max                  # no gate: open from the start
        f = (self._diff - lo) / (hi - lo)
        return self.wing_max * float(np.clip(f, 0.0, 1.0))

    def _wing_touches_floor(self) -> bool:
        """Either wing panel in contact with the world body (the floors), off
        MuJoCo's own contact sensors (build_model _add_swing_linkage). It runs
        every physics substep: a Python loop over the contacts there cost ~28%
        of the env's step rate, a numpy match ~18% (measured 2026-10-09)."""
        return bool(self.data.sensordata[self._touch_adr].any())

    # -- down, and up again (fall_continues) --------------------------------

    def _start_kind(self, rng, opts) -> str:
        """"upright", "falling", "rest", "propped", "partway" (up a lift), "stuck"
        (held down by its own wing) or "freeing" (the wing on its way back in):
        `options["start"]`, else the
        config's odds. No draw without `start_down`, so every older run's
        random stream is unchanged."""
        if "start" in opts:
            if opts["start"] != "upright" and not self.start_down:
                raise ValueError("options['start'] needs env.start_down")
            return opts["start"]
        st = self.start_down
        if not st or rng.random() >= float(st["p"]):
            return "upright"
        u = rng.random()
        if u < float(st["p_rest"]):
            return "rest"
        u -= float(st["p_rest"])
        if u < float(st.get("p_propped", 0.0)):
            return "propped"
        u -= float(st.get("p_propped", 0.0))
        if u < float(st.get("p_partway", 0.0)):
            return "partway"
        u -= float(st.get("p_partway", 0.0))
        if u < float(st.get("p_stuck", 0.0)):
            return "stuck"
        u -= float(st.get("p_stuck", 0.0))
        return "freeing" if u < float(st.get("p_freeing", 0.0)) else "falling"

    def _down_pool(self) -> dict:
        """The states an episode that does not start upright starts from,
        dropped once per env on the first one that needs them (~0.2 s a drop),
        at nominal masses. "propped" are the lying ones lifted by the crank's
        centre alone, standing on the wheels and a blade; a lift that goes over
        or does not settle gives none. `side` is the blade it stands on. "partway"
        are the states passed on those lifts, every `snap_dt_s`, moving as they
        were, the crank's goal too: from near the floor, crank barely out, to nearly up. A policy whose
        action is a rate does not find the whole get-up by chance, so it starts
        along one."""
        if self._pool is None:
            # AT NOMINAL, and not only in the docstring: until 2026-12-07 it was
            # made on the masses its episode had drawn, and a light bike goes over
            # the top on the scripted lift. Built that way again, 7 of 32 envs had
            # standing starts on the left blade only, and one had none.
            servo = self._crank.strength, self._crank.supply
            self._crank.strength, self._crank.supply = 1.0, 1.0
            with self._rand.nominal():
                self._pool = self._make_pool()
            self._crank.strength, self._crank.supply = servo
        return self._pool

    def _make_pool(self) -> dict:
        rng = np.random.default_rng(int(self._np_random.integers(2**31)))

        def hold(d, crank, current):
            reset_actuator_state(self.model, d)
            d.ctrl[:] = 0.0
            d.ctrl[self._aid["steer"]] = float(d.qpos[self._sj])
            d.ctrl[self._aid["wings"]] = crank
            self._crank.set_goal_current(current)
            mujoco.mj_forward(self.model, d)
            for h in (*self._gearbox, self._crank):
                h.reset(d)
            if self._drive is not None:
                self._drive.reset(d, rng)

        def pre_step(d):
            if self._drive is not None:
                self._drive.pre_step(d)
            for g in self._gearbox:
                g.pre_step(d)
            self._crank.pre_step(d)

        keep = self.data.qpos.copy(), self.data.qvel.copy(), self.data.ctrl.copy()
        pool = drop_pool(self.model, self.data, self._eq, pre_step, hold,
                         lambda d: extract_state(d, d.qpos[:2]).roll,
                         self.start_down, rng)
        pool["propped"], pool["partway"] = [], []
        # the scripted one, to center_deg, and eased as it was whatever the policy may push
        lift = {**self.crank_cfg, "rate": False, "lead_end_deg": self.crank_cfg.get(
            "lift_end_deg", self.crank_cfg["lead_end_deg"])}
        every = max(1, round(float(self.start_down["snap_dt_s"]) / self.ctrl_dt))
        lifts = self.start_down.get("p_propped") or self.start_down.get("p_partway")
        roll_of = lambda: extract_state(self.data, self.data.qpos[:2])
        # with the goal the crank had: without it a lift stops where it starts
        snap = lambda side: (side, self.data.qpos.copy(), self.data.qvel.copy(),
                             float(self.data.ctrl[self._aid["wings"]]))
        for side, q, v in pool["rest"] if lifts else ():
            self.data.qpos[:], self.data.qvel[:] = q, v
            hold(self.data, float(q[self._wj]), self.crank_cfg["current"])
            still, passed = 0, []
            for k in range(1, int(4.0 / self.ctrl_dt) + 1):
                self.data.ctrl[self._aid["wings"]] = crank_goal(
                    0.0, side, float(self.data.qpos[self._wj]), self.wing_max, lift)
                for _ in range(self.substeps):
                    pre_step(self.data)
                    mujoco.mj_step(self.model, self.data)
                s = roll_of()
                if k % every == 0 and side * s.roll > self.up_roll:
                    passed.append(snap(side))
                still = still + 1 if (self.clear < side * s.roll < self.up_roll
                                      and abs(s.roll_rate) < 0.1) else 0
                if still >= self.up_hold:
                    pool["propped"].append(snap(side))
                    pool["partway"] += passed
                    break
        pool["stuck"], pool["freeing"] = [], []
        if self.start_down.get("p_stuck") or self.start_down.get("p_freeing"):
            self._stuck_starts(pool, hold, pre_step, snap)
        self.data.qpos[:], self.data.qvel[:], self.data.ctrl[:] = keep
        reset_actuator_state(self.model, self.data)
        if lifts and {x[0] for x in pool["propped"]} != {1, -1}:
            raise RuntimeError("the scripted lift stood up on "
                               f"{sorted({x[0] for x in pool['propped']})} only; "
                               "check the crank block")
        return pool

    #: Where a wing all the way out holds the bike down, (roll, pitch) deg to set
    #: it down at: on its side 45 deg nose up, on the rear cage, the hub frame and
    #: the wing (the bike, run 261208-122752), and past 90 on both cages and the wing.
    _STUCK = ((80.0, -45.0), (80.0, -20.0))

    def _stuck_starts(self, pool, hold, pre_step, snap) -> None:
        """"stuck": those two rests, each side, the crank's goal at the end of its
        range as general_rl_rate leaves it. "freeing": the states passed while the
        wing is brought in again, every `snap_dt_s`. Pushing out is what gets a bike
        up from everywhere else, so one is not enough to find the way back.
        Each with the front wheel at four angles round its half turn: general_rl_rate2
        saw it straight only, and on the bike pushed on for 1-3 s until the wheel
        came round to there (run 261208-194137)."""
        d, aid, dt = self.data, self._aid["wings"], self.ctrl_dt
        every = max(1, round(float(self.start_down["snap_dt_s"]) / dt))

        def run(step_goal, seconds, each=None):
            for k in range(1, int(seconds / dt) + 1):
                step_goal()
                for _ in range(self.substeps):
                    pre_step(d)
                    mujoco.mj_step(self.model, d)
                if each and k % every == 0:
                    each()

        for side in (1, -1):
            up = next(x for x in pool["propped"] if x[0] == side)
            for (roll, pitch), steer in itertools.product(self._STUCK, (0, 45, 90, 135)):
                d.qpos[:], d.qvel[:] = up[1], 0.0
                d.qpos[self._sj] = np.deg2rad(steer)
                qr, qp = np.zeros(4), np.zeros(4)
                mujoco.mju_axisAngle2Quat(qr, np.array([1.0, 0, 0]), np.deg2rad(side * roll))
                mujoco.mju_axisAngle2Quat(qp, np.array([0, 1.0, 0]), np.deg2rad(pitch))
                mujoco.mju_mulQuat(d.qpos[3:7], qp, qr)
                d.qpos[2] = 0.35
                mujoco.mj_forward(self.model, d)
                while d.ncon == 0 or d.contact.dist.min() >= 0:     # down to the floor
                    d.qpos[2] -= 0.001
                    mujoco.mj_forward(self.model, d)
                hold(d, float(d.qpos[self._wj]), self.crank_cfg["current"])
                goal = lambda to, rate: d.ctrl.__setitem__(aid, d.ctrl[aid] + float(np.clip(
                    to - d.ctrl[aid], -rate * dt, rate * dt)))
                run(lambda: goal(side * self.wing_max, 2.0), 1.5)
                if abs(extract_state(d, d.qpos[:2]).roll) < np.deg2rad(self.start_down[
                        "min_lying_deg"]):
                    continue                                # it fell out of it
                pool["stuck"].append(snap(side))
                run(lambda: goal(0.0, 5.0), 0.6, lambda: pool["freeing"].append(snap(side))
                    if side * d.qpos[self._wj] > 0.1 else None)

    def _heat_step(self, dt: float) -> None:
        """The XC330's overload trip, measured (righting_env): the charge over
        `floor_a` against `charge_as`, drained in `cool_s` under it."""
        h, i = self.crank_cfg["overload"], abs(self._crank.current)
        if i > h["floor_a"]:
            self._heat += dt * (i - h["floor_a"]) / h["charge_as"]
        else:
            self._heat = max(0.0, self._heat - dt / h["cool_s"])
        self._tripped = self._tripped or self._heat >= 1.0

    def _track_down(self, s) -> bool:
        """Keep `_down`; True on the step a ride becomes a fall. Up again is
        inside `up_deg` AND slow, held, so a bike thrown over the top does not
        count."""
        self._blade_steps += self._blade_on_floor()
        self._down_steps = self._down_steps + 1 if abs(s.roll) > self.up_roll else 0
        if not self._down and abs(s.roll) > self.fall:
            self._down = True
            self._falls += 1
            return True
        ok = abs(s.roll) < self.up_roll and abs(s.roll_rate) < self.up_rate
        self._still = self._still + 1 if ok else 0
        if self._down and self._still >= self.up_hold:
            self._down = False
            self._ups += 1
            if self._t_up is None:
                self._t_up = self._step * self.ctrl_dt
        return False

    def _is_up(self, s) -> bool:
        return not self._down and abs(s.roll) < self.up_roll

    def _power_share(self) -> float:
        """Sum over the four motors of (torque / stall torque)^2 right now."""
        d, dr = self.data, self._drive
        k = dr.belt / dr.stall
        st = d.actuator_force[self._cu_ids[0]] * self._cu_inv_stall[0]
        a, b = (d.ctrl[i] * k for i in dr.motor_id)
        c = self._crank.torque * self._cu_inv_stall[0]      # the steer's XC330
        return float(st * st + a * a + b * b + c * c)

    def _held(self, s) -> float:
        out = np.sign(s.roll) * float(self.data.qpos[self._wj]) / self.wing_max
        return float(np.clip(out, 0.0, 1.0)) if abs(s.roll) > np.deg2rad(78.0) else 0.0

    def _scrape(self) -> float:
        """Normal force x sliding speed over the blades' contacts right now,
        over the bike's weight [m/s]. The force and not the touching: a blade
        dragged along skips, on the floor ~15 % of the time and pressed as
        hard on average as one standing still."""
        m, d, out = self.model, self.data, 0.0
        if not self._blade_on_floor():
            return out
        f, v = np.zeros(6), np.zeros(6)
        for c in np.flatnonzero(self._is_blade[d.contact.geom].any(axis=1)):
            g1, g2 = d.contact.geom[c]
            g = int(g1 if self._is_blade[g1] else g2)
            mujoco.mj_contactForce(m, d, int(c), f)
            if f[0] <= 0.0:
                continue
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, g, v, 0)
            rx, ry, rz = d.contact.pos[c] - d.geom_xpos[g]
            out += f[0] * np.hypot(v[3] + v[1] * rz - v[2] * ry,
                                   v[4] + v[2] * rx - v[0] * rz)
        return float(out * self._inv_weight)

    def _blade_on_floor(self) -> bool:
        return bool(self.data.sensordata[self._blade_adr].any())

    def diff_scale(self) -> float:
        """Fraction of the differential left at the current difficulty, in
        [0, 1]. 1.0 when no `diff_fade` is set."""
        lo, hi = self.diff_fade
        if hi <= lo:
            return 1.0
        return 1.0 - float(np.clip((self._diff - lo) / (hi - lo), 0.0, 1.0))

    def _w_wing_now(self) -> float:
        """Wing penalty at the current curriculum difficulty.

        Linear from `w_wing` at difficulty 0 to `w_wing_late` at 1. When
        `w_wing_late` is absent it equals `w_wing`, so every config written
        before this ramp existed keeps a flat weight and reproduces exactly.

        `w_wing_ramp` gives the difficulty range the ramp spans, which run 3
        showed is necessary rather than decorative. There the gate opened over
        _diff 0.5-0.8 while this weight ramped on _diff DIRECTLY, so it was
        already ~0.5 when the wings first became usable: they became available
        exactly as they became expensive, and the policy never touched them
        (max 9.5 deg at 700k, ~0 for the rest of training). Keying the ramp to
        a later range leaves a window where the wings are both usable and
        cheap, which is the only way exploring them can pay.
        """
        lo = float(self.rw.get("w_wing", 0.0))
        hi = float(self.rw.get("w_wing_late", lo))
        r = self.rw.get("w_wing_ramp")
        if r and float(r[1]) > float(r[0]):
            f = (self._diff - float(r[0])) / (float(r[1]) - float(r[0]))
            f = float(np.clip(f, 0.0, 1.0))
        else:
            f = self._diff          # keyed straight to difficulty (run 2/3)
        return lo + (hi - lo) * f

    def _advance_vel_filter(self):
        """One tick of the low-pass on measured WORLD velocity.

        Called explicitly from step() rather than from _obs(), which is called
        both at reset and once per step: burying the update in there works
        today but would silently run the filter at double rate the moment
        anyone calls _obs() twice in a tick.
        """
        self._v_bar_w = vel_filter_step(self._v_bar_w, self.data.qvel[:2],
                                        self._vbar_alpha)

    def _obs(self):
        s = extract_state(self.data, self._p0)
        # THE OBSERVATION gets the estimate; `s` stays TRUTH.
        #
        # Keeping them apart is the whole design. The reward is scored on `s`,
        # so it prices what the bike ACTUALLY did; the policy is shown only
        # what the bike can sense. Feed the estimate to both and the policy can
        # be rewarded for fooling its own estimator -- driving the estimate
        # toward the command while the bike does something else -- which is a
        # reward-hacking channel, not a control problem.
        # Orientation follows the same rule as velocity: the OBSERVATION gets
        # the sensor, the reward keeps `s`. Entries 0, 1 and 2.
        #
        # SAMPLE BEFORE READING. The odometry's call primes the AHRS on an
        # episode's first read (a held value otherwise: no dt, no tick). It
        # came AFTER the AHRS block until 2026-10-14, so the obs `reset`
        # returned found the cache empty and read MuJoCo TRUTH for roll, the
        # rates and pitch -- one truth observation per episode, which the
        # bike never gets. Found porting the env to Warp.
        o_lon, o_lat = s.v_lon, s.v_lat
        if self._odo is not None:
            # Already advanced inside the substep loop; read the value on hold,
            # which is what the controller sees between sense ticks on the bike.
            o_lon, o_lat = self._odo.update(self.data, 0.0)
        elif self._ahrs is not None and self._ahrs._cache is None:
            self._ahrs.tick(self.data, 0.0)
        o_roll, o_roll_rate, o_yaw_rate = s.roll, s.roll_rate, self.data.qvel[5]
        o_pitch, o_pitch_rate = s.pitch, s.pitch_rate
        if self._ahrs is not None and self._ahrs._cache is not None:
            o_roll, _p_textbook, _yaw = rpy_from_quat(self._ahrs.latest("ahrs_quat"))
            # NEGATE THE PITCH. `extract_state` reports pitch as
            # arcsin(R[2,0]), which is MINUS the textbook ZYX pitch that
            # `rpy_from_quat` returns, so that nose-up reads positive
            # (balance.py:84). Roll and yaw agree between the two; pitch does
            # not. Taking rpy_from_quat's pitch directly -- which this did
            # from 2026-08-29 until the same day -- feeds the policy the
            # OPPOSITE SIGN to every other policy's convention and to what
            # hw/state.set_orientation produces on the bike, which writes the
            # AHRS quaternion into qpos and lets extract_state negate it.
            o_pitch = -_p_textbook
            g = self._ahrs.latest("ahrs_gyro")
            o_roll_rate, o_yaw_rate = float(g[0]), float(g[2])
            # PITCH GOES THROUGH THE SENSOR TOO. It did not until 2026-08-29:
            # the quaternion was decoded and the pitch component DISCARDED
            # (`_pitch`), so an obs_pitch policy read MuJoCo truth for pitch
            # while reading the corrupted TM151 for roll -- a perfect signal
            # the bike does not have, in the one workstream whose entire point
            # is to remove those. The gyro's middle axis is the pitch rate and
            # was likewise unused. Found by asking where obs pitch came from,
            # one config edit before a 12M-step run would have trained against
            # it. obs_layout is unchanged, so this is not a spec change.
            # ...and the rate for the same reason: pitch_rate is -qvel[4]
            # (balance.py:91), body +Y pointing LEFT, so the raw gyro's middle
            # axis is also inverted relative to the observation's convention.
            o_pitch_rate = -float(g[1])
        self._o_roll = float(o_roll)       # what crank_goal's centre follows
        v_cl, v_ct, psi_err = command_to_body(self._v_cmd_w, self._psi_cmd,
                                              self._psi)
        vb = None
        if self.vel_window_s > 0.0:
            vb = rotate_to_body(self._v_bar_w[0], self._v_bar_w[1], self._psi)
        else:                          # alpha is exactly 1, so v_bar IS v
            vb_lon, vb_lat = s.v_lon, s.v_lat
        if vb is not None:
            vb_lon, vb_lat = vb
        o_steer_rate = (float(self.data.qvel[self._sd]) if self._steer_rate is None
                        else self._steer_rate.update(self.data, 0.0))
        obs = build_obs(o_roll, o_roll_rate, o_yaw_rate,
                        float(self.data.qpos[self._sj]),
                        o_steer_rate,
                        o_lon, o_lat, v_cl, v_ct, psi_err, self._prev_a,
                        zero_lat=self.zero_lat, v_bar=vb,
                        pitch=(o_pitch, o_pitch_rate) if self.obs_pitch else None,
                        wings=((self._crank_read(),
                                float(self.data.qvel[self._wd]))
                               if (self.obs_wings or self.obs_swing) else None),
                        style=((self._style, wheel_err(
                            self._psi, float(self.data.qpos[self._sj]),
                            self._latch_obs, self._rake) if self._style else 0.0)
                               if self.obs_style else None),
                        detent=self._detent_obs() if self.obs_detent else None,
                        swing_lead=(self._wing - self._crank_read()
                                    if self.obs_prev_swing else None))
        return obs, s, v_cl, v_ct, psi_err, vb_lon, vb_lat

    def _detent_obs(self) -> tuple[float, float]:
        """(angle, diff rate) for obs_detent: the angle from the episode's
        flip on the exact shaft angles (an encoder count of S is 1.7 % of a
        notch), the rate off the odometry's differenced, filtered encoders
        as the Pi's bike_bus forms them, held between its ticks."""
        wa, wb = self._odo.last_rates
        rate = self._odo.est.belt_ratio * (wa - wb) / self.bounds.diff_max
        return detent_angle(self._drive.ring_vs_hub(self.data), self._drive.flip), rate

    # -- curriculum --------------------------------------------------------

    def set_difficulty(self, d: float) -> None:
        self._diff = float(np.clip(d, 0.0, 1.0))

    def _advance_curriculum(self, ep_score: float) -> None:
        if self.cur_on and ep_score > self.diff_thresh:
            self._diff = min(1.0, self._diff + self.diff_step)

    # -- gym API -----------------------------------------------------------

    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self._np_random, _ = gym.utils.seeding.np_random(seed)
        rng = self._np_random
        opts = options or {}
        if "difficulty" in opts:
            # Before anything difficulty-scaled is drawn (the floor tilt).
            # Draws nothing, so the rng stream is unchanged.
            self.set_difficulty(opts["difficulty"])
        self._apply_randomization()
        self.data.qpos[:] = self._eq
        self.data.qvel[:] = 0.0
        reset_actuator_state(self.model, self.data)
        if self._odo is not None:
            # The estimator INTEGRATES. An episode that inherits a warmed-up
            # filter is not the episode the bike will fly.
            self._odo.reset(self.model, self.p)
        if self._steer_rate is not None:
            self._steer_rate.reset()
        self._ahrs_acc = 0.0
        if self._ahrs is not None:
            # Same for the AHRS: its orientation error wanders and its yaw
            # drifts, so an episode must start from a fresh draw. Seeded off
            # the episode counter, so a rerun of the same eval is repeatable
            # while successive episodes do not share one error trajectory.
            # Drawn from the env's own generator, so a seeded eval repeats
            # exactly while successive episodes get independent error
            # trajectories. Inside the `if`, so the default path's rng stream
            # is untouched and pre-AHRS policies still reproduce.
            self._ahrs.reset(seed=int(rng.integers(2**31)))
            if self.rand["enabled"]:
                # Log-uniform, not uniform: the plausible band is ~100x wide
                # on both axes (see sim_ahrs), and a uniform draw over that
                # would put almost every episode at the top of the range.
                self._ahrs.set_error_params(
                    orient_rms_roll_deg=_log_uniform(rng, self._ahrs_rms_range),
                    tau_orient_s=_log_uniform(rng, self._ahrs_tau_range))
        r = self.rand
        if r["enabled"]:
            roll = rng.uniform(-1, 1) * np.deg2rad(r["init_roll_deg"])
            yaw = rng.uniform(-1, 1) * np.deg2rad(r["init_yaw_deg"])
            q = np.zeros(4)
            mujoco.mju_axisAngle2Quat(q, np.array([1.0, 0, 0]), roll)
            qy = np.zeros(4)
            mujoco.mju_axisAngle2Quat(qy, np.array([0, 0, 1.0]), yaw)
            quat = np.zeros(4)
            mujoco.mju_mulQuat(quat, qy, q)
            self.data.qpos[3:7] = quat
            self.data.qpos[:2] += rng.uniform(-1, 1, 2) * r["init_pos_m"]
            self.data.qvel[:6] += rng.uniform(-1, 1, 6) * r["init_vel"]
        else:
            a = np.deg2rad(0.5)
            self.data.qpos[3:7] = [np.cos(a / 2), np.sin(a / 2), 0, 0]
        if self.tilt_max > 0:
            self._tilt_floor(rng)
        self._start, goal = self._start_kind(rng, opts), ()
        if self._start != "upright":
            cands = [c for c in self._down_pool()[self._start]
                     if "side" not in opts or c[0] == opts["side"]]
            if not cands:
                raise ValueError(f"no {self._start!r} starts: the pool is empty")
            side, q, v, *goal = cands[int(rng.integers(len(cands)))]
            self.data.qpos[:], self.data.qvel[:] = q, v
        mujoco.mj_forward(self.model, self.data)
        self._p0 = self.data.qpos[:2].copy()
        self._psi = extract_state(self.data, self._p0).yaw
        # Seeded from TRUTH on purpose: the episode starts with the bike's
        # heading correct and the error accumulates from there, which is what a
        # power-on alignment gives you. `_raw_prev` must track whatever `step`
        # differences, or the first tick would inject the whole standing error
        # as one delta.
        self._raw_prev = self._psi
        self._place_ball(rng)

        self._steer = float(self.data.qpos[self._sj])
        self._prev_a = np.zeros(self.action_space.shape[0])
        self._step = 0
        self._track_sum = 0.0
        self._track_n = 0
        self._resample_step = 0
        # Seed from the MEASURED velocity, not zeros: engage_general has to do
        # the same ("hold what you are doing now"), and the two paths must
        # agree or a policy sees a startup transient in replay it never saw in
        # training.
        self._v_bar_w = self.data.qvel[:2].copy()
        # Wings start STOWED, and the integrator is seeded from the model so
        # replay (engage_general) can seed itself the same way.
        self._crank_off[:] = 0.0
        if self.crank_cfg:
            off = float(self.rand.get("crank_offset_deg", 0.0))
            if "crank_offset_deg" in opts:              # (left, right), an eval's
                self._crank_off[:] = np.deg2rad(opts["crank_offset_deg"])
            elif off > 0 and self.rand["enabled"]:
                self._crank_off[:] = np.deg2rad(rng.uniform(-off, off, 2))
        self._wing = self._crank_read() if (self.wings or self.swing) else 0.0
        if self.crank_cfg:
            at = float(self.data.qpos[self._wj])
            led = goal[0] - at if goal else 0.0      # the lift's own, mid-lift
            self.data.ctrl[self._aid["wings"]] = at + led
            self._wing += led
        self._down = self._start not in ("upright", "propped")
        self._falls = self._ups = self._blade_steps = self._still = 0
        self._down_steps = 0
        self._scrape_ep = 0.0
        # crank_side, latched from the roll. A propped or partway start is on
        # its blade already, so the centre keeps it there, as after a lift.
        self._side = side if self._start in ("propped", "partway") else 0
        self._t_up = None                  # first time up, from a start down [s]
        self._heat, self._tripped = 0.0, False
        self._style = 0.0                  # an episode starts with the bit off
        self._sample_command(rng, first=True)
        # Deterministic-eval override: a fixed command held for the episode.
        if "v_cmd" in opts or "psi_cmd_rel" in opts:
            v = np.asarray(opts.get("v_cmd", (0.0, 0.0)), float)
            self._psi_cmd = self._psi + float(opts.get("psi_cmd_rel", 0.0))
            c, s = np.cos(self._psi_cmd), np.sin(self._psi_cmd)
            self._v_cmd_w = np.array([c * v[0] - s * v[1],
                                      s * v[0] + c * v[1]])
            self._next_resample = 10 ** 9      # hold for the whole episode
        if "style" in opts and not self.obs_style:
            raise ValueError("options['style'] on an env without obs_style")
        if self.obs_style:
            # the eval's command replaced the drawn one: re-gate (and the
            # forced bit, if any, latches here)
            self._set_style(opts.get("style", self._style))
        for g in self._gearbox:
            g.reset(self.data)
        self._wing_touched = False
        if self._crank is not None:
            # Same battery as the steer: follow actuator_frac's draw.
            self._crank.set_supply(self._rand.supply_scale
                                   if self.rand["enabled"] else 1.0)
            if self.crank_cfg:
                self._crank.set_goal_current(self.crank_cfg["current"])
                band = self.rand.get("servo_strength")
                self._crank.strength = (float(rng.uniform(*band))
                                        if band and self.rand["enabled"] else 1.0)
            self._crank.reset(self.data)
        if self._drive is not None:
            # LAST, after every other draw, so the detent phase takes the one
            # extra number off the stream and nothing drawn above moves.
            self._drive.reset(self.data, rng)
            # Drive randomisation, BOTH OFF unless asked for, so a run can
            # add the drivetrain without adding variables. Absent keys draw
            # nothing, leaving the stream alone.
            #   drive_supply_randomize    the servo follows actuator_frac's
            #                             battery draw (steer always does)
            #   drive_friction_side_frac  each side's Coulomb friction x
            #                             U(1-f, 1+f), independently
            r = self.rand
            on = bool(r["enabled"])
            self._drive.set_supply(self._rand.supply_scale if on and bool(
                r.get("drive_supply_randomize", False)) else 1.0)
            side = float(r.get("drive_friction_side_frac", 0.0)) if on else 0.0
            self._drive.set_friction_scale(
                1.0 + rng.uniform(-side, side, 2) if side > 0.0 else (1.0, 1.0))
        obs, *_ = self._obs()
        return obs, {}

    def step(self, action):
        action = np.asarray(action, np.float32)
        if self.full and self.diff_fade[1] > self.diff_fade[0]:
            # Scale the ACTION, not only the command, so prev_action and the
            # smoothness term see what was applied. At full fade the channel
            # reads 0, which is what replay feeds back for a zero bound
            # (ActionBounds.normalize in drive.py).
            action = action.copy()
            action[2] *= self.diff_scale()
        scaled = scale_action(action, self.bounds)
        steer_rate, hub, diff = scaled[0], scaled[1], scaled[2]
        # Bounded to STEER_LEAD_MAX of the measured steer -- the same call
        # DriveController makes, so training and the bike integrate alike.
        self._steer = advance_target(self._steer, steer_rate, self.ctrl_dt,
                                     float(self.data.qpos[self._sj]))
        if self.crank_cfg:
            # A goal: bounds.wing_rate_max is its span [rad], or with `rate` its speed.
            self._side = crank_side(self._side, self._o_roll, self.crank_cfg)
            self._wing = crank_goal(scaled[3], self._side, self._crank_read(),
                                    self.wing_max, self.crank_cfg,
                                    self._wing, self.ctrl_dt)
        elif self.act_wings or self.act_swing:
            # A RATE integrated into a position target, exactly like steer,
            # because the wing servo is the same multi-turn XC330 in extended
            # position mode. UNLIKE steer it is clipped: the joint is limited,
            # and past ~96 deg the foot goes under the floor and jacks the
            # bike off its wheels instead of catching a fall.
            # THE CLIP IS THE MECHANISM DIFFERENCE. The mirrored pair only
            # ever deploys outward, so 0..cap is its whole reachable set. The
            # swing pair is signed: -cap..+cap, one wing down or the other,
            # and pinning its low end at 0 would leave a policy able to strike
            # and right on ONE SIDE ONLY -- which would not raise, it would
            # just quietly train half a bike.
            lo = -self._wing_cap() if self.swing else 0.0
            self._wing = float(np.clip(self._wing + scaled[3] * self.ctrl_dt,
                                       lo, self._wing_cap()))
        if not self.full:                       # feedforward: crawl balance
            s0 = extract_state(self.data, self._p0)
            diff = float(-self._K0[0] @ np.array(
                [s0.e_lat, s0.roll, 0, 0, s0.v_lat, s0.roll_rate, 0, 0]))
        a, b = mix(hub / self._r_rear, diff)
        self.data.ctrl[self._aid["drive_a"]] = a
        self.data.ctrl[self._aid["drive_b"]] = b
        self.data.ctrl[self._aid["steer"]] = self._steer
        if self.wings or self.swing:
            # Held at 0 (stowed) when the policy does not own the channel.
            # `or self.swing` added 2026-10-09: gated on the mirrored pair
            # alone, the swing actuator was never commanded in training, so
            # general_swing_rl and general_swing_open_rl trained with a 4th
            # action wired to nothing (replay, drive.py, did drive it).
            self.data.ctrl[self._aid["wings"]] = self._wing - self._crank_off_at(
                float(self.data.qpos[self._wj]))

        self.data.xfrc_applied[self._chassis, :] = 0.0
        if self.rand["enabled"] and self._np_random.random() < self.rand["disturb_prob"]:
            self.data.xfrc_applied[self._chassis, 1] = (
                self._np_random.uniform(-1, 1) * self.rand["disturb_force_N"])

        self._cu_sum = self._pw_sum = self._scrape_sum = 0.0
        for _k in range(self.substeps):
            if self._drive is not None:
                self._drive.pre_step(self.data)
            for g in self._gearbox:
                g.pre_step(self.data)
            if self._crank is not None:
                self._crank.pre_step(self.data)
            mujoco.mj_step(self.model, self.data)
            if self.crank_cfg:
                self._heat_step(self.model.opt.timestep)
            if self.w_power:
                self._pw_sum += self._power_share()
            if self.w_scrape:
                self._scrape_sum += self._scrape()
            if self.wing_touch_fails and self._wing_touches_floor():
                self._wing_touched = True
                break
            if self.w_copper:
                u = self.data.actuator_force[self._cu_ids] * self._cu_inv_stall
                self._cu_sum += float(u @ u)
            # TICK THE ESTIMATOR INSIDE THE SUBSTEP LOOP, not after it. It runs
            # at its own rate (100 Hz, the Pi's) while the policy is queried at
            # control_rate_hz (50), so there are two estimator ticks per policy
            # step -- and they have to see DIFFERENT physics. Ticking after the
            # loop would hand both the same `data`, which for the "counts"
            # encoder means the second one differences a shaft that has not
            # moved and reads zero.
            if self._steer_rate is not None:
                self._steer_rate.update(self.data, self.model.opt.timestep)
            if self._odo is not None:
                self._odo.update(self.data, self.model.opt.timestep)
            elif self._ahrs is not None:
                # No estimator to carry it, so the AHRS keeps its own clock --
                # the Pi's sense rate, not the 2000 Hz physics step.
                self._ahrs.tick(self.data, self.model.opt.timestep)
        # HEADING COMES FROM THE AHRS TOO. `self._psi` is the bike's own notion
        # of where it is pointing: it sets psi_err (obs 10-11) and rotates the
        # world velocity command into the body frame (obs 8-9). On hardware it
        # is the AHRS quaternion's yaw, so a yaw error belongs here.
        #
        # It was TRUTH until 2026-08-27, which made the yaw channel of the
        # error model unobservable -- ablating yaw at 1, 10 and 30 degrees gave
        # bit-identical eval results, which looked like "yaw does not affect
        # balance" and was really "yaw never reached the policy". Teleop did
        # not have the gap, because it swaps qpos[3:7] wholesale, so the two
        # paths disagreed as well.
        cur = extract_state(self.data, self._p0).yaw
        if self._ahrs is not None and self._ahrs._cache is not None:
            cur = rpy_from_quat(self._ahrs.latest("ahrs_quat"))[2]
        # Integrated as a DELTA, so an unbounded yaw drift accumulates into
        # psi exactly as it would on the bike rather than being wrapped away.
        self._psi += np.arctan2(np.sin(cur - self._raw_prev),
                                np.cos(cur - self._raw_prev))
        self._raw_prev = cur
        self._step += 1

        self._advance_vel_filter()
        # The action just applied becomes prev_action BEFORE the observation
        # is built, so the obs that picks the next action carries THIS one --
        # what drive._general_compute feeds on the bike. Until 2026-10-14 the
        # obs was built first and carried the action before this one: every
        # general policy trained one step staler than it replays (recorded on
        # v3_s0: obs[12:15] after step k == action k-1 exactly). `da` is
        # taken first so the smoothness term still prices a_k - a_{k-1}.
        da = action - self._prev_a
        self._prev_a = action
        obs, s, v_cl, v_ct, psi_err, vb_lon, vb_lat = self._obs()
        rw = self.rw
        # Tracked against the WINDOWED velocity, so an oscillatory gait is
        # scored on its time average rather than punished at every instant of
        # the oscillation. At vel_window_s = 0, vb_* IS s.v_* and this is the
        # instantaneous form bit for bit.
        # LONGITUDINAL ONLY WHEN THE LATERAL AXIS IS NOT OBSERVED. `vb_lat` is
        # the bike's TRUE lateral velocity, so with obs_zero_lat set the policy
        # was being charged (0 - v_lat_true)^2 every step for motion it cannot
        # see -- the exact thing general_spec forbids for v_bar and prev_action:
        # a reward may not depend on state the policy cannot observe.
        #
        # It is not a small tax. The bike balances by moving laterally, so
        # v_lat_true is never near zero, and r_vel is half the curriculum score
        # (`0.5 * (r_vel + r_head)`). Charged, it holds ep_score under
        # diff_thresh and the curriculum crawls instead of advancing -- observed
        # on the first general_rl_nolat run, 2026-08-26.
        lat_scored = 0.0 if self.zero_lat else 1.0
        v_err2 = (v_cl - vb_lon) ** 2 + lat_scored * (v_ct - vb_lat) ** 2
        v_err2_inst = (v_cl - s.v_lon) ** 2 + lat_scored * (v_ct - s.v_lat) ** 2
        # The FULL 2-D error, always, whatever is being scored. `vel_err` is how
        # policies get compared across runs (analysis/policy/chatter.py), so its
        # meaning must not change with a training flag -- otherwise a nolat
        # policy would look better than a crabbing one purely by measuring less.
        v_err2_full = (v_cl - s.v_lon) ** 2 + (v_ct - s.v_lat) ** 2
        self._scrape_ep += self._scrape_sum / self.substeps
        copper = self._cu_sum / self.substeps    # 0.0 whenever w_copper is
        r_vel = np.exp(-v_err2 / self.sigma_v ** 2)
        r_head = np.exp(-(psi_err / self.sigma_psi) ** 2)
        # The style term, on TRUTH like the rest (the truth yaw against the
        # truth latch). Only while the bit is on; a bonus, so the bit costs
        # nothing when it is 0 (a penalty-only form makes falling early
        # rational -- rl_general_v3.yaml's header).
        e_wheel = (wheel_err(s.yaw, float(self.data.qpos[self._sj]),
                             self._latch_true, self._rake) if self._style else 0.0)
        r_style = np.exp(-(e_wheel / self.sigma_style) ** 2)
        r_bit = self.w_style * self._style * r_style
        task = (rw["w_vel"] * r_vel
                + (rw["w_head"] * r_head * r_bit if self.style_form == "mult" else r_bit)
                + rw["w_head"] * r_head
                + rw["w_alive"]
                - rw["w_upright"] * s.roll ** 2)
        up = 1.0
        if self.fall_continues:
            # SCALED BY HOW UPRIGHT IT IS: 1 to upright_fade_deg[0], so riding
            # and a prop earn exactly the reward they always did, and 0 from
            # [1]. Without it a bike on its side under a hold command scores
            # full marks for speed, and heading if it fell straight. The
            # upright cost fades with the rest: left on, lying costs 0.8 a
            # step, and tripping the crank to end the episode would pay.
            up = float(np.clip((self.fade[1] - abs(s.roll))
                               / (self.fade[1] - self.fade[0]), 0.0, 1.0))
            task *= up
        reward = (task
                  # Pitch was FREE until now: w_upright prices roll and
                  # nothing priced pitch, so a wheelie cost the policy
                  # nothing. Measured on general_rl_glide_og, the front wheel
                  # reaches 79 mm of clearance at 23 deg nose-up under a plain
                  # accelerate command (analysis/policy/liftoff.py). Same quadratic
                  # form as w_upright; 0.0 by default, so every config that
                  # predates it is unchanged.
                  - rw.get("w_pitch", 0.0) * s.pitch ** 2
                  # Hub magnitude, faded out with commanded speed: full charge
                  # at a hold command, nothing at v_max. `action` is the
                  # NORMALISED action, as w_effort above uses it, so the term
                  # is in [0, 1] before weighting. v_max 0 (the hold-only
                  # diagnostic configs) means every command is a hold, so the
                  # fade is 1.0 throughout rather than a division by zero.
                  - (self.w_hub_idle * action[1] ** 2
                     * self._idle_frac(np.hypot(s.v_lon, s.v_lat))
                     if self.full and self.w_hub_idle else 0.0)
                  # Copper loss, faded like the hub term -- see __init__.
                  - (self.w_copper * copper
                     * self._idle_frac(np.hypot(s.v_lon, s.v_lat))
                     if self.w_copper else 0.0)
                  # Wing deployment, normalised by the allowed range so the
                  # term is in [0, 1], and RAMPED with the curriculum: cheap
                  # at difficulty 0 so the wings work as training wheels while
                  # the policy learns to track, expensive at difficulty 1 so
                  # it has to give them up.
                  #
                  # The late weight is set by arithmetic, not taste. Over a
                  # 750-step episode a 0.5 s save is ~25 steps of full deploy,
                  # and it buys back `penalty_fall` (50). So the late weight
                  # must satisfy 25*w < 50 (a genuine save still pays) and
                  # 750*w >> 50 (living on them does not): w in [0.2, 2.0].
                  # The first wings run used a flat 0.05, which costs 38 over
                  # a whole episode against a 50-point fall -- so riding the
                  # wings permanently was simply cheaper than balancing, and
                  # the policy did exactly that (forcing them stowed made it
                  # fall in 20 of 20 eval episodes).
                  - (self._w_wing_now()
                     * (self._wing / max(self.wing_max, 1e-9)) ** 2  # static cap: normalising by the scheduled one would divide by ~0
                     if (self.wings or self.swing) else 0.0)
                  - self.w_power * self._pw_sum / self.substeps
                  - self.w_scrape * up * self._scrape_sum / self.substeps
                  - (self.w_held * self._held(s) if self.w_held else 0.0)
                  - rw["w_effort"] * float(action @ action)
                  # Per-channel: w_smooth may be one number (broadcast, the
                  # historical behaviour) or one per action channel.
                  - float(da @ (self.w_smooth * da)))
        # Curriculum score, NOT the reward. After a command step change the
        # filter takes ~vel_window_s to flush, so r_vel is depressed for that
        # long no matter what the policy does. `track` gates
        # _advance_curriculum, and the lateral command envelope scales with
        # difficulty -- so charging the policy for the flush would stall the
        # curriculum, keep the crab command shut, and make the whole windowed
        # experiment quietly do nothing. Exclude the transient here only; the
        # reward above still pays it, because it is real tracking error.
        # settle_steps is 0 when the window is off, so this is exactly the
        # old `_track_sum / _step`.
        if self._step - self._resample_step >= self._settle_steps:
            self._track_sum += 0.5 * (r_vel + r_head) * up
            self._track_n += 1

        broken = not np.all(np.isfinite(self.data.qpos))
        fell = abs(s.roll) > self.fall or self._wing_touched or broken
        terminated = False
        if self.fall_continues:
            if self._track_down(s):
                reward -= rw["penalty_fall"]
            fell = self._falls > 0 or broken     # at any time this episode
            if self._tripped:
                reward -= rw["penalty_overload"]
            terminated = self._tripped or broken
        elif fell:
            reward -= rw["penalty_fall"]
            terminated = True
        truncated = self._step >= self.max_steps or self._down_steps >= self.down_max

        # Live command: step-change resample (never a ramp).
        if not (terminated or truncated) and self._step >= self._next_resample:
            self._sample_command(self._np_random)

        track = self._track_sum / max(1, self._track_n)
        if terminated or truncated:
            # Through falls, `track` already pays only for time upright.
            lost = (terminated or self._down_steps >= self.down_max
                    if self.fall_continues else fell)
            self._advance_curriculum(0.0 if lost else track)
        return obs, float(reward), terminated, truncated, {
            "track": float(track),
            # `vel_err` stays the INSTANTANEOUS error so the metrics blocks in
            # existing moves/*.yaml remain comparable; `vel_err_win` is the
            # one the reward actually argues over. Identical when the window
            # is off.
            # Comparable across every policy: both axes, always.
            "vel_err": float(np.sqrt(v_err2_full)),
            # What this policy is actually optimised against. Equal to vel_err
            # unless obs_zero_lat is set, in which case it is longitudinal only.
            "vel_err_scored": float(np.sqrt(v_err2_inst)),
            "vel_err_win": float(np.sqrt(v_err2)),
            "v_bar_lon": float(vb_lon), "v_bar_lat": float(vb_lat),
            "pitch_deg": float(np.degrees(s.pitch)),
            "wing_deg": (float(np.degrees(self._wing))
                         if (self.wings or self.swing) else 0.0),
            "head_err_deg": float(np.degrees(abs(psi_err))),
            "style": float(self._style),
            "wheel_err_deg": float(np.degrees(e_wheel)),
            "difficulty": float(self._diff),
            "diff_scale": self.diff_scale(),
            # Mean sum (tau/tau_stall)^2 over this step's substeps; 0.0 unless
            # w_copper is set, because it is only accumulated then.
            "copper": float(copper),
            "fell": bool(fell),
            "wing_touch": bool(self._wing_touched),
            # No task "success" for an always-on controller: surviving the
            # episode while tracking well is the whole objective. Through
            # falls: being up now, inside up_deg.
            "success": bool(self._is_up(s) if self.fall_continues else not fell),
            "is_success": bool(self._is_up(s) if self.fall_continues else not fell),
            **({"start": self._start, "down": bool(self._down),
                "falls": self._falls, "ups": self._ups, "t_up": self._t_up,
                "overload": bool(self._tripped),
                "blade_frac": self._blade_steps / self._step,
                "scrape": self._scrape_ep / self._step}      # 0 unless w_scrape
               if self.fall_continues else {})}


def make_env(params=None, rl_cfg=None, seed=None):
    """Thunk for SB3 vectorized env constructors."""
    def _thunk():
        return GeneralEnv(params, rl_cfg, seed)
    return _thunk
