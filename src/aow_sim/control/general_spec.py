"""Shared observation/action spec for the GENERAL command-conditioned policy
— dependency-free (numpy).

The single definition of what the general policy sees and does, imported by:
  - control/general_env.py  (the gymnasium training env; needs gymnasium)
  - control/drive.py        (replaying the policy in the controller)

Unlike the move specs (flick/ball/pivot), this one describes an **always-on**
controller, and that forces three differences:

  1. NO `phase`. Every move spec carries `phase = step/max_episode` because
     the move is finite-horizon. A policy that knows "time until my horizon
     ends" cannot run indefinitely, so the general obs is *stationary*:
     identical physical state + identical command -> identical obs, whenever
     it occurs.
  2. NO episode-start frame. The moves measure e_lat/e_line/hold against a
     snapshot taken when the move was commanded (_p0, _yaw0, theta0, _pf0).
     Here every error is measured against the LIVE command, so there is no
     drifting reference and no maneuver boundary. This survives `v_bar`
     below: nothing integrates the COMMAND into a setpoint. What is filtered
     is the bike's own measured velocity.
  3. The command is part of the observation and changes mid-episode.

OPTIONAL WINDOWED VELOCITY (`v_bar`, obs entries 15-16). The differential is
the only actuator for both roll balance and lateral crawl, and under a pure
hold command it is already p95-saturated by balance alone -- so a sustained
pure crab is not physically available at standstill. The only manoeuvre that
produces net lateral motion is an oscillatory wriggle (fore/aft oscillation
against a steering pattern), and instantaneous velocity tracking scores every
instant of that oscillation as error: measured, a perfect wriggle above
0.21 m/s of fore/aft amplitude scores WORSE than standing still. The reward
therefore forbids the one manoeuvre that can satisfy a lateral command.

`v_bar` is a first-order low-pass of the bike's world-frame ground velocity,
rotated into the body frame, which makes the gait's TIME AVERAGE the tracked
quantity. It is in the OBSERVATION and not merely the reward because a reward
may not depend on state the policy cannot see -- the same argument that put
`prev_action` here.

The heading term is deliberately NOT filtered. Heading is position-like, and
an averaged heading error would license the bike to spin as long as it
averaged out.

WIDTH IS A PROPERTY OF THE POLICY, not of this module. `vel_window_s` rides
in the move yaml beside `v_lat_frac` (control/flick.py), so a policy trained
without it still loads and replays unchanged:
  window <= 0  -> OBS_DIM (15), and the reward is the instantaneous one
                  bit for bit -- alpha is exactly 1.0, so v_bar IS v.
  window >  0  -> OBS_DIM_WINDOWED (17), v_bar appended.
The 15-entry layout is a strict PREFIX of the 17-entry one, so every
positional index into an observation stays valid across both.

Command parameterization — a velocity VECTOR, not (course, speed) polar.
Course is undefined at zero speed and flips discontinuously on reverse, so a
polar command would be singular at exactly the two most common operator
inputs ("stop", "back up"). Commanding a velocity vector rotated into the
current body frame makes stop = (0, 0), reverse = (-v, 0), and a hard course
reversal a continuous path through the origin of command space. Because the
rear omni wheel decouples travel direction from heading, the lateral
component is physically meaningful: (v_cmd_lat != 0 with psi_err held) is a
crab, and (v_cmd held while psi_cmd sweeps) is exactly the pivot move.

Heading wraps mod 2*pi (the chassis has a front). Steer wraps mod pi and is
carried as sin/cos(2*delta): the wheel is front-back symmetric, so this is
both winding-invariant (any multi-turn angle encodes identically to its
wrapped equivalent) and smooth through pi. That means the general policy can
consume raw multi-turn qpos with no pi-park rebasing — see control/steer.py.

`prev_action` is fed back deliberately: the reward penalizes
w_smooth*|a - a_prev|^2, and in the move specs a_prev is NOT observable, so
the policy is asked to minimize something it cannot see. Feeding it back
makes that objective well-posed. w_smooth may be one weight or one per action
channel (general_env._per_channel): the three channels are not
interchangeable, since `diff` is the one that catches roll and it declines to
smooth at a price the other two accept.

Action is the same three channels as every other move (steer rate, hub speed,
rear differential), so ActionBounds/scale_action are reused from flick_spec
rather than duplicated. ACT_DIM stays 3 and is the SHARED contract.

OPTIONAL WING CHANNEL (`act_wings`). The self-righting wing pair can be given
to the general policy as a FOURTH channel, appended so the move layout is
untouched: `scale_action` returns four values only when handed four, and
`ActionBounds.wing_rate_max` defaults to 0. Like the observation blocks this
is off unless asked for, and it is an EXPERIMENT -- the wings are still
"analysis only, nothing decided, nothing ordered" (docs/plans/self-righting.md)
and the policy has never seen one.

The wing action is a RATE integrated into a position target, exactly like
steer, because the real wing servo is a multi-turn XC330 in extended-position
mode just as the steering one is. Unlike steer it must be CLIPPED, because
`wing_right_joint` is limited: measured on the model, the deployed foot is
still 11 mm clear of the floor at 90 deg but 15 mm BELOW it at the full
105 deg stroke, so a command above ~96 deg jacks an upright bike off its
wheels. 90 deg is the cap that keeps the wings a fall-catcher rather than a
jack; the full stroke stays reserved for control/righting.py.
"""

from __future__ import annotations

import numpy as np

# Re-export so env + replay import the action contract from one place.
from .flick_spec import ActionBounds, scale_action  # noqa: F401
from .steer import wrap_pi  # noqa: F401
from .crank_lead import lead_goal

OBS_DIM = 15            # no optional blocks (the original spec)
OBS_DIM_WINDOWED = 17   # ...plus v_bar_lon, v_bar_lat
ACT_DIM = 3   # [steer_rate, hub, diff]; feedforward mode uses only [0:2]

# Optional observation blocks, in APPEND ORDER. Each is a (flag, names) pair;
# the base 15 stay a prefix of every layout, so positional indices into the
# base never move.
_OPTIONAL_BLOCKS = (
    ("vel_window", ("v_bar_lon", "v_bar_lat")),
    ("obs_pitch", ("pitch", "pitch_rate")),
    ("obs_wings", ("wing_angle", "wing_rate")),
    ("obs_swing", ("swing_angle", "swing_rate")),
    ("obs_style", ("style", "sin_wheel_err", "cos_wheel_err")),
    ("obs_detent", ("sin_detent", "cos_detent", "diff_rate")),
    ("obs_prev_swing", ("prev_swing", "swing_lead")),
)


# One home for the layout, so nothing has to re-derive it from index
# literals. The first OBS_DIM entries are the un-windowed observation.
OBS_NAMES_BASE = (
    "roll", "roll_rate", "yaw_rate",
    "sin2steer", "cos2steer", "steer_rate",
    "v_lon", "v_lat",
    "v_cmd_lon", "v_cmd_lat",
    "sin_psi_err", "cos_psi_err",
    "prev_steer_rate", "prev_hub", "prev_diff",
)
OBS_NAMES = OBS_NAMES_BASE + ("v_bar_lon", "v_bar_lat", "pitch", "pitch_rate",
                              "wing_angle", "wing_rate",
                              "swing_angle", "swing_rate",
                              "style", "sin_wheel_err", "cos_wheel_err",
                              "sin_detent", "cos_detent", "diff_rate",
                              "prev_swing", "swing_lead")
# Sign under the sagittal mirror. A filter is linear and time-invariant, so a
# filtered quantity mirrors exactly like its source: v_bar_lon follows v_lon
# (+1), v_bar_lat follows v_lat (-1). Getting these wrong does not raise --
# it silently corrupts every handedness number in
# analysis/policy/mirror_equivariance.py, which is why they live here and not there.
OBS_MIRROR_PARITY = np.array([
    -1, -1, -1,        # roll, roll_rate, yaw_rate
    -1, +1, -1,        # sin2steer, cos2steer, steer_rate
    +1, -1,            # v_lon, v_lat
    +1, -1,            # v_cmd_lon, v_cmd_lat
    -1, +1,            # sin psi_err, cos psi_err
    -1, +1, -1,        # prev_action [steer_rate, hub, diff]
    +1, -1,            # v_bar_lon, v_bar_lat
    +1, +1,            # pitch, pitch_rate -- SAGITTAL, so the mirror leaves
                       #   them alone, unlike roll and yaw which flip
    +1, +1,            # wing_angle, wing_rate -- also +1, and NOT obvious.
                       #   The wing pair is driven by ONE actuator through an
                       #   equality with mirror = -1 (build_model _add_wings),
                       #   so left = -right and every reachable wing state is
                       #   symmetric: the single observed DoF is mirror-
                       #   INVARIANT. This holds ONLY because the pair is
                       #   constrained. Independently actuated wings would be
                       #   a mirror-ANTISYMMETRIC PAIR, which a flat sign
                       #   vector cannot express -- it negates but does not
                       #   permute -- and mirror_equivariance would need a
                       #   permutation instead.
    -1, -1,            # swing_angle, swing_rate -- THE OPPOSITE SIGN, and for
                       #   exactly the reason the block above warns about. The
                       #   swing pair (build_model _add_swing_wings) uses
                       #   mirror = +1, so left = +right: one wing goes down as
                       #   the other comes up, and mirroring the bike maps the
                       #   observed angle to its negative. The pair is still
                       #   CONSTRAINED to one DoF, so a flat sign vector is
                       #   enough -- it needs a negation, not a permutation --
                       #   but it must be -1. Copying the wings' +1 here would
                       #   not raise; it would silently make every handedness
                       #   number in analysis/policy/mirror_equivariance.py wrong, on
                       #   a mechanism whose whole job is to be side-dependent.
    +1,                # style -- a mode bit (0/1, a knob later), not a
                       #   direction: the mirrored bike is asked the same thing.
    -1, +1,            # sin/cos wheel_err -- a yaw-like angle, like psi_err
    -1, +1, -1,        # sin/cos detent, diff_rate -- ring-vs-hub is the diff's
                       #   angle, so it flips as prev_diff does; the angle is
                       #   measured from the flip, so its cos is even
    -1, -1,            # prev_swing, swing_lead -- signed like the crank's angle
], dtype=float)
assert len(OBS_NAMES) == len(OBS_MIRROR_PARITY)
assert len(OBS_NAMES_BASE) == OBS_DIM


def obs_layout(vel_window_s: float = 0.0, obs_pitch: bool = False,
               obs_wings: bool = False, obs_swing: bool = False,
               obs_style: bool = False, obs_detent: bool = False,
               obs_prev_swing: bool = False) -> tuple:
    """The exact entry names this feature combination produces.

    WIDTH ALONE IS AMBIGUOUS and must not be used as the contract. With two
    optional 2-entry blocks, a velocity-windowed policy and a pitch-observing
    policy are BOTH 17 wide with completely different layouts, and a width
    check would load either as the other and feed the net nonsense without
    raising. So the layout is recorded in the move yaml and compared
    element-wise -- see control/drive.py engage_general.
    """
    on = {"vel_window": float(vel_window_s) > 0.0,
          "obs_pitch": bool(obs_pitch),
          "obs_wings": bool(obs_wings),
          "obs_swing": bool(obs_swing),
          "obs_style": bool(obs_style),
          "obs_detent": bool(obs_detent),
          "obs_prev_swing": bool(obs_prev_swing)}
    names = list(OBS_NAMES_BASE)
    for flag, block in _OPTIONAL_BLOCKS:
        if on[flag]:
            names.extend(block)
    return tuple(names)


RIGHTING_MODULES = ("v2", "v1", "none")


def righting_module_for(env: dict) -> str:
    """Which righting module an env config flies (GeneralEnv's
    `righting_module`): `v2` the bike's own (the default), `v1` the earlier
    four-bar, `none` wingless. A config that predates the key and sets
    `swing_linkage` meant V1; the mirrored `wings` and the geared `swing`
    replace the module, so they read `none`."""
    link = bool(env.get("swing_linkage", False))
    if (env.get("obs_wings") or env.get("act_wings")
            or ((env.get("obs_swing") or env.get("act_swing")) and not link)):
        return "none"
    mod = str(env.get("righting_module", "v1" if link else "v2"))
    if mod not in RIGHTING_MODULES:
        raise ValueError(f"righting_module: one of {RIGHTING_MODULES}, "
                         f"got {mod!r}")
    return mod


def policy_flags(pol) -> dict:
    """The optional-block flags a loaded policy declares, with defaults.

    ONE place that maps a policy object to flags. Every call site that
    re-derived this by hand has eventually forgotten a block: `env_for` missed
    obs_pitch (built a 17-wide env for a 19-wide policy), and the shipped-
    policy guard missed it again and then missed obs_wings. Adding a block
    should require editing `_OPTIONAL_BLOCKS` and this function, and nothing
    else.
    """
    return {"vel_window_s": float(getattr(pol, "vel_window_s", 0.0)),
            "obs_pitch": bool(getattr(pol, "obs_pitch", False)),
            "obs_wings": bool(getattr(pol, "obs_wings", False)),
            "obs_swing": bool(getattr(pol, "obs_swing", False)),
            "obs_style": bool(getattr(pol, "obs_style", False)),
            "obs_detent": bool(getattr(pol, "obs_detent", False)),
            "obs_prev_swing": bool(getattr(pol, "obs_prev_swing", False))}


def policy_env_overrides(pol) -> dict:
    """Every env setting a loaded policy pins, as a `cfg["env"]` overlay.

    `policy_flags` covers the OBSERVATION blocks; this adds the ACTION-side and
    cap settings, so building an env that matches a policy is one call instead
    of a hand-written dict at each call site. There were three such dicts
    (analysis/policy/rsa_policies.env_for and two in analysis/contact/wheel_slowmo), each
    listing `act_wings` and `wing_max_deg` by hand, and when `act_swing` was
    added all three silently kept building a 3-action env for a 4-action
    policy -- the obs width matched, so nothing raised.

    Same rule as policy_flags: adding a channel should mean editing
    `_OPTIONAL_BLOCKS`, `policy_flags` and this function, and nothing else.

    `obs_zero_lat` and `obs_odometry` are carried here rather than in
    `policy_flags` because they DO NOT CHANGE THE WIDTH -- `policy_flags` feeds
    `obs_layout`, which is the width/name contract, and neither flag has a name
    in it. That is exactly why they have to be listed SOMEWHERE explicit: a
    mismatch on either one builds an env whose observation is the right shape
    and the wrong signal, so nothing raises and the numbers are simply wrong.
    A `nolat` policy evaluated without the flag is handed the lateral velocity
    it was trained never to see; an `odo` policy evaluated without it is handed
    MuJoCo truth instead of the onboard estimate, i.e. a cleaner signal than it
    ever trained on, and scores better than it deserves.

    `ahrs_level`, `ahrs_tau_s` and `ahrs_channels` are here for exactly that
    reason, and were MISSING until 2026-09-11 -- the failure this docstring
    already described, on the sensor it did not list. The AHRS corrupts roll,
    roll_rate and yaw_rate IN PLACE, so the width is untouched and the
    observation is the right shape with the wrong signal. Every script that
    built an env through `analysis/policy/rsa_policies.env_for` and did not patch the
    cfg itself therefore evaluated `general_rl_odo_ahrs` -- a policy NAMED for
    the AHRS -- on MuJoCo attitude. Measured on the 20-command grid, the gain
    from dropping the error model is +0.019 of score for `general_rl_odo_ahrs`
    (inside the seed noise floor) and +0.080 for
    `general_rl_cmd_curriculum2b` (four times it).

    PRECEDENCE, because there is a real choice here and the wrong one is
    silent. These overrides WIN over `cfg["env"]`, so a script cannot select a
    sensor mode by patching the config -- an AHRS policy would simply override
    it back. A caller that wants to force a mode sets the field ON THE POLICY,
    which is how `--encoder` has always worked (`pol.odometry_encoder = ...` in
    chatter.py, per_command.py and four others). Keeping one rule for both
    sensors is the point: two rules is how this bug survived a docstring
    written to prevent it.
    """
    # Local import: general_spec is on the numpy-only replay path (see
    # tests/test_hw_no_mujoco.py) and this is the one constant it needs from a
    # simulation module. `general_env` defers the same import for the same
    # reason.
    from ..sim_ahrs import TAU_ORIENT_S
    return dict(policy_flags(pol),
                act_wings=bool(getattr(pol, "act_wings", False)),
                act_swing=bool(getattr(pol, "act_swing", False)),
                obs_swing=bool(getattr(pol, "obs_swing", False)),
                obs_zero_lat=bool(getattr(pol, "obs_zero_lat", False)),
                obs_odometry=bool(getattr(pol, "obs_odometry", False)),
                odometry_encoder=str(getattr(pol, "odometry_encoder", "ideal")),
                steer_rate_encoder=str(getattr(pol, "steer_rate_encoder", "joint")),
                # "none" default so every policy exported before the field
                # existed rebuilds the env it was evaluated in, bit for bit.
                ahrs_level=str(getattr(pol, "ahrs_level", "none")),
                ahrs_tau_s=float(getattr(pol, "ahrs_tau_s", TAU_ORIENT_S)),
                ahrs_channels=str(getattr(pol, "ahrs_channels", "both")),
                wing_max_deg=float(getattr(pol, "wing_max_deg", 90.0)),
                swing_linkage=bool(getattr(pol, "swing_linkage", False)),
                # The module it TRAINED on: "none" for every export before
                # 2026-10-09, so a replay rebuilds its own training bike.
                righting_module=str(getattr(pol, "righting_module", "none")),
                righting_rigid=bool(getattr(pol, "righting_rigid", False)),
                swing_tip_mass_kg=float(getattr(pol, "swing_tip_mass_kg", 0.0)),
                wing_touch_fails=bool(getattr(pol, "wing_touch_fails", False)),
                # The crank driven as a goal (crank_goal): its 4th action means
                # an ANGLE, not a rate, and the layout cannot tell. None: a rate.
                crank=getattr(pol, "crank", None),
                # The plant, not a sensor, but the same invisible failure: an
                # env built without it runs a detailed-drivetrain policy on the
                # ideal drives. None = ideal, every export before 2026-09-14.
                drivetrain_model=getattr(pol, "drivetrain_model", None),
                # Its wheel play. None leaves the caller's params alone (no
                # play unless it put some there, as run_vs_sim --set does),
                # so a policy trained without play can be judged with it.
                wheel_play=getattr(pol, "wheel_play", None),
                # Its floor: None leaves the caller's, like the play.
                floor=getattr(pol, "floor", None))


def obs_layout_for(pol) -> tuple:
    """`obs_layout` for a loaded policy -- the contract replay checks against."""
    return obs_layout(**policy_flags(pol))


def obs_dim_for(vel_window_s: float = 0.0, obs_pitch: bool = False,
                obs_wings: bool = False, obs_swing: bool = False,
                obs_style: bool = False, obs_detent: bool = False,
                obs_prev_swing: bool = False) -> int:
    """Observation width implied by a policy's feature flags.

    Prefer `obs_layout()` for the CONTRACT -- width collides (see its
    docstring). This stays for sizing an array.
    """
    return len(obs_layout(vel_window_s, obs_pitch, obs_wings, obs_swing,
                          obs_style, obs_detent, obs_prev_swing))


def act_dim_for(act_wings: bool = False, act_swing: bool = False) -> int:
    """Action width. ACT_DIM (3) stays the SHARED contract with flick/ball/
    pivot; the wing channel is a general-policy-only fourth entry, appended so
    the move layout is untouched."""
    # The two mechanisms are ALTERNATIVES, never both -- build_spec refuses to
    # build them together -- so they share the one appended channel rather than
    # each claiming their own. What differs is the CLIP, not the width: the
    # mirrored pair only deploys outward (0..cap) while the swing pair is
    # signed (-cap..+cap), which is what lets a policy choose a side.
    return ACT_DIM + (1 if (act_wings or act_swing) else 0)


def crank_side(side: int, roll: float, cfg: dict) -> int:
    """Which way crank_goal's centre points: +1 over on the right, -1 left, 0
    riding. LATCHED: past `over_deg` of roll it is that side, and it stays
    that side until the bike is within `clear_deg` of upright or past it, so a
    lift carries on to the prop and stays there (4-6 deg in the sim). Faded on the roll instead (the first version, 15 to 25 deg) the goal
    came back down as the bike came up, and it hung at 19-24 deg on a
    half-raised blade (smoke run, 2026-12-07).

    `rate: true` has no centre, so this is always 0 (crank_goal). `over_deg` then
    only says "down" to run_bike's CrankWatch, and `center_deg` where the lead
    has eased to `lead_end_deg`."""
    if cfg.get("rate"):
        return 0
    if abs(roll) > np.deg2rad(cfg["over_deg"]):
        return 1 if roll > 0 else -1
    return 0 if side * roll < np.deg2rad(cfg["clear_deg"]) else int(side)


def crank_goal(offset: float, side: int, crank: float, stroke: float,
               cfg: dict, last: float = 0.0, dt: float = 0.0) -> float:
    """The righting crank's goal [rad] for a policy that DRIVES IT AS A GOAL
    (the move's `crank:` block, GeneralEnv `crank`), shared by training and
    replay. `offset` is the 4th action [rad], `side` is crank_side's.

    THE ACTION IS AN OFFSET FROM A CENTRE (but see `rate` below): stow while riding, `center_deg`
    toward the side the bike is on once it is over. So a zero action already
    puts the blade down on a falling bike and lifts a lying one, and an
    untrained policy explores around a get-up instead of around a stowed
    crank. righting_spec centres its own goal on 110 deg for the same reason: a
    first version centred on stow got up in 0 of 80 random episodes and its run
    learned to lie still. `offset` spans the whole stroke, so the policy can
    always ask for another angle, stow included.

    `lead_deg` keeps the goal that close to the crank (crank_lead.lead_goal),
    and the lead IS the pull (~31 mA a degree). Going out it shrinks from
    `ease_from_deg` of crank to `lead_end_deg` at `center_deg`, as the bike's
    scripted lift eases (run_bike LIFT_EASE_DEG): at the full lead a strong
    servo throws the bike over the top, here as on the bike. Coming back in it
    does not.
    Sign: +roll is over on the right, and +crank puts the right blade down.

    `rate: true` (2026-12-07): THE ACTION MOVES THE GOAL, at `offset` [rad/s] for
    `dt` from `last`, the goal this returned before, as the steer's action moves
    its target. The centre above changed what the action meant by 110 deg at a
    roll the policy was not told about, for exploration's sake alone. With a rate
    a zero action leaves the blade where it is, so a bike standing on one keeps
    standing, and random actions walk the goal instead of throwing it about (18-21
    deg a step, under which slapping the floor is what pays). Tried first: the
    action as the goal's angle outright. Random ones average to stow, which pulls
    the blade from under a standing bike, and 1.5M steps learned to lie still."""
    goal = (last + offset * dt if cfg.get("rate")
            else side * np.deg2rad(cfg["center_deg"]) + offset)
    goal = min(stroke, max(-stroke, goal))
    lead = cfg["lead_deg"]
    if (goal - crank) * crank > 0:                      # further out
        f = (np.rad2deg(abs(crank)) - cfg["ease_from_deg"]) / (
            cfg["center_deg"] - cfg["ease_from_deg"])
        lead += (cfg["lead_end_deg"] - lead) * min(1.0, max(0.0, f))
    return float(lead_goal(goal, crank, np.deg2rad(lead)))


def vel_filter_alpha(dt: float, window_s: float) -> float:
    """Per-tick blend factor of the first-order low-pass on measured velocity.

    `1 - exp(-dt/tau)` rather than `dt/tau` so the CONTINUOUS time constant is
    identical whether the filter is stepped at the env's 50 Hz or the
    controller's rate -- the 200 Hz version is then a finer sampling of the
    same filter, not a different one.

    Returns exactly 1.0 for a non-positive window, which is what makes the
    un-windowed path bit-for-bit identical: v_bar <- v_bar + 1.0*(v - v_bar)
    is v, with no epsilon anywhere.
    """
    w = float(window_s)
    if w <= 0.0:
        return 1.0
    return float(1.0 - np.exp(-float(dt) / w))


def vel_filter_step(v_bar_w, v_w, alpha: float) -> np.ndarray:
    """Advance the low-pass one tick. Both arguments are WORLD frame.

    Filtering in world and rotating at read time is deliberate: an EMA of the
    body-frame components would let a gait that yaws +-15 deg corrupt its own
    average, since the frame the average is taken in would itself be swinging.
    """
    v_bar_w = np.asarray(v_bar_w, dtype=float)
    return v_bar_w + alpha * (np.asarray(v_w, dtype=float)[:2] - v_bar_w)


def build_obs(roll, roll_rate, yaw_rate, steer, steer_rate, v_lon, v_lat,
              v_cmd_lon, v_cmd_lat, psi_err, prev_action,
              v_bar=None, pitch=None, wings=None,
              zero_lat=False, style=None, detent=None,
              swing_lead=None) -> np.ndarray:
    """Assemble the observation vector (length OBS_DIM, or OBS_DIM_WINDOWED
    when `v_bar` is given).

    All quantities are instantaneous state or live command — nothing here
    depends on elapsed time or on when the policy was engaged.

    roll/roll_rate : chassis lean [rad, rad/s].
    yaw_rate       : chassis yaw rate [rad/s] (qvel[5]).
    steer          : front steer joint angle [rad, any winding] -> sin/cos(2x).
    steer_rate     : steer joint velocity [rad/s]; the action integrates a
                     steer RATE, so its derivative belongs in the state (the
                     LQR has always used it; no move spec did).
    v_lon/v_lat    : measured body-frame velocity [m/s].
    v_cmd_lon/lat  : COMMANDED velocity, rotated into the current body frame
                     [m/s]. Body-frame so the obs is yaw-equivariant.
    psi_err        : wrap_pi(psi_cmd - psi) [rad] -> sin/cos, mod 2*pi.
    prev_action    : the previous normalized action (length ACT_DIM).
    v_bar          : (v_bar_lon, v_bar_lat) [m/s], the low-passed measured
                     velocity ALREADY rotated into the body frame, or None for
                     a policy trained without a velocity window. Appended, so
                     the un-windowed layout stays a prefix of this one.
    pitch          : (pitch, pitch_rate) [rad, rad/s], +ve = NOSE UP, or None
                     for a policy that does not observe pitch. Present so the
                     w_pitch penalty is not charged against a state the policy
                     cannot see -- the same argument that put prev_action in.
                     Both come off the AHRS on hardware.
    zero_lat       : force the MEASURED lateral entry to 0. The SLOT STAYS, so
                     OBS_DIM is unchanged and every existing policy still
                     loads -- a value change, not a layout change, which is why
                     `obs_dim_for` and `obs_layout` do not know about it.

                     WHY IT EXISTS. v_lat has no sensor on the bike; it is
                     reconstructed through the driven rear wheel, which slips,
                     and a policy trained on truth FALLS when handed that
                     estimate -- measured 2026-08-26, every regime. But v_lat is
                     95% linearly predictable from the other nine entries (16.2
                     mm/s residual against the estimator's 42), and nearly all
                     of that information sits in yaw_rate and roll_rate, which
                     come straight off the gyro and touch no slipping surface.
                     A policy can infer it better than we can measure it, so
                     train with this set and there is nothing to estimate.

                     Pair it with `v_lat_frac: 0.0`. Showing no lateral velocity
                     while still rewarding lateral commands would charge the
                     policy for a state it cannot see -- the same argument that
                     put prev_action and pitch in the observation.
    wings          : (wing_angle, wing_rate) [rad, rad/s] of `wing_right_joint`
                     -- the driven wing; the other is mirrored onto it by an
                     equality. None for a policy that does not observe them.
                     Position and velocity are what the servo measures;
                     current is deliberately NOT observed (a noisy, lagged
                     torque proxy with no sim counterpart).
    style          : (bit, wheel_err) for a policy with the STYLE BIT, or
                     None -- see `wheel_err`. The bit is a command (the
                     operator's); wheel_err [rad] is the front wheel's world
                     heading minus where it was when the bit came on, 0 while
                     it is off. Appended as bit, sin, cos.
    detent         : (angle, diff_rate) for a policy that observes the
                     differential's detent, or None -- see `detent_angle`.
                     angle [rad] is ring-vs-hub from the sawtooth's flip in
                     units of one notch (2 pi = 7.5 deg); diff_rate is the
                     MEASURED diff, input_a - input_b rate [rad/s] (the diff
                     action's own definition, balance.mix) from the
                     differenced encoders, over diff_max, so it reads in
                     prev_diff's units. Appended as sin, cos, rate.
    swing_lead     : append what the crank was last told, or None: its previous
                     action, in [-1, 1] as [12:15] have the other three's, and
                     this, its goal minus its measured angle [rad], which is the
                     pull. Until 2026-12-07 the crank's was the one action the
                     policy was charged for changing (w_smooth) and not shown.
    """
    pa = np.asarray(prev_action, dtype=float).reshape(-1)
    if zero_lat:
        v_lat = 0.0
        if v_bar is not None:
            v_bar = (v_bar[0], 0.0)
    obs = [
        roll, roll_rate, yaw_rate,
        np.sin(2 * steer), np.cos(2 * steer), steer_rate,
        v_lon, v_lat,
        v_cmd_lon, v_cmd_lat,
        np.sin(psi_err), np.cos(psi_err),
        pa[0], pa[1], pa[2] if pa.shape[0] >= 3 else 0.0,
    ]
    # Append order must match _OPTIONAL_BLOCKS.
    if v_bar is not None:
        obs.extend((float(v_bar[0]), float(v_bar[1])))
    if pitch is not None:
        obs.extend((float(pitch[0]), float(pitch[1])))
    if wings is not None:
        obs.extend((float(wings[0]), float(wings[1])))
    if style is not None:
        bit, err = style
        obs.extend((float(bit), float(np.sin(err)), float(np.cos(err))))
    if detent is not None:
        ang, rate = detent
        obs.extend((float(np.sin(ang)), float(np.cos(ang)), float(rate)))
    if swing_lead is not None:
        obs.extend((float(pa[3]), float(swing_lead)))
    return np.array(obs, dtype=np.float32)


DETENT_PERIOD = np.deg2rad(7.5)    # ring-vs-hub per notch (tooth-count)


def detent_angle(phi, flip, period: float = DETENT_PERIOD) -> float:
    """THE DETENT PHASE (`obs_detent`, physical-bike-tests.md item 6): where
    ring-vs-hub `phi` [rad, the model's ga*input_a + gb*input_b] sits in its
    notch, as an angle with 0 at the sawtooth's flip (the top of its hill) and
    2 pi per notch. `flip` [rad] is the flip in the same frame: the episode's
    draw in the sim (DrivetrainSim.flip), the bench's measurement on the bike
    (detent_flip_model). Fixed in the raw encoders until a rebuild: one servo
    turn is 72 whole notches, so a power-up turn count keeps it."""
    return float(2.0 * np.pi * ((float(phi) - float(flip)) / period % 1.0))


def detent_frame_sign(servo_ids, servo_sign, frame_ids, frame_signs) -> float:
    """+1 or -1: the model's ring-vs-hub over the frame the bench measured the
    flip in. Both are BELT (s0 theta_id0 - s1 theta_id1) / 2 over raw servo
    angles, for (ids, signs) per role [drive_a, drive_b]: the model's from
    onboard.yaml's servo_ids / servo_sign, the bench's from its capture. While
    onboard.yaml swaps A and B (2026-10-24, the k_roller sign) the two are
    opposite; reverting the swap makes them agree, with no edit here."""
    def coef(ids, signs):
        (i0, i1), (s0, s1) = ids[:2], signs[:2]      # servo_ids carries the steer third
        return {int(i0): float(s0), int(i1): -float(s1)}
    m, b = coef(servo_ids, servo_sign), coef(frame_ids, frame_signs)
    if set(m) != set(b):
        raise ValueError(f"detent flip measured on servos {sorted(b)}, "
                         f"but the drives are {sorted(m)}")
    if all(m[i] == b[i] for i in m):
        return 1.0
    if all(m[i] == -b[i] for i in m):
        return -1.0
    raise ValueError(f"servo_sign {list(servo_sign)} on {list(servo_ids)} is "
                     f"neither the detent frame {list(frame_signs)} nor its mirror")


def detent_flip_model(onboard: dict) -> float:
    """onboard.yaml's `detent_flip` in the model's frame [rad]."""
    d = onboard["detent_flip"]
    eps = detent_frame_sign(onboard["servo_ids"], onboard["servo_sign"],
                            d["frame_ids"], d["frame_signs"])
    return eps * float(np.deg2rad(float(d["deg"])))


def wheel_world_heading(psi, steer, rake: float) -> float:
    """The front wheel's ground-trace heading in the world [rad, mod 2*pi]:
    chassis yaw plus `steer.wheel_heading` (the raked axis)."""
    return float(psi + np.arctan2(np.cos(rake) * np.sin(steer), np.cos(steer)))


def wheel_err(psi, steer, latch, rake: float) -> float:
    """The STYLE BIT's error: the front wheel's world heading minus `latch`,
    the heading it had when the bit came on, wrapped to (-pi, pi].

    THE STYLE BIT (`obs_style`, docs/plans/wishlist.md, "pivots"). A command
    entry, 0/1. While it is 1 the reward pays w_style x exp(-(err/sigma)^2):
    "a global brake for the front wheel" (the user's words). A heading
    command still says where the chassis goes; the bit says HOW: around a
    held wheel (the pivot) instead of a steered turn.

    ONLY AT ZERO SPEED COMMAND (`style_active`). The front wheel rolls only
    along its own heading, so sustained travel goes along it: a held wheel
    and a velocity command along any other line cannot both be met. The bit
    therefore reads 0 whenever the commanded velocity is non-zero, in
    training and replay alike, and a hold or an in-place turn is all it asks.

    AN ANGLE, NOT A RATE. A first version paid for a still wheel (zero
    heading RATE). Its cost per step is bounded, so it grew with how LONG the
    wheel moved, not how FAR: one fast steered flick cost ~0.6 s of reward
    and nothing after, and a slow drift almost nothing. The angle charges a
    steered turn for as long as the wheel stays turned.

    MOD 2*pi, NOT pi. The wheel is front-back symmetric, so mod pi the
    heading of a wheel steered round 180 deg is unchanged -- and a steered
    180 deg spin would come back to its latch for free. A full 360 is free
    here; accepted.

    OBSERVABLE. `psi` is the bike's own heading (the AHRS yaw, as psi_err
    uses), `steer` its servo angle, `latch` both taken at the bit's edge: the
    Pi forms it the same way (drive.py). The reward forms it from truth.
    """
    d = wheel_world_heading(psi, steer, rake) - float(latch)
    return float(np.arctan2(np.sin(d), np.cos(d)))


def style_active(bit, v_cmd_world) -> bool:
    """The bit as the policy sees it: on only while the speed command is 0
    (see `wheel_err`). The tolerance is for replay; training's holds and
    in-place turns are exact zeros."""
    return bool(bit) and float(np.hypot(*np.asarray(v_cmd_world, float)[:2])) < 1e-6


def rotate_to_body(vx, vy, psi) -> tuple[float, float]:
    """World-frame planar vector -> body frame (+X forward, +Y left)."""
    c, s = np.cos(psi), np.sin(psi)
    vx, vy = float(vx), float(vy)
    return c * vx + s * vy, -s * vx + c * vy


def command_to_body(v_cmd_world, psi_cmd, psi) -> tuple[float, float, float]:
    """(world velocity command, heading command, current yaw) -> the three
    command numbers the observation wants: (v_cmd_lon, v_cmd_lat, psi_err).

    Shared by the training env and the controller replay so the two cannot
    disagree about the frame convention."""
    v_lon, v_lat = rotate_to_body(v_cmd_world[0], v_cmd_world[1], psi)
    return v_lon, v_lat, wrap_pi(psi_cmd - psi)
