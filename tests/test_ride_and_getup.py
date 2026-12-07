"""One policy that rides AND gets up: GeneralEnv `crank`, `fall_continues` and
`start_down` (docs/plans/wings-in-the-policy.md), and the same crank goal in
replay. Config: config/rl/rl_general_getup.yaml."""
from types import SimpleNamespace

import numpy as np
import pytest

from aow_sim.control.general_spec import crank_goal, crank_side, policy_env_overrides

pytestmark = pytest.mark.spec

CFG = "config/rl/rl_general_getup.yaml"
CRANK = {"center_deg": 110.0, "over_deg": 25.0, "clear_deg": 1.0,
         "lead_deg": 40.0, "ease_from_deg": 10.0, "lead_end_deg": 8.0}
D = np.radians


def _cfg(env=None, reward=None, rand=False):
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import _load_rl_config
    c = _load_rl_config(CFG)
    c["env"].update(env or {})
    c["reward"].update(reward or {})
    c["randomization"]["enabled"] = rand
    return c


@pytest.fixture(scope="module")
def env():
    cfg = _cfg()
    from aow_sim.control.general_env import GeneralEnv
    return GeneralEnv(rl_cfg=cfg, seed=0)


def _down(env, kind="rest", side=1, seed=3):
    return env.reset(seed=seed, options={"start": kind, "side": side,
                                         "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0})


# -- the goal, pure ---------------------------------------------------------

def test_the_side_is_latched_until_the_bike_is_nearly_upright():
    """A fall sets it, and the lift keeps it all the way to the prop (~10 deg):
    released on the way up, the goal comes back and the bike hangs half way."""
    s = 0
    for roll, want in ((0, 0), (20, 0), (26, 1), (70, 1), (24, 1), (4, 1),
                       (0.5, 0), (70, 1), (-3, 0), (-12, 0), (-30, -1), (30, 1)):
        s = crank_side(s, D(roll), CRANK)
        assert s == want, roll


def test_crank_goal_is_stowed_riding_and_toward_the_fallen_side():
    g = lambda side, crank, off=0.0: np.degrees(
        crank_goal(D(off), side, D(crank), D(116.9), CRANK))
    assert g(0, 0) == 0
    # over on its right (+) the right blade (+crank) goes down, and mirrored
    assert g(1, 105) == pytest.approx(110) and g(-1, -105) == pytest.approx(-110)
    # within the lead of the crank, easing to 8 deg on the way out ...
    assert g(1, -45) == pytest.approx(-5) and g(1, 10) == pytest.approx(50)
    assert g(1, 60) == pytest.approx(60 + 24)
    # ... not on the way in, and never past the stroke
    assert g(1, 80, off=-110) == pytest.approx(40)
    assert g(1, 110, off=90) == pytest.approx(116.9)
    # the policy can always ask for stow
    assert g(1, 20, off=-110) == pytest.approx(0)


def test_the_crank_block_travels_with_the_policy():
    assert policy_env_overrides(SimpleNamespace(crank=CRANK))["crank"] == CRANK
    assert policy_env_overrides(SimpleNamespace())["crank"] is None


# -- the env ----------------------------------------------------------------

def test_shape_and_config(env):
    assert env.action_space.shape == (4,)
    assert env.observation_space.shape == (22,)        # v6's 20 and the crank's 2
    assert env._crank is not None and not env.righting_rigid


def test_a_fall_does_not_end_the_episode_and_is_charged_once(env):
    """The crank held stowed against its centre, nothing driven: it falls,
    lies there, and the episode runs on to its limit."""
    env.reset(seed=1, options={"start": "upright"})
    assert not env._down
    hits, term, n = [], False, 0
    for n in range(150):
        roll = env._o_roll
        a = np.zeros(4)
        a[3] = -np.sign(roll) * D(110) / 2.04 if abs(roll) > D(25) else 0.0
        _o, r, term, trunc, info = env.step(a)
        hits.append(r)
        assert not term and np.isfinite(r)
    assert info["fell"] and info["falls"] == 1 and info["down"]
    assert not info["success"]
    assert sum(r < -8 for r in hits) == 1, "penalty_fall once"
    assert abs(np.mean(hits[-25:])) < 0.2, "lying still earns about nothing"


def test_upright_the_reward_is_the_unfaded_one():
    """Inside upright_fade_deg[0] the two rewards are equal to the bit."""
    from aow_sim.control.general_env import GeneralEnv
    out = []
    for cont in (True, False):
        cfg = _cfg({"fall_continues": cont, **({} if cont else {"start_down": None})})
        e = GeneralEnv(rl_cfg=cfg, seed=0)
        e.reset(seed=4, options={"start": "upright"} if cont else {})
        rs = []
        for _ in range(12):
            rs.append(e.step(np.array([0.1, 0.0, 0.0, 0.0]))[1])
            assert abs(e._o_roll) < D(10)
        out.append(rs)
    assert out[0] == out[1]


def test_a_propped_start_stands_on_its_blade_and_stays():
    from aow_sim.control.general_env import GeneralEnv
    c = _cfg()
    c["env"]["start_down"] = {**c["env"]["start_down"], "p": 1.0, "p_rest": 0.0,
                              "p_propped": 1.0}
    e = GeneralEnv(rl_cfg=c, seed=0)
    for side in (1, -1):
        _down(e, "propped", side)
        assert not e._down and e._side == side
        assert side * np.degrees(e.data.qpos[e._wj]) > 90
        for _ in range(100):
            *_, term, _, info = e.step(np.zeros(4))
        assert info["falls"] == 0 and info["success"] and info["blade_frac"] > 0.3
    e.reset(seed=1)
    assert e._start == "propped"


def test_a_dragged_blade_pays_and_a_still_prop_does_not():
    """`w_scrape`: force x sliding speed over the weight. Only the price
    differs between the two envs, and the bike's own speed is what sets it."""
    from aow_sim.control.general_env import GeneralEnv
    cs = [_cfg(reward=r) for r in ({}, {"w_scrape": 5.0})]
    for c in cs:
        c["env"]["start_down"]["p_propped"] = 0.5        # or no pool of them
    a, b = (GeneralEnv(rl_cfg=c, seed=0) for c in cs)
    got = {}
    for hub in (0.0, 0.4):
        for e in (a, b):
            _down(e, "propped", 1)
        for _ in range(25):                         # before it rocks off
            act = np.array([0.0, hub, 0.0, 0.0])
            (_o, ra, *_), (_o, rb, *_, info) = a.step(act), b.step(act)
            assert abs(b._o_roll) < D(10)           # standing on it, unfaded
            assert ra - rb == pytest.approx(5.0 * b._scrape_sum / b.substeps)
        got[hub] = info["scrape"]
    assert got[0.0] < 0.01 and got[0.4] > 5 * got[0.0] and got[0.4] > 0.02


def test_motor_power_is_priced_and_falls_when_nothing_is_asked():
    """w_power sees the drive motors (w_copper does not, under the detailed
    drivetrain), and only the price differs between the two envs."""
    from aow_sim.control.general_env import GeneralEnv
    a, b = (GeneralEnv(rl_cfg=_cfg(reward=r), seed=0) for r in ({}, {"w_power": 2.0}))
    for e in (a, b):
        e.reset(seed=3, options={"start": "upright", "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0})
    for act, lo, hi in ((np.zeros(4), 0.0, 0.1), (np.array([0.0, 1.0, 0.0, 0.0]), 0.02, 3.0)):
        ra, rb = a.step(act)[1], b.step(act)[1]
        assert ra - rb == pytest.approx(2.0 * b._pw_sum / b.substeps)
        assert lo <= b._pw_sum / b.substeps <= hi


@pytest.mark.parametrize("kind", ["rest", "falling"])
@pytest.mark.parametrize("side", [1, -1])
def test_down_starts_are_down_on_the_side_asked_for(env, kind, side):
    from aow_sim.control.balance import extract_state
    _down(env, kind, side)
    roll = np.degrees(extract_state(env.data, env._p0).roll)
    assert side * roll > (50 if kind == "rest" else 20)
    assert env._down and env._falls == 0
    # the command starts at the crank where it lies: no snap
    assert env._wing == pytest.approx(float(env.data.qpos[env._wj]))


def test_the_centre_alone_gets_it_up_and_counts_it(env):
    """A ZERO action lifts a lying bike onto its prop and it stays there, both
    sides: what a random policy explores around is a get-up."""
    for side in (1, -1):
        _down(env, "rest", side)
        for _ in range(200):
            _o, _r, term, _t, info = env.step(np.zeros(4))
            assert not term
        assert info["ups"] >= 1 and info["success"]     # it may go over once and
        assert info["t_up"] < 3.0                       # come back (2 of 24)


def test_an_overloaded_crank_ends_the_episode(env):
    _down(env)
    env._heat = 0.999
    env._crank.current = 0.7
    env._heat_step(0.01)
    assert env._tripped
    _o, r, term, _t, info = env.step(np.zeros(4))
    assert term and info["overload"] and r < -5


def test_a_crank_offset_moves_the_reading_and_the_goal_alike():
    """The servo reads each blade off by its own amount and its goals land off
    by the same, so the policy cannot see it; 0 is the env without it."""
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    c = _load_rl_config("config/rl/rl_general_offset.yaml")
    assert c["randomization"]["crank_offset_deg"] == 4.0
    c["randomization"]["enabled"] = False
    c["env"]["ahrs_level"] = "none"
    env = GeneralEnv(rl_cfg=c, seed=0)
    opt = {"start": "propped", "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0}
    i = env._wj
    env.reset(seed=3, options=opt)                     # builds the start pool
    for side, want in ((1, 4.0), (-1, -3.0)):
        o0, _ = env.reset(seed=3, options={**opt, "side": side})
        q0 = float(env.data.qpos[i])
        o1, _ = env.reset(seed=3, options={**opt, "side": side,
                                           "crank_offset_deg": (-3.0, 4.0)})
        assert float(env.data.qpos[i]) == q0 and side * q0 > D(80)
        assert np.flatnonzero(np.abs(o1 - o0) > 1e-9).size == 1   # the crank only
        assert env._crank_read() - q0 == pytest.approx(D(want))
        env.step(np.zeros(4))
        assert (env._wing - env.data.ctrl[env._aid["wings"]]) == pytest.approx(D(want))
    env.reset(seed=3, options=opt)
    assert not env._crank_off.any()                    # gone at the next reset
    q = np.radians(np.linspace(-117, 117, 400))        # one reading per crank
    env._crank_off[:] = D(4), D(-4)
    assert (np.diff([x + env._crank_off_at(x) for x in q]) > 0).all()
    env._crank_off[:] = 0.0


def test_the_crank_offset_is_drawn_per_blade_and_only_when_asked():
    from aow_sim.control.general_env import GeneralEnv
    c = _cfg(rand=True)
    c["randomization"]["crank_offset_deg"] = 4.0
    e = GeneralEnv(rl_cfg=c, seed=0)
    off = []
    for k in range(40):
        e.reset(seed=k)
        off.append(np.degrees(e._crank_off))
    off = np.array(off)
    assert np.abs(off).max() <= 4 and (off.std(0) > 1.5).all()
    assert abs(np.corrcoef(off.T)[0, 1]) < 0.5          # each blade its own
    c = _cfg(rand=True, env={"crank": None, "act_swing": False, "start_down": None,
                             "fall_continues": False}, reward={"w_power": 0.0})
    c["randomization"]["crank_offset_deg"] = 4.0
    with pytest.raises(ValueError):
        GeneralEnv(rl_cfg=c, seed=0)


def test_older_configs_draw_and_build_as_before():
    """Absent keys: no state, no draw, no extra info, and episodes end."""
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    e = GeneralEnv(rl_cfg=_load_rl_config("config/rl/rl_general_v6.yaml"), seed=0)
    assert not e.fall_continues and e.crank_cfg is None and e.start_down is None
    e.reset(seed=0)
    term = False
    for _ in range(200):
        _o, _r, term, _t, info = e.step(np.zeros(3))
        if term:
            break
    assert term and info["fell"] and "ups" not in info


@pytest.mark.parametrize("bad", [
    {"righting_rigid": True, "swing_linkage": False, "obs_swing": False,
     "act_swing": False, "crank": None},
    {"act_swing": False},                 # a crank block with no 4th action
    {"fall_continues": False},            # down starts that would end at once
    {"wing_touch_fails": True},
])
def test_contradictions_are_refused(bad):
    from aow_sim.control.general_env import GeneralEnv
    with pytest.raises(ValueError):
        GeneralEnv(rl_cfg=_cfg(bad), seed=0)


def test_the_getup_eval_reports_both_sides(env):
    from aow_sim.eval_general import _eval_cfg, _eval_getups
    cfg = _eval_cfg(_cfg({"eval_episode_s": 2.0}))
    assert cfg["env"]["start_down"]["p"] == 0.0, "the grid starts upright"
    from aow_sim.control.general_env import GeneralEnv
    m = _eval_getups(GeneralEnv(rl_cfg=cfg, seed=0), lambda obs: np.zeros(4), n=1)
    assert m["getup_n"] == 4
    assert {"getup_rate", "getup_stay", "getup_rate_left", "getup_rate_right"} <= set(m)


# -- replay -----------------------------------------------------------------

def test_replay_writes_the_goal_training_wrote(monkeypatch):
    """DriveController, on the same state and action, commands the crank the
    env does, and holds it between policy steps instead of integrating it."""
    from aow_sim.build_model import build_model, load_params
    from aow_sim.control import flick
    from aow_sim.control.balance import extract_state
    from aow_sim.control.drive import DriveController
    from aow_sim.control.flick_spec import ActionBounds
    from aow_sim.control.general_spec import obs_layout
    from aow_sim.control.linearize import settle_upright
    p = load_params()
    m = build_model(p, variant="full")
    c = DriveController(p, m)
    layout = obs_layout(obs_pitch=True, obs_swing=True)
    pol = SimpleNamespace(
        kind="general", act_dim=4, obs_dim=len(layout), obs_layout=layout,
        obs_pitch=True, obs_swing=True, act_swing=True, swing_linkage=True,
        righting_module="v2", wing_max_deg=116.9, crank=CRANK,
        control_rate_hz=50, v_max=1.2, bounds=ActionBounds(8.0, 1.4, 40.0, 2.04),
        action=lambda obs: (0.0, 0.0, 0.0, D(20)), reset=lambda: None)
    monkeypatch.setattr(flick, "load_move", lambda name: pol)
    d = settle_upright(m)
    roll, crank = D(70), int(m.joint("swing_crank_joint").qposadr[0])
    d.qpos[3:7] = [np.cos(roll / 2), np.sin(roll / 2), 0, 0]
    d.qpos[crank] = D(60)
    c.reset(m, d)
    c.engage_general(d, "getup")
    want = crank_goal(D(20), 1, D(60), D(116.9), CRANK)
    assert want == pytest.approx(D(60 + 24))          # 110 + 20, led from 60
    for _ in range(3):
        s = extract_state(d, d.qpos[:2])
        assert c._general_compute(d, s)[c.aid["swing"]] == pytest.approx(want)
