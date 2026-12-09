"""A policy that drives the righting crank, on the bike: run_bike's own code
with the bike simulated behind the servo registers.

`SimBike` is the bus's other end: it answers the sync read in raw counts and
takes the sync write in raw counts, so the stow offset, the signs and the belt
are the bike's, and a wrong one lies there or falls over. The physics is the
env the policy trained in.

WHAT INVALIDATES THIS FILE: run_bike's engage / cut paths, the bus's units, the
crank's goal (general_spec.crank_goal), or a re-export of MOVE."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from aow_sim.hw import run_bike as RB

pytestmark = pytest.mark.spec

MOVE = "general_rl_rate"
BUNDLE = Path(__file__).resolve().parents[1] / "deploy" / "bundle.npz"
CRANK = {"current": 785, "center_deg": 110.0,
         "overload": {"floor_a": 0.413, "charge_as": 0.645, "cool_s": 0.5}}


class SimBike:
    """The env's physics behind a DynamixelBus's four per-tick calls."""

    def __init__(self, run, env, seed=1, start="upright", side=1):
        import mujoco
        self.mj, self.run, self.env = mujoco, run, env
        opt = {"start": start, "v_cmd": (0.0, 0.0), "psi_cmd_rel": 0.0,
               "difficulty": 1.0}
        env.reset(seed=seed, options=opt if start == "upright" else {**opt, "side": side})
        b = run.bus
        b._build_map()
        self.on, self.ms, self.gc, self.limit = set(), 0, 785, 910
        self.m, self.d = env.model, env.data
        self.n = int(round(run.dt / self.m.opt.timestep))
        b._dxl = self
        b.read_raw = lambda i, name: self.limit
        b.write_raw = self._write_raw
        run.ahrs.latest = self._ahrs
        run.ctl.set_detent_flip(env._drive.flip)

    def _write_raw(self, i, name, v):
        if name == "Goal Current":
            self.gc = int(v)
        elif name == "Torque Enable":
            self.torque(bool(v), (i,))

    def torque(self, on, ids):
        self.on = self.on | set(ids) if on else self.on - set(ids)

    def sync_read_raw(self, names):
        g = self.run.bus.gains
        return {i: {n: (int(i in self.on) if n == "Torque Enable" else g[i][n])
                    for n in ns} for i, ns in names.items()}

    def _ahrs(self):
        s = lambda n: np.array(self.d.sensor(n).data)
        return SimpleNamespace(quat=np.array(self.d.qpos[3:7]), gyro=np.array(self.d.qvel[3:6]),
                               accel=s("ahrs_accel"), qos=4, t=0.0)

    def read_frame(self, decode=False):
        b, e, d = self.run.bus, self.env, self.d
        k = 4096 / (2 * math.pi)
        cfg = self.run.params["control"]["onboard"]
        qa, qb = (float(d.qpos[q]) for q in e._drive.in_q)
        rad = {b.id_a: qa / b.belt_ratio * b.servo_sign[0],
               b.id_b: qb / b.belt_ratio * b.servo_sign[1],
               b.id_steer: float(d.qpos[e._sj]) * b.steer_sign + b.steer_zero,
               b.id_right: math.radians(cfg["righting_stow_deg"])
               + cfg["righting_sign"] * float(d.qpos[e._wj])}
        out = {}
        for i in b.ids:
            c = int(round(rad[i] * k))
            if i in (b.id_a, b.id_b):
                c %= 4096
            row = {"Realtime Tick": self.ms % 32768, "Present Position": c & 0xFFFFFFFF,
                   "Present Velocity": 0, "Present PWM": 0, "effort": 0,
                   "Present Input Voltage": 120, "Present Temperature": 30,
                   "Hardware Error Status": 0}
            if i == b.id_right:
                row["effort"] = b._map.register(i, "effort").encode(e._crank.current)
            out[i] = row
        return out

    def write_frame(self, raw, encode=False):
        b, e, d = self.run.bus, self.env, self.d
        from aow_sim.hw.dynamixel import VEL_LSB_RAD_S
        for i, v in raw.items():
            if i not in self.on:
                continue
            if i in (b.id_a, b.id_b):
                j = (b.id_a, b.id_b).index(i)
                d.ctrl[e._aid[("drive_a", "drive_b")[j]]] = (
                    v * VEL_LSB_RAD_S * b.servo_sign[j] * b.belt_ratio)
            elif i == b.id_steer:
                d.ctrl[e._aid["steer"]] = (v * 2 * math.pi / 4096 - b.steer_zero) * b.steer_sign
            else:
                cfg = self.run.params["control"]["onboard"]
                d.ctrl[e._aid["wings"]] = (v * 2 * math.pi / 4096 - math.radians(
                    cfg["righting_stow_deg"])) * cfg["righting_sign"]

    def physics(self):
        e, d = self.env, self.d
        e._crank.set_goal_current(self.gc if self.run.bus.id_right in self.on else 0)
        if self.run.bus.id_a not in self.on:
            d.ctrl[[e._aid["drive_a"], e._aid["drive_b"]]] = 0.0
        for _ in range(self.n):
            e._drive.pre_step(d)
            for g in e._gearbox:
                g.pre_step(d)
            e._crank.pre_step(d)
            self.mj.mj_step(self.m, d)
        self.ms += int(round(self.run.dt * 1000))

    @property
    def roll(self):
        w, x, y, z = self.d.qpos[3:7]
        return math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))

    def tick(self):
        """BikeRunner._run's tick, in its order, without the clock."""
        r = self.run
        r._sense()
        r._apply_command()
        r._watch_pack(), r._watch_link(), r._watch_errors(), r._watch_crank()
        if r._sit_step() is None:
            r._on_guard_event(r.guard.update(r.data.time, r._roll, r._roll_rate))
        if r.guard.state == "engaged":
            r._policy_tick()
            r.bus.write_commands(r.data.ctrl, r.aid)
        else:
            r.bus.write_righting()
        self.physics()


def make_runner(move=MOVE):
    run = RB.BikeRunner(str(BUNDLE), "none", "none", move=move, record=False)
    run.link.peer = ("test", 1)
    run.link.age = lambda: 0.0
    run.link.cmd = {"v_cmd_world": [0.0, 0.0], "rearm_n": 0, "stop_n": 0}
    run.said = []
    run._event = lambda kind, text: run.said.append((kind, text))
    run._righting_current = run.bus.righting_current
    run.guard.standby()
    return run


@pytest.fixture(scope="module")
def env():
    pytest.importorskip("gymnasium")
    from aow_sim.control.general_env import GeneralEnv, _load_rl_config
    from aow_sim.eval_general import _eval_cfg
    return GeneralEnv(rl_cfg=_eval_cfg(_load_rl_config("config/rl/rl_general_rate.yaml")),
                      seed=0)


def _bike(env, **kw):
    if not BUNDLE.exists():
        pytest.skip("no deploy/bundle.npz")
    run = make_runner()
    sim = SimBike(run, env, **kw)
    for _ in range(40):                # standby: sensing, nothing powered
        if kw.get("start", "upright") == "upright":
            sim.env.reset(seed=1, options={"start": "upright", "v_cmd": (0.0, 0.0),
                                           "psi_cmd_rel": 0.0, "difficulty": 1.0})
        sim.tick()
    return run, sim


def _press(run, what):
    run.link.cmd = {**run.link.cmd, what: run.link.cmd[what] + 1}


# -- in the sim, through the registers ----------------------------------------

@pytest.mark.parametrize("side", [1, -1])
def test_enter_on_a_lying_bike_gets_it_up_and_it_drives(env, side):
    """Lying on either side, one press: up inside 3 s, and 0.5 m/s when asked,
    with the fall guard never cutting it. Backspace takes all four off."""
    run, sim = _bike(env, start="rest", side=side)
    assert side * sim.roll > 50 and run.guard.state == "standby" and not sim.on
    _press(run, "rearm_n")
    for k in range(300):
        sim.tick()
    assert run.guard.state == "engaged", run.said
    assert sim.on == set(run.bus.ids)
    assert abs(sim.roll) < 15, run.said
    psi = run._yaw
    run.link.cmd = {**run.link.cmd, "v_cmd_world": [0.5 * math.cos(psi), 0.5 * math.sin(psi)],
                    "psi_cmd": psi}
    for k in range(300):
        sim.tick()
    v = run.data.qvel[0] * math.cos(run._yaw) + run.data.qvel[1] * math.sin(run._yaw)
    assert run.guard.state == "engaged" and abs(sim.roll) < 20, run.said
    assert 0.3 < v < 0.8
    _press(run, "stop_n")
    sim.tick()
    assert not sim.on and run.guard.state == "standby" and run.bus._righting_goal is None


def test_enter_on_a_bike_standing_on_its_blade_keeps_the_blade(env):
    """Engaged on a prop the goal's side is that blade's, as in training: the
    crank does not go home first."""
    run, sim = _bike(env, start="propped", side=1)
    crank0 = math.degrees(sim.d.qpos[env._wj])
    assert crank0 > 90
    _press(run, "rearm_n")
    low = crank0
    for k in range(200):
        sim.tick()
        low = min(low, math.degrees(sim.d.qpos[env._wj]))
        assert abs(sim.roll) < 25
    assert run.guard.state == "engaged" and low > 60


def test_a_bike_that_cannot_get_up_goes_limp_and_waits_for_enter(env):
    """Goal Current turned down to 0 ([ still works with the policy on it):
    no lift, so everything is off after getup_max_s, and stays off."""
    run, sim = _bike(env, start="rest", side=1)
    run.link.cmd = {**run.link.cmd, "righting_current": 0}
    _press(run, "rearm_n")
    for k in range(int(run.crank_watch.max_s * 100) + 60):
        sim.tick()
    assert sim.gc == 0 and not sim.on and run.guard.state == "standby"
    assert any(k == "cut" and "not up" in t for k, t in run.said)
    run.link.cmd = {**run.link.cmd, "righting_current": 785}
    for k in range(100):
        sim.tick()
    assert not sim.on                                  # never by itself
    _press(run, "rearm_n")
    for k in range(300):
        sim.tick()
    assert run.guard.state == "engaged" and abs(sim.roll) < 15


def test_a_faulted_crank_stops_the_policy_and_holds(env):
    run, sim = _bike(env, start="propped", side=1)
    _press(run, "rearm_n")
    for k in range(50):
        sim.tick()
    assert run.guard.state == "engaged"
    read = sim.read_frame
    def dead(decode=False):
        out = read()
        out[run.bus.id_right]["Hardware Error Status"] = 0x20
        return out
    sim.read_frame = dead
    sim.tick()
    assert not sim.on and "righting" in run._hold_reason()
    _press(run, "rearm_n")
    for k in range(50):
        sim.tick()
    assert not sim.on


# -- the rules, pure ------------------------------------------------------------

def test_the_watch_stops_a_bike_that_stays_down_and_a_hot_crank():
    w = RB.CrankWatch(CRANK, 25.0, 3.0)
    for _ in range(400):
        assert w.update(0.01, math.radians(24), 0.2) is None   # not down
    for _ in range(298):
        assert w.update(0.01, math.radians(26), 0.2) is None
    assert "not up" in [w.update(0.01, math.radians(70), 0.2) for _ in range(4)][-1]
    w.engage()
    assert w.update(0.01, math.radians(70), 0.2) is None       # a new try
    # upright for a tick starts the clock again; a lift's pull for 1 s is fine
    w = RB.CrankWatch(CRANK, 25.0, 3.0)
    t = 0.0
    while w.update(0.01, 0.0, 0.785) is None:
        t += 0.01
    # 0.645 A s over 0.413 A: 1.73 s to the trip, stopped at 0.8 of it
    assert t == pytest.approx(0.8 * 0.645 / (0.785 - 0.413), abs=0.02)
    for _ in range(50):
        w.update(0.01, 0.0, 0.1)
    assert w.heat == 0.0


def test_only_a_move_with_a_crank_block_gets_the_crank(tmp_path, monkeypatch):
    for name, text in (("rides", "act_swing: false\n"),
                       ("rate", "act_swing: true\n"),
                       ("getsup", "act_swing: true\ncrank: {current: 785}\n")):
        (tmp_path / f"{name}.yaml").write_text(text)
    monkeypatch.setattr(RB, "move_path", lambda n: tmp_path / f"{n}.yaml")
    assert RB.crank_of("rides") is None and RB.crank_of("not_there") is None
    assert RB.crank_of("getsup") == {"current": 785}
    with pytest.raises(SystemExit, match="rate"):
        RB.crank_of("rate")


def test_the_station_lets_go_of_the_crank_while_the_policy_has_it():
    from aow_sim.hw.ground import OperatorState
    op = OperatorState(travel_rad=2.0)
    op.key("9")
    assert "righting_rad" in op.packet()
    op.sync({"state": "engaged", "policy_crank": True})
    assert "righting_rad" not in op.packet()
    op.key("9"), op.slew_righting(0.5, measured=math.pi)
    assert "righting_rad" not in op.packet()
    op.sync({"state": "standby", "policy_crank": False})
    op.key("9")
    assert "righting_rad" in op.packet()


def test_the_crank_goes_as_far_as_the_policy_trained_it():
    """general_rl_rate2's cap is 129 deg, past the model's commanded stroke (116.9),
    which clipped it on the bike (run 261208-194137). general_rl_rate's is its own."""
    if not BUNDLE.exists():
        pytest.skip("no deploy/bundle.npz")
    for move in ("general_rl_rate2", MOVE):
        run = make_runner(move)
        ctl, i = run.ctl, run.aid["swing"]
        ctl.reset(run.model, run.data)
        ctl.engage_general(run.data, move)
        want = max(ctl._gen_wing_max, ctl._crank_stroke)
        assert ctl.hi[i] == -ctl.lo[i] == pytest.approx(want)
        if move != MOVE:
            assert math.degrees(want) == pytest.approx(129.0)
