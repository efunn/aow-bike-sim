"""Lying down and getting up on the swing four-bar, scripted.

docs/plans/wishlist.md, "getting up and down cleanly". `righting.py`'s
`RightingSequencer` drives the older mechanisms (arm, geared wings, the first
linkage); this drives the bike's own module, the co-rotating swing pair on one
XC330 crank, in current-based position mode. Crank +deploy puts the RIGHT
blade down (it touches a level floor at the full stroke with the bike
upright), -deploy the LEFT. Roll is +ve leaning RIGHT.

DOWN, as gently as the module allows:

    stop     the policy brings the bike to rest (the caller zeroes the
             command); nothing else moves until it is below `still_speed`.
    deploy   crank to `lean_deg` on the chosen side, the policy still
             balancing. NOT the full stroke: at 116.9 deg the blade already
             touches the floor upright, and when the policy is cut it props
             the bike over the OTHER way -- every trial fell away from it.
             The goal swings out over `swing_s` (0: a step, ~650 deg/s on
             the bike), then `deploy_s` for the policy to settle.
    kick     policy off, drives held, steer held; the rear differential moves
             the rear contact away from the blade, so the bike leans onto
             it -- held until it leans `lean_on_deg` that way (closed loop).
             If it goes `abort_deg` the OTHER way instead, the policy gets
             the bike back and the blade folds away (`aborted`).
    settle   drives held; the bike comes to rest on wheels + blade (~6 deg).
             One that bounces back off the blade, under half `lean_on_deg`,
             is kicked again, up to `rekicks` times, then `aborted`: the
             blade is never pulled from a bike not leaning on it. Run
             261206-220203's touched at 5 deg, came back to stand at -0.7,
             and fell at 521 deg/s once the blade had gone.
    lower    crank ramped back to centre at `lower_dps`; the bike rolls down
             onto its side. With `rest_deg` > 0 the ramp carries on THROUGH
             centre to `rest_deg` the other way: where the bike, lying on
             its cage, comes to rest. Stopping at centre left that last
             stretch to gravity, which on the bike is a CLUNK when the
             current goes. The bike's rest is MEASURED at 26.5-28 deg
             (run_bike.LIE_REST_DEG); the sim's is ~77 deg, so a sim run
             that wants the bike's behaviour sets this from the sim.
             With `lower_map` (crank -> roll, quasi-static, the bike's own)
             the ramp is in ROLL, not crank: up to `lower_roll_dps` at
             `lower_roll_acc` and back to rest at the map's last point,
             where the cage takes the bike; past it, crank at `lower_dps`.
             A constant crank rate ran the bike ahead of its blade where
             the map is steep and left it waiting where it is flat -- on
             the bike, a pause at ~45 deg and a bounce onto the cage.
    limp     Goal Current ramped to 0 over `limp_s`. Held at full current the
             crank sits ~12 deg past centre against the bike's weight and
             limit-cycles (+-4 deg of roll, ~35 deg/s, indefinitely); dropped
             to 0 at once the linkage back-drives and the bike drops the last
             few degrees hard.
    lying    done; nothing driven.

UP, from lying (on purpose or after a fall):

    lift     crank goal RAMPED at `lift_dps` to the full stroke on the side
             the bike is lying on, policy off. A step command throws the
             bike through upright at ~300 deg/s, outside the hand-off gate,
             and over onto its other side.
    balance  the policy takes over once `recovery.ready_for_policy` says so;
             the blade eases back to `release_deg` at `release_dps` -- the
             policy leans ON the planted blade at first, and folding it at
             once dropped the bike onto that side.
    retract  once upright (`upright_deg`) and after `retract_after` s:
             crank to centre at `retract_dps`.
    riding   done.

UP WITHOUT THE HAND-OFF (`hand_off=False`, the real bike's default since
2026-10-26): the lift ramps to `lean_deg` instead of the full stroke --
the lie-down's `settle` pose, the bike resting on wheels + blade -- and
stops there:

    lift     as above, to `lean_deg`; done once the ramp is there and the
             bike is inside the recoverable set (`ready_for_policy`) -- or,
             outside it, has sat still on the blade for `settle_s` with the
             crank within `prop_tol_deg` of the lean. The bike's left side
             stalls at a 15-17 deg prop, crank 13-14 deg short (runs
             261026-163044, -163421); timing out there let go of the crank
             and dropped the bike at up to 614 deg/s. Enter's own gate
             decides whether the policy can take it from there. A lift
             that does not get there comes back down through `lower`
             (`failed`): BLOCKED, the crank `block_deg` behind its ramp
             and moving less than `block_move_deg` in `block_s` (one
             stopped dead against a wall and, held there, tripped
             overload; with the battery on, lifts lag 35-58 deg and still
             move), or timed out. Ramped from where the crank is, never a
             step. Then limp and lying: no retry, the operator presses
             again. (A rock -- back to a windup past the lying rest and up
             again faster -- got 0 of 18 up on the bike, run
             261026-184729, and was taken out.) `block_s` 0.5 restarts
             whenever the bike reaches a new best roll: at a stall it
             coasts on 8-15 deg with the crank dead, then may rock on the
             wing, which is not progress.
    pump     a BLOCKED lift, for up to `pump_s` in all (0: off): the bike
             rocks on its wing with the crank dead (run 261026-191739,
             62-76 deg at ~1.25 Hz), so push only while it swings up and
             go limp while it swings back, building the rock, until the
             crank is within `prop_tol_deg` of the lean (then `lift`, to
             prop); down otherwise. In the sim, at 46-48 %
             Goal Current (where a held lift stalls), 4 of 6 got up; at
             40-44 % none. On the bike (run 261026-195319) 0 of 2, and the
             second tripped the servo's overload: OFF there (run_bike
             PUMP_S 0), kept for another go.
    LIFT_TO (`lift_to_deg`, None: the lean): where the no-hand-off lift's
             goal ramps to, past the lean so the push holds up to the end.
             Measured on the bike (runs 261027-143131, -144242, left x5):
             at 100 % PWM through crank 90, then falling to 577-695 of 885
             as the crank closed on a 110 goal, stalling at 96-99 with the
             roll at 14-16 -- the position loop easing off, not the motor
             at its limit. The prop is still the lean, and the blocked lag
             and prop tolerance are measured against the lean, not this.
             The full stroke is the safe ceiling: there the blade meets a
             level floor with the bike upright. A (left, right) PAIR sets it
             per side: at the stroke the right side reached its prop at
             -67 to -97 deg/s of roll and went over twice in four (run
             261027-145541), at 110 at -21 / -35 and stayed.
    EASE     (`lift_ease_deg`, None: off): the lift's goal slows evenly
             from `lift_dps` at that crank angle to `lift_end_dps` at its
             target, so the bike reaches the prop slowly enough to stay on
             it. At a flat 120 deg/s it went over the top on both sides once
             the horn drive stopped losing torque (run 261206-212559).
    PROP_AT  (`prop_at_deg`, None: off): the lift ends when the CRANK reaches
             this angle, not when its goal is at the target, and the prop's
             goal is the crank where it stopped, eased back to over
             `prop_ease_s`: snapped back 5-10 deg at once, the crank sprang
             ~1 deg with a click (run 261206-214434). The goal creeps on past the
             lean at `lift_end_dps` until then. A crank sits 6-9 deg short of
             its goal (position droop), and by 100-104 the linkage no longer
             holds the bike unpowered (run 261206-213402). One that settles
             short is `short`: held at `short_current`, not let go.
    propped  holding. The drives LIMP (`Command.limp`), the blade at
             `lean_deg`, its Goal Current ramped over `limp_s` to
             `prop_current` (1: held; the bike uses 0 -- the linkage holds
             a prop unpowered). Left by `engage()`, the operator's go-ahead, into
             `balance` and `retract` as above -- or by `lie_from_prop()`.

PARK (`park`): the lie-down's stop, deploy, kick and settle, then
`propped` instead of `lower` -- the bike left standing on wheels + blade,
drives limp, for Enter to hand back to the policy. The same `propped` a
get-up ends in, so everything below applies to it.

NUDGE (`nudge`, from `propped`): a prop can sag past the hand-off window
with the servo still holding -- position droop, not a cut: 13 deg for
29.6 s on the bike's left with the crank 10.5 deg short of its goal at
0.33 A against 0.785 (run 261026-175020). The crank goal ramps OUT at
`nudge_dps`, never past the full stroke, until the bike leans no more
than `nudge_to_deg` onto the blade and `ready_for_policy` holds; then
`propped` again, holding the crank where it IS (the ramped goal can be
~15 deg ahead of it, and `balance` eases the blade from the hold), and
`nudged` is True. Not there within `nudge_s`: back to the lean, `failed` =
"nudge". Only for a bike leaning ONTO its blade: pushing a bike leaning
away would push it further over. On the bike (run 261027-135627, left x3)
the goal reached the stroke in 1.4 s and the crank moved under 2 deg, at
0.48-0.51 A of 0.785: the position loop's gain, again, ~30 mA per degree
of error. Best roll 11.9.

DOWN FROM A PROP (`lie_from_prop`): a bike already resting on a blade --
`propped`, or powered up that way -- needs no stop, deploy or kick. It
starts at `lower`, from wherever the crank IS, and the policy never runs.

Not the full stroke: there the blade props an upright bike over the OTHER
way once nothing balances it (see `deploy` above).

A LIFT THAT TIMES OUT goes limp and lies, then tries again after `retry_s`
(None: waits for the operator, as before 2026-10-23). The auto-up only fires
from `riding`, so without this a failed get-up stayed down until a key --
seen after repeated knockdowns left the bike rolled onto its cage, where the
lift jackknifes the blade against the shell and pushes the bike the wrong
way; a second press usually worked. Over 20 knockdowns in a row (the web
demo's sim, 3 N shoves, some doubled) all 20 were up in 4.2-7.8 s, 3 on a
retry. A lie-down the operator asked for is not retried: it stays lying.

Every default here came from a sweep in `analysis/moves/swing_sit.py`
(2026-10-16, default bike, ideal drivetrain), whose docstring has the
numbers. Teleop: PageDown / PageUp, and auto-up after a fall.

Pure numpy, no mujoco: the caller reads roll, roll rate and the crank angle
from whatever it has (mjData in sim, the AHRS and the servo on the bike) and
applies `Command`.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .recovery import RECOVER_DEG, ready_for_policy


@dataclass
class Command:
    """What the caller applies this step.

    crank        crank goal [rad]
    current      Goal Current as a fraction of the caller's own (0..1)
    policy       True: the general policy drives. False: hold the drives at
                 zero speed and the steer where it is, plus `diff`.
    diff         rear differential [rad/s] while the policy is off
    limp         the drives unpowered rather than held (`propped`); the
                 steer is the caller's, as when the policy is off
    """
    crank: float
    current: float = 1.0
    policy: bool = True
    diff: float = 0.0
    limp: bool = False


class SwingSit:
    #: phases in which the sequence owns the bike
    ACTIVE = ("stop", "deploy", "kick", "settle", "lower", "limp", "lift", "pump",
              "balance", "retract", "nudge")

    def __init__(self, deploy_rad: float, *,
                 lean_deg: float = 110.0, deploy_s: float = 0.6,
                 kick: float = 20.0, settle_s: float = 0.4,
                 lean_on_deg: float = 3.0, kick_max_s: float = 1.5,
                 abort_deg: float = 8.0,
                 release_deg: float = 95.0, release_dps: float = 30.0,
                 upright_deg: float = 3.0, balance_max_s: float = 4.0,
                 retract_dps: float = 120.0,
                 still_speed: float = 0.05, stop_max_s: float = 4.0,
                 lower_dps: float = 30.0, limp_s: float = 1.0,
                 rest_deg: float = 0.0, lower_map=None,
                 lower_roll_dps: float = 60.0, lower_roll_acc: float = 240.0,
                 lift_timeout_s: float = 3.0, retract_after: float = 1.0,
                 lift_policy: bool = False, lift_dps: float | None = 120.0,
                 recover_deg: float = RECOVER_DEG,
                 fallen_deg: float = 60.0, fallen_s: float = 0.5,
                 still_rate: float = 2.0, retry_s: float | None = 1.0,
                 hand_off: bool = True, block_deg: float = 20.0,
                 block_move_deg: float = 3.0, block_s: float = 0.5,
                 prop_tol_deg: float = 20.0, pump_s: float = 0.0,
                 pump_ease: float = 0.0, prop_current: float = 1.0,
                 nudge_dps: float = 5.0, lift_to_deg: float | None = None,
                 nudge_to_deg: float | None = None, nudge_s: float = 4.0,
                 lift_ease_deg: float | None = None, lift_end_dps: float = 30.0,
                 prop_at_deg: float | None = None, short_current: float = 0.4,
                 prop_ease_s: float = 0.2, rekicks: int = 2,
                 swing_s: float = 0.0, lie_deg=None):
        self.deploy = float(deploy_rad)
        self.lean = np.deg2rad(lean_deg)
        self.deploy_s, self.kick = deploy_s, kick
        self.settle_s, self.lower = settle_s, np.deg2rad(lower_dps)
        self.rest = np.deg2rad(rest_deg)
        # (crank, roll) [deg] in the side's frame, crank falling, roll rising
        self.lower_map = None if lower_map is None else tuple(
            np.deg2rad(np.asarray(a, float)) for a in lower_map)
        self.lower_roll_rate = np.deg2rad(lower_roll_dps)
        self.lower_roll_acc = np.deg2rad(lower_roll_acc)
        self._plan = None
        self.limp_s, self.lift_timeout_s = limp_s, lift_timeout_s
        self.retract_after, self.recover_deg = retract_after, recover_deg
        self.fallen_rad, self.fallen_s = np.deg2rad(fallen_deg), fallen_s
        self.still_rate = still_rate
        self.retry_s = retry_s
        self.hand_off = bool(hand_off)
        self.block, self.block_s = np.deg2rad(block_deg), block_s
        self.block_move = np.deg2rad(block_move_deg)
        self._block_c = 0.0
        self._block_best = np.inf   # the best roll [side frame] while behind
        self.pump_s, self.pump_ease = pump_s, pump_ease
        self._pump_from, self._pump_used, self._push = 0.0, 0.0, True
        self.prop_tol = np.deg2rad(prop_tol_deg)
        self.nudge_rate = np.deg2rad(nudge_dps)
        # 0.5 deg inside the hand-off window by default: the AHRS reads
        # roll to 0.014 deg RMS at rest (sensor-workstream.md, 08-27), and
        # a 2 deg margin turned away a nudge that reached 11.9 on the bike.
        self.nudge_to = np.deg2rad(recover_deg - 0.5 if nudge_to_deg is None
                                   else nudge_to_deg)
        self.nudge_s = nudge_s
        self.prop_current = float(prop_current)
        # Per side, keyed by `side` (-1 left, +1 right).
        pair = (lift_to_deg if isinstance(lift_to_deg, (tuple, list))
                else (lift_to_deg, lift_to_deg))
        self.lift_to = {k: self.lean if v is None else float(np.deg2rad(v))
                        for k, v in zip((-1.0, 1.0), pair)}
        # The lie-down's blade angle, per side like `lift_to`; None: the lean.
        pair = lie_deg if isinstance(lie_deg, (tuple, list)) else (lie_deg, lie_deg)
        self.lie = {k: self.lean if v is None else float(np.deg2rad(v))
                    for k, v in zip((-1.0, 1.0), pair)}
        self._prop = self.lean      # the crank's prop [side frame]
        self._nudge_from = self.lean
        self.nudged = False
        self._park = False          # this lie-down stops at `propped`
        self._block_t = None
        self.failed = None          # why the last lift came back down
        self._retry = False         # lying after a failed lift: try again
        self.lean_on, self.kick_max_s = np.deg2rad(lean_on_deg), kick_max_s
        self.abort = np.deg2rad(abort_deg)
        self.release, self.release_rate = np.deg2rad(release_deg), np.deg2rad(release_dps)
        self.upright, self.balance_max_s = np.deg2rad(upright_deg), balance_max_s
        self.retract_rate = np.deg2rad(retract_dps)
        self.still_speed, self.stop_max_s = still_speed, stop_max_s
        self._retract_from = 0.0
        self.lift_policy = lift_policy
        self.lift_rate = None if lift_dps is None else np.deg2rad(lift_dps)
        self.lift_ease = None if lift_ease_deg is None else np.deg2rad(lift_ease_deg)
        self.lift_end = np.deg2rad(lift_end_dps)
        self.prop_at = None if prop_at_deg is None else np.deg2rad(prop_at_deg)
        self.short_current = float(short_current)
        self.short = False          # propped short of `prop_at`: held, not let go
        self.prop_ease_s = prop_ease_s
        self.rekicks, self._kicks = int(rekicks), 0
        self.swing_s, self._swing_from = swing_s, 0.0
        self._prop_lead = 0.0       # the goal ahead of the crank at the stop
        self._lift_from = None
        self._hold = 0.0
        self.aborted = False
        self._fell = False
        self.phase = "riding"
        self.side = 1.0
        self._t0 = 0.0
        self._crank = 0.0
        self._down_since = None

    @property
    def active(self) -> bool:
        return self.phase in self.ACTIVE

    def _go(self, phase, t):
        if phase in ("lift", "stop"):
            self._fell = False          # a fresh attempt
            self.short = False
        self._prop_lead = 0.0
        self.phase, self._t0 = phase, t

    def lie_down(self, t: float, roll: float = 0.0, side: float | None = None) -> None:
        """Start lying down onto `side` (+1 right, -1 left; default: the way
        the bike already leans, right if level)."""
        self.side = float(side if side is not None else (np.sign(roll) or 1.0))
        self.aborted = False
        self._kicks = 0
        self._retry = False
        self._park = False
        self._prop = self.lean
        self._go("stop", t)

    def park(self, t: float, roll: float = 0.0, side: float | None = None) -> None:
        """Lie down as far as the blade and stop there, `propped`: the
        lie-down without its `lower`. Sides as `lie_down`."""
        self.lie_down(t, roll, side)
        self._park = True

    def nudge(self, t: float, crank: float) -> None:
        """`propped` -> `nudge`: ramp the blade out from where the crank's
        goal is, to bring a sagging prop inside the hand-off window."""
        if self.phase != "propped":
            raise RuntimeError(f"nudge from {self.phase}, not propped")
        # From the crank when it was let go (it may have settled anywhere,
        # even on the other side, by hand), from the held goal when it was
        # not (the crank droops behind it).
        self._side_from_let_go(crank)
        self._nudge_from = (self.side * crank if self.prop_current < 1.0
                            else self._prop)
        self.nudged = False
        self.failed = None
        self._go("nudge", t)

    def prop_from(self, t: float, crank: float) -> None:
        """Take a bike already standing on the blade at `crank` [rad] --
        set there by hand, say -- as `propped`, so `engage` hands it off
        the way it does after a get-up. The side is the crank's."""
        self.side = float(np.sign(crank) or 1.0)
        self._prop = self.side * float(crank)
        self.nudged, self.failed = False, None
        self.short = False
        self._retry = False
        self._go("propped", t)

    def onto_blade(self, roll: float) -> bool:
        """Whether the bike leans onto the blade that is out."""
        return self.side * roll > 0.0

    def get_up(self, t: float, roll: float, side: float | None = None) -> None:
        """Start getting up from lying on the side `roll` says (or `side`)."""
        self.side = float(side if side is not None else (np.sign(roll) or 1.0))
        self._lift_from = None
        self._block_t = None
        self._block_best = np.inf
        self._pump_used = 0.0
        self.failed = None
        self._prop = self.lean
        self._down_since = None     # the next auto-up waits its own fallen_s
        self._retry = False
        self._go("lift", t)

    def lie_from_prop(self, t: float, crank: float) -> None:
        """Lie down from resting on the blade at `crank` [rad]: straight to
        `lower`, ramped from there. The side is the crank's."""
        self.side = float(np.sign(crank) or 1.0)
        self.aborted = False
        self._retry = False
        self._start_lower(t, float(crank))

    def _start_lower(self, t, crank):
        """Into `lower` from `crank`, planning the roll ramp if there is a
        map: (roll from, roll to, duration, accel time, cruise rate)."""
        self._crank = crank
        self._plan = None
        if self.lower_map is not None:
            uc, wc = self.lower_map
            u0 = self.side * crank
            if u0 > uc[-1]:
                w0 = float(np.interp(-u0, -uc, wc))
                d = wc[-1] - w0
                v, a = self.lower_roll_rate, self.lower_roll_acc
                if d < v * v / a:                   # never reaches cruise
                    ta = np.sqrt(d / a)
                    self._plan = (w0, wc[-1], 2 * ta, ta, a * ta)
                else:
                    ta = v / a
                    self._plan = (w0, wc[-1], 2 * ta + (d - v * ta) / v, ta, v)
        self._go("lower", t)

    def _lower_crank(self, dt):
        """The lower's crank goal in the side's frame, `dt` into it."""
        if self._plan is None:
            return max(-self.rest, self.side * self._crank - self.lower * dt)
        w0, w1, T, ta, v = self._plan
        uc, wc = self.lower_map
        if dt >= T:                                 # past the map: crank ramp
            return max(-self.rest, uc[-1] - self.lower * (dt - T))
        a = v / ta if ta > 0 else 0.0
        if dt < ta:
            w = w0 + 0.5 * a * dt * dt
        elif dt < T - ta:
            w = w0 + 0.5 * v * ta + v * (dt - ta)
        else:
            w = w1 - 0.5 * a * (T - dt) ** 2
        return min(self.side * self._crank, float(np.interp(w, wc, uc)))

    def _lift_ramp(self, target: float, dt: float) -> tuple[float, float]:
        """(goal [rad], ramp duration [s]) of the lift, `dt` into it: at
        `lift_dps`, then from crank `lift_ease_deg` on slowing evenly to
        `lift_end_dps` at the lean, and on at that to a target past it
        (None: no slowing; no `lift_dps`: a step)."""
        v = self.lift_rate
        if v is None:
            return target, 0.0
        way = np.sign(target - self._lift_from) or 1.0
        dist = abs(target - self._lift_from)
        fast, creep = dist, 0.0         # how far at full rate, at the end's
        if self.lift_ease is not None and self.lift_end < v:
            creep = min(dist, max(0.0, abs(target) - self.lean))
            fast = max(0.0, dist - max(0.0, abs(target) - self.lift_ease))
        t1, d2 = fast / v, dist - fast - creep
        T2 = 2.0 * d2 / (v + self.lift_end) if d2 > 0.0 else 0.0
        if dt < t1:
            x = v * dt
        elif dt < t1 + T2:
            q = dt - t1
            x = fast + v * q - 0.5 * (v - self.lift_end) / T2 * q * q
        else:
            x = fast + d2 + self.lift_end * (dt - t1 - T2)
        T = t1 + T2 + (creep / self.lift_end if creep > 0.0 else 0.0)
        return (target if dt >= T else self._lift_from + way * x), T

    def engage(self, t: float, crank: float | None = None) -> None:
        """`propped` -> `balance`: the policy takes the bike and the blade
        eases off and folds, as after an automatic hand-off. With `crank`
        [rad], the blade is held from where it IS -- the prop's crank was
        let go, so its goal says nothing about the blade."""
        if self.phase != "propped":
            raise RuntimeError(f"engage from {self.phase}, not propped")
        self._side_from_let_go(crank)
        self._hold = (self.side * self._prop
                      if crank is None or self.prop_current >= 1.0 else crank)
        self._go("balance", t)

    def _side_from_let_go(self, crank: float | None) -> None:
        """A let-go prop's blade is where its crank IS, on the crank's side.
        `balance` and `nudge` build their goals as side x magnitude, so a
        crank moved to the other side by hand (run 261105-142504: propped
        left at -105, set to +103 by hand) was handed off as -103 -- the
        blade whipped across and back -- until the side came from it."""
        if crank is None or self.prop_current >= 1.0 or crank == 0.0:
            return
        self.side = float(np.sign(crank))
        self._prop = abs(float(crank))

    def _abort(self, t, crank):
        self.aborted = True
        self._retract_from = crank
        self._go("retract", t)

    def fallen(self, t: float, roll: float, roll_rate: float) -> bool:
        """True once the bike has lain past `fallen_deg`, nearly still, for
        `fallen_s` -- the auto-up trigger. Call every step while riding."""
        if abs(roll) > self.fallen_rad and abs(roll_rate) < self.still_rate:
            if self._down_since is None:
                self._down_since = t
            return t - self._down_since >= self.fallen_s
        self._down_since = None
        return False

    def step(self, t: float, roll: float, roll_rate: float, crank: float,
             speed: float = 0.0) -> Command:
        """One step. `roll` [rad], `roll_rate` [rad/s], `crank` [rad] and
        `speed` [m/s, ground speed] as the bike measures them."""
        dt = t - self._t0
        s = self.side
        if self.phase == "stop":
            # The caller has zeroed the command; the policy brings the bike
            # to rest before any blade moves. A lie-down started at speed
            # deploys into a bike that is still braking and leaning.
            if speed < self.still_speed or dt >= self.stop_max_s:
                self._swing_from = crank
                self._go("deploy", t)
            return Command(crank)
        if self.phase == "deploy":
            if dt >= self.swing_s + self.deploy_s:
                self._go("kick", t)
            if dt < self.swing_s:       # eased out, at rest at both ends
                f = 0.5 - 0.5 * np.cos(np.pi * dt / self.swing_s)
                return Command(self._swing_from
                               + f * (s * self.lie[s] - self._swing_from))
            return Command(s * self.lie[s])
        if self.phase in ("kick", "settle") and s * roll < -self.abort:
            # Going over the OTHER way, where no blade is down: give the
            # bike back to the policy while it can still catch it (the
            # recoverable set is ~12 deg) and fold the blade away.
            self._abort(t, crank)
            return Command(crank)
        if self.phase == "kick":
            # CLOSED LOOP: kick until the bike leans `lean_on_deg` onto the
            # blade, not for a fixed time. Measured on the detailed
            # drivetrain, a fixed 0.2 s pulse sometimes left the bike leaning
            # away (the policy had parked it there) and it fell the wrong way.
            if s * roll >= self.lean_on or dt >= self.kick_max_s:
                self._go("settle", t)
            # d > 0 moves the rear contact toward -y (balance.lat_gain); the
            # bike leans the other way, so -s leans it onto blade s.
            return Command(s * self.lie[s], policy=False, diff=-s * self.kick)
        if self.phase == "settle" and s * roll < 0.5 * self.lean_on:
            # Not on the blade: bounced off it, or never got there.
            if self._kicks >= self.rekicks:
                self._abort(t, crank)
                return Command(crank)
            self._kicks += 1
            self._go("kick", t)
            return Command(s * self.lie[s], policy=False, diff=-s * self.kick)
        if self.phase == "settle":
            if dt >= self.settle_s and self._park:
                self._prop = self.lie[s]
                self._go("propped", t)
                return Command(s * self._prop, policy=False, limp=True)
            if dt >= self.settle_s:
                self._start_lower(t, s * self.lie[s])
            return Command(s * self.lie[s], policy=False)
        if self.phase == "lower":
            # In the side's frame: from the blade's own side, through centre,
            # to `rest` beyond it.
            u = self._lower_crank(dt)
            if u == -self.rest:
                self._go("limp", t)
            return Command(s * u, policy=False)
        if self.phase == "limp":
            frac = max(0.0, 1.0 - dt / self.limp_s) if self.limp_s > 0 else 0.0
            if frac == 0.0:
                self._go("lying", t)
            return Command(-s * self.rest, current=frac, policy=False)
        if self.phase == "lying":
            if not (self._retry and dt >= self.retry_s):
                return Command(crank, current=0.0, policy=False)
            self.get_up(t, roll)    # the side it lies on NOW
            dt = 0.0
            s = self.side
        if self.phase == "lift":
            if self._lift_from is None:
                self._lift_from = crank
            target = s * (self.deploy if self.hand_off else self.lift_to[s])
            goal, ramp = self._lift_ramp(target, dt)
            if not self.hand_off:
                # BLOCKED: behind its ramp AND not moving -- under
                # `block_move_deg` in `block_s` -- is against something.
                # Held there at full current it trips the servo's overload
                # (run 261026-173521: stopped dead at -64 against a wall,
                # 700 mA, overload 1.2 s later). Lowered back, gently, from
                # where it IS. Lag alone is not it: with the battery on, a
                # crank near its current cap lags 35-58 deg and still lifts
                # (run 261026-175020: a lag-only rule sent 9 of 13 lifts
                # back down while the bike was rising).
                # Nor while the BIKE still gains: run 261026-184729, the
                # crank stopped dead at 100 % PWM and the bike coasted on up
                # 8-10 deg. Only a NEW best roll counts -- run -191739's bike
                # rocked on the wing between 62 and 76 deg at ~1.25 Hz for
                # 2.3 s, crank dead at 650 mA, each upswing restarting a
                # rule that took any rise as progress.
                best = s * roll < self._block_best - np.deg2rad(1.0)
                # Lag behind the ramp, capped at the lean: past it the goal
                # is LIFT_TO's push, which a stalled prop never reaches.
                if min(s * goal, self.lean) - s * crank > self.block:
                    # FORWARD progress only: a stalled crank can slide back
                    # (the sim's does, 13 -> 8 deg), which is not moving on.
                    if self._block_t is None or best \
                            or s * (crank - self._block_c) > self.block_move:
                        self._block_t, self._block_c = t, crank
                        self._block_best = min(self._block_best, s * roll)
                else:
                    self._block_t = None
                    self._block_best = s * roll
                if self._block_t is not None and t - self._block_t >= self.block_s:
                    if self._pump_used < self.pump_s:
                        self._push = True
                        self._pump_from = crank
                        self._go("pump", t)
                        return Command(target, policy=False)
                    self.failed = "blocked"
                    self._start_lower(t, crank)
                    return Command(crank, policy=False)
                # A tolerance, not ==: the ramp's sum lands within rounding
                # of the target, and on one side never exactly on it.
                if self.prop_at is not None and s * crank >= self.prop_at \
                        and s * roll > 0.0 \
                        and ready_for_policy(roll, roll_rate, self.recover_deg):
                    # Far enough out to stand unpowered: stop here, the
                    # goal easing back to the crank (`propped`).
                    self._prop = s * crank
                    self._go("propped", t)
                    self._prop_lead = max(0.0, s * (goal - crank))
                    return Command(goal, policy=False, limp=True)
                if abs(goal - target) < 1e-6 and (
                        self.prop_at is None and ready_for_policy(roll, roll_rate, self.recover_deg)
                        or (dt >= ramp + self.settle_s
                            and abs(crank - s * self.lean) <= self.prop_tol
                            and 0.0 < s * roll < self.fallen_rad    # onto ITS blade
                            and abs(roll_rate) < np.deg2rad(10.0))):
                    self.short = self.prop_at is not None
                    self._go("propped", t)
                    return Command(s * self._prop, policy=False, limp=True)
                if dt > self.lift_timeout_s:
                    # Not up and not blocked: lower back from where the
                    # crank is. A step to the rest dropped the bike.
                    self.failed = "timeout"
                    self._start_lower(t, crank)
                    return Command(crank, policy=False)
            elif ready_for_policy(roll, roll_rate, self.recover_deg):
                self._go("balance", t)
                self._hold = goal                    # the blade stays put
                return Command(goal)
            if dt > self.lift_timeout_s:
                # Did not come up: let go and lie there, and try again from
                # `lying` after `retry_s` (module docstring).
                self._go("limp", t)
                self._retry = self.retry_s is not None
            return Command(goal, policy=self.lift_policy)
        if self.phase == "pump":
            # PUMP the bike's rock on the wing: full push while it swings up,
            # limp while it swings back, until the crank is up near the lean
            # (then `lift` with its ramp done, to prop) or `pump_s` passes
            # (then down). Hysteresis on the roll rate. Handing back to the
            # ramp after a partial gain only stalled again, in the sim.
            if s * crank >= self.lean - self.prop_tol:
                self._pump_used += dt
                self._lift_from, self._block_t = s * self.lean, None
                self._block_best = np.inf
                self._go("lift", t)
                return Command(s * self.lean, policy=False)
            if self._pump_used + dt >= self.pump_s:
                self.failed = "blocked"
                self._start_lower(t, crank)
                return Command(crank, policy=False)
            up = s * roll_rate
            if up < -np.deg2rad(5.0):
                self._push = True
            elif up > np.deg2rad(5.0):
                self._push = False
            return (Command(s * self.lean, policy=False) if self._push
                    else Command(crank, current=self.pump_ease, policy=False))
        if self.phase == "nudge":
            u = min(max(self.deploy, self._nudge_from),
                    self._nudge_from + self.nudge_rate * dt)
            # The angle is nudge_to's, which may lie past recover_deg (the
            # bike's prop window is 15); ready_for_policy adds the rate.
            if s * roll <= self.nudge_to and ready_for_policy(
                    roll, roll_rate, max(self.recover_deg,
                                         np.degrees(self.nudge_to) + 1e-9)):
                self._prop, self.nudged = s * crank, True
                self._go("propped", t)
                return Command(s * self._prop, policy=False, limp=True)
            elif dt >= self.nudge_s or not self.onto_blade(roll):
                self._prop, self.failed = self.lean, "nudge"
                self._go("propped", t)
                return Command(s * self._prop, policy=False, limp=True)
            return Command(s * u, policy=False, limp=True)
        if self.phase == "propped":
            frac = 1.0 - min(1.0, dt / self.limp_s) if self.limp_s > 0 else 0.0
            low = (max(self.prop_current, self.short_current) if self.short
                   else self.prop_current)
            cur = low + (1.0 - low) * frac
            if self._prop_lead > 0.0 and dt < self.prop_ease_s:
                self._prop = max(self._prop, min(s * crank, self.deploy))
                lead = self._prop_lead * (1.0 - dt / self.prop_ease_s)
                return Command(s * min(self._prop + lead, self.deploy),
                               current=cur, policy=False, limp=True)
            return Command(s * self._prop, current=cur, policy=False, limp=True)
        if self.phase in ("balance", "retract") and abs(roll) > self.fallen_rad \
                and not self._fell:
            # The policy lost it after the hand-off and the bike is down again
            # (either side). Fold the blade and go back to riding, so the
            # auto-up's own detector tries again from the side it landed on.
            # Without this, balance held a lying bike for balance_max_s and
            # retract waited on a crank pinned under it (fixes_72M, base
            # drivetrain, 2026-10-16: down at 19.8 s, still lying at 24.5).
            self._fell = True
            self._retract_from = crank
            self._go("retract", t)
            return Command(crank)
        if self.phase == "balance":
            # Ease the blade off the floor before folding it. Right after the
            # hand-off the policy leans a few degrees ONTO the planted blade
            # (a kickstand); snatching it away at once dropped the bike onto
            # that side (detailed drivetrain, 2026-10-16). So: creep back to
            # `release_deg`, then retract only once the bike stands upright.
            mag = max(min(abs(self._hold), self.release),
                      abs(self._hold) - self.release_rate * dt)
            eased = mag <= self.release + 1e-9
            if dt >= self.balance_max_s or (
                    dt >= self.retract_after and eased and abs(roll) < self.upright):
                self._retract_from = s * mag
                self._go("retract", t)
            return Command(s * mag)
        if self.phase == "retract":
            goal = self._retract_from - np.sign(self._retract_from) * min(
                abs(self._retract_from), self.retract_rate * dt)
            if abs(goal) < 1e-9 and (abs(crank) < np.deg2rad(5.0) or self._fell):
                self._go("riding", t)
            return Command(goal)
        return Command(0.0)                       # riding: centre, full current
