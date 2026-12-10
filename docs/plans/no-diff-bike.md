# The no-diff bike

> **Status: ACTIVE, stage A built (12-09), B next.** Opened 2026-12-09. A concept bike with
> ONE rear drive servo and a plain rear wheel (a tire, no differential, no
> rollers), simulated as its own variant overlay. Owns: how it is modelled,
> how the sim is used to design its wheels and geometry, and in what order.
> The wings stay as built (one swing servo), because the current bike can
> prototype them. In scope now: stages A-C. Training and hardware (D, E) are
> later.

## Why

The goal is a bike that gets itself back up, on a rear wheel that is simply
a wheel. The omni wheel's bevel differential and 16 geared rollers are a
mechanism that only works at toy scale. A tire on one axle would work at any
size and on any floor.

The built bike says the rest of the design can do without the differential.
The v7 crank policies rode it with the differential forced to 0
(`--zero-diff`, 2026-12-09) and drove well: s1 serviceable, s3 good, s4
doing wheelie turns (`wings-in-the-policy.md`, the v7 section). At rest,
zeroing it took the yaw shake from 69-112 deg/s down to 9-41 deg/s, so the
differential had mostly been making things worse. Get-ups use the wings,
not the rear wheel, so dropping it costs nothing there.

## What it is

| | built bike | no-diff bike |
|---|---|---|
| rear | omni wheel: bevel differential, 16 geared rollers | a tire on one axle |
| rear drive | 2 x XC430-W150, 3:1 belts | 1 x XL330: M077 or M288, each at its own ratio (a BLDC later, maybe) |
| front | the original bike's wheel, crown modelled | a tire designed with the rear |
| steer | XC330, fork offset 0 | likely an XL330; **fork offset stays 0** |
| wings | one swing servo | the same for now; skid pads or rollers later, maybe |
| controller | Pi 3B+, TM151 | ESP32 and the ST IMU from `aow-bike-hw` (`docs/requirements.md`); not critical yet |

**Fork offset stays 0.** The steer axis passes through the front axle, which
is what makes the steering invariant under a 180 deg turn. So trail is set
only by the rake and the front wheel's radius (r_front x tan(rake): 18.7 mm
today at 20 deg and 51.25 mm).

**Both XL330s are options.** Each needs its own drive ratio. The comparison
looked marginal before, with the M077 faster and better (the user's
recollection; `mini-bike.md` stage A has both servos' numbers). Two variant files, as the mini has: `no_diff.yaml` (M077) and
`no_diff_m288.yaml`. One servo at the old belt would give the same top speed
at half the hub torque, since two drives in common mode put both servos'
torque on the hub. The XL330s are weaker again. That costs top speed and
acceleration, not righting.

**The prototype is the current bike.** With `--zero-diff` it already rides
on the Pi.

## The point: the sim designs the bike

The tires, the wheelbase, the rake and the mass layout get chosen in MuJoCo,
before anything is printed or poured. Past changes of wheelbase and rake
barely moved the policies (the rake-20 retrain, `gpu-training.md`: "seems
fine, don't see a huge difference"). So the policy is not the tool for
comparing geometries. The tool is the plant, with as little controller as
answers the question.

The levels, cheapest first. A geometry is judged at the lowest level that
separates it from the others.

| level | controller | answers | tool |
|---|---|---|---|
| 0 | none: released, coasting | passive behaviour. How fast it falls from a small lean, whether the front steers into the lean with the steer limp (self-steer), how far it coasts, whether the front shimmies | new script (stage B) |
| 0.5 | none: an analytic plant model | the open-loop modes against speed (weave, capsize), per geometry, from a linearisation | `control/linearize.py`, if it fits on a tire |
| 1 | a hand-tuned PID, steer from roll, at a constant drive speed | how WIDE the band of gains that balances is, per speed. A wide band is a forgiving bike. No training, no seeds | new script (stage B) |
| 2 | an existing policy, flown out of distribution (v7 with the diff held at 0) | what a trained controller does on that geometry, roughly | `run_drive --teleop`, `analysis/policy/steer_wobble.py` |
| 3 | a policy trained on the candidate | the real answer, for the one or two survivors | stage D, later |

Level 0 likely won't show a self-stable bike at this size and speed (1.2 m/s
top command, ~0.05 m wheels). That's unverified. Even so, a geometry that
self-steers into the lean asks less of the controller, and fall time compares
geometries fairly.

Level 0.5: the LQR never controlled the bike well, but a model of the plant
is a different question, and this plant is simpler: no hub, ring gear or 8 roller axles,
and none of the equality constraints that gear them. Whether
`linearize.py`'s fit clears its R^2 bar on a tire gets checked, not assumed.

Level 1 is the main comparison. It is plant-only, so it needs no retraining
when the plant moves.

## The design variables

| variable | today | lever in the model | notes |
|---|---|---|---|
| rear radius | 51.2 mm (omni) | the tire's radius | bigger rolls over more, but raises the axle and the CoM |
| rear width, crown | 33 mm, flat rollers | width, crown radius, shoulder radius | how the contact point moves with lean; whether the tire touches the floor when the bike lies on a wing |
| rear compliance | rollers' measured solref | `contact_parts.rear_tire` solref and solimp | sink and bounce; the contact patch sets the twist friction a snap turn fights |
| rear grip | mu 0.52 (the front tire's) | friction_sliding, torsional (condim 6) | |
| front tire | 102.5 mm, 24 mm wide, crown 80 mm (model) | the same levers as the rear | no longer has to match the old wheel |
| wheelbase | 0.2005 m | `bike.wheelbase` | `run_drive --wheelbase` already moves the front end in memory |
| rake | 20 deg | `bike.rake_deg` | `run_drive --rake`; with fork offset 0 it is the only trail lever besides r_front |
| CoM x, z | 84 mm ahead of the rear axle, 108 mm up | frame_parts, payload | `analysis/mechanism/cog_placement.py`, `mass_table.py` |
| drive | XC430, 3:1 | the servo block, belt_ratio | M077 or M288, each at its own ratio |

## Designing the tire

**The tire is a design output.** The sim chooses its profile, stiffness,
damping and grip. Then it gets poured (urethane, the hardness chosen to
match) and measured to confirm it hit the target. Toy-sized tires off the
shelf are poor, and pouring our own is what makes the tire designable.

MuJoCo has no tire model, so a tire is three things:

- **The shape.** One primitive or a mesh of revolution with a crown and
  shoulders, as the front wheel already is (`front_wheel.crown_radius`).
  Reuse that geometry for both wheels instead of inventing a second one.
  The profile is the mould's.
- **Compliance.** solref and solimp, in the negative (stiffness, damping)
  form, like the rollers and the front tire (`sim.contact_parts`): a design
  value, labelled by its sink in mm at the bike's weight
  (`analysis/contact/floor_sweep.py`'s convention). Checked on the poured
  tire with `analysis/contact/pivot_drop.py`, as those two were fitted.
- **Grip.** Sliding mu, and twist with condim 6. The torsional term should
  scale with the contact patch; today it is a global GUESS.

Until the tire is poured and measured, its values are `design`, not
`measured`.

## Stages

One thing at a time, on a bike the sim already matches.

| stage | what | state |
|---|---|---|
| **A** | the model: `config/variants/no_diff.yaml` (M077) and `no_diff_m288.yaml`, and a `build_model` branch that builds the rear as one wheel joint with a tire and one drive | built 12-09 |
| **B** | the level 0 and 1 scripts (and 0.5 if it fits): release, coast and limp-steer tests; the PID gain band against speed. Run first on the built bike and on the no-diff stock geometry, so the numbers have a reference | |
| **C** | the design sweep with B's scripts: both tires, wheelbase, rake, CoM, the two drives. Level 2 on the survivors | |
| D (later) | training on the variant: a one-servo `drivetrain_model` on CPU and GPU, and a `bike:` key in the RL config, recorded in the export. Exports as `general_puffer_nodiff_*`, apart from the October probe's `general_rl_nodiff_2` | |
| E (later) | hardware: the poured tire measured and fitted back into A's model; ridden on the Pi bike with `--zero-diff` until the new controller exists | |

## Stage A: the cheap prototype (built 12-09)

As little new structure as makes A-C work.

```sh
mjpython -m aow_sim.run_drive --teleop --zero-diff --params config/variants/no_diff.yaml
mjpython -m aow_sim.run_drive --teleop --zero-diff --params config/variants/no_diff_m288.yaml
```

- **Its own variant**, `variant_of: ../bike_params.yaml`, with its own XL330
  servo blocks (the mini's datasheet values and factory gains). Not built on
  `mini.yaml`. The M288 file is a variant of the M077 one.
- **The tyre** is `bike.rear_tire` (radius, width, shoulder and crown radius,
  mass), built by `build_model._add_rear_tire` with the front's profile
  (`geometry.crowned_wheel_vertices`) and its own contact,
  `sim.contact_parts.rear_tire` (a new `CONTACT_PARTS` entry, absent from the
  built bike). `params.derive_rear_tire` copies its radius to
  `omni_wheel.outer_radius`, which every reader of the rear radius takes
  (the chassis height, odometry, the righting poses). A sweep that edits the
  radius in memory calls it again.
- **Both drive actuators stay.** The tyre is on input A alone
  (`mix_hub_a` 1, `mix_hub_b` 0; `build_model` refuses anything else) and B
  is a dead shaft. With `--zero-diff`, `mix` gives both the same command, so
  the 4-action layout, `DriveController`, odometry and teleop run unchanged.
- **The detailed servo model runs** on input A with the XL330's values: it
  is per input already, so it needed nothing new. The rollers' slop is off.
  The detent stays ON and is inert: its coordinate (ring - hub on the
  inputs) is 0 here, so it applies no force. The v7 policies observe its
  phase, and an env refuses to build without the part.
- **The second drive's parts are dropped** with a new variant tag, `!drop`
  (removes a base key, which must exist): servo B, its pulley and belt.
  Allowances in `params.VARIANT_NEW_KEYS` for `bike.rear_tire` and
  `sim.contact_parts.rear_tire`.
- **Only teleop and the B scripts take the variant.** Training, the GPU path
  and the other analysis scripts still call `load_params()` with no argument.

**The starting tyre** is the omni wheel's envelope (51.2 mm radius, 33 mm
wide) with the front tyre's profile (7 mm shoulders, 80 mm crown) and its
measured contact as a design start, 60 g (GUESS). So the first comparison
changes the rear's mechanism, not its size.

| | built bike | `no_diff.yaml` (M077) | `no_diff_m288.yaml` |
|---|---|---|---|
| mass (model) | 1080 g | 853 g | 853 g |
| belt, servo : wheel | 45 : 15 x 2 drives | 21 : 32 | 32 : 21 |
| wheel no-load | 33.3 rad/s, 1.70 m/s | 31.3 rad/s, 1.60 m/s | 19.6 rad/s, 1.00 m/s |
| stall at the wheel | 1.07 N m (two in common) | 0.35 N m | 0.39 N m |
| plant digest | 917438ae (unchanged) | 6179c754 | ab511fcd |

**v7 on it, the diff held at 0 (12-09).** `general_puffer_5090_v7_s3_80M`,
C MuJoCo, the v7 config with each variant's own drivetrain overlay,
randomisation off, 12 s, last 7 s, 2 seeds each (scratch script):

| command | built bike: v_lon, yaw-rate SD | no_diff (M077) | no_diff_m288 |
|---|---|---|---|
| hold | -0.09..-0.11, 4.9-6.0 deg/s | 0.00, 0.5-0.6 | 0.00, 0.5 |
| +0.6 | +0.97-0.98, 7.9-9.9 | +0.73, 1.5-1.7 | +0.73, 1.7 |
| -0.5 | -0.83, 12.3-14.1 | -0.61..-0.86, 1.4-1.9 | -0.60..-0.61, 1.5-1.7 |
| +1.0 | +1.37, 9.6-10.2 | +1.29, 1.9-2.2 | +0.84, 1.3-1.4 |

No falls anywhere. On the built model the zeroed differential still
overshoots and shakes in yaw; on the tyre the yaw shake is gone, as it
mostly was on the bike with `--zero-diff`. The M288 is capped by its
1.0 m/s no-load. Reverse holds heading worse on the tyre (mean |heading
error| 5-17 deg against 1-2). One policy trained on another plant, so this
says the model runs and is sane, not how good the bike is.

Teleop's controller path was also run headless (`DriveController`, v7 s3,
`zero_diff`, truth sensors): it holds, and a 0.6 m/s command covered 2.84 m
in 4 s, the same as on the built bike's model.

Tests: `tests/test_variants.py` (`pure`: `!drop`, the variant's keys) and
`tests/test_no_diff_bike.py` (`geometry`: one tyre and its contact, the
gearing, the mix check, the mass).
