# The no-diff bike

> **Status: ACTIVE, stages A (12-09) and B (12-10) built, C started (12-10).** Opened 2026-12-09. A concept bike with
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
| steer | XC330, fork offset 0 | XL330-M288 (modelled from 12-10); **fork offset stays 0** |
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
| 0 | none: released, coasting | passive behaviour. How fast a small lean grows, with the steer held by its servo or torque-off (what the steering geometry does by itself), how far it coasts | `analysis/design/passive.py` |
| 0.5 | none: an analytic plant model | the open-loop modes against speed (weave, capsize), per geometry, from a linearisation | tried 12-10 and dropped: see Stage B |
| 1 | a hand-tuned PD, steer from roll, at a constant drive speed | how WIDE the band of gains that balances is, per speed. A wide band is a forgiving bike. No training, no seeds | `analysis/design/pid_band.py` |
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
| **B** | the level 0 and 1 scripts (and 0.5 if it fits): lean growth and coast with no controller; the PD gain band against speed. The stock no-diff layout is the reference | built 12-10; 0.5 dropped |
| **C** | the design sweep with B's scripts: both tires, wheelbase, rake, CoM. Level 2 on the survivors. (The two drives: they don't touch balance; a speed and torque choice) | started 12-10: sweep 1 and the turn tests done |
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
| mass (model) | 1080 g | 853 g at stage A; 648 g from 12-10 (Stage B) | the same |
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

## Stage B: the level 0 and 1 scripts (built 12-10)

`analysis/design/`: `plant.py` (load a bike as `path[:wheelbase=..,rake=..]`,
roll it straight at v, the steer held or torque-off), `passive.py` (level 0)
and `pid_band.py` (level 1). Both default to `config/variants/no_diff.yaml`,
take any number of bikes and a `--tag`, and write
`analysis/design/plots/{passive,pid_band}_<tag>.png`. On the M4: 8 s, and
35 s for the full 1008-flight gain grid (every flight its own job on 10
cores). `pid_band.py --fast` flies every other kp and kd, a quarter of the
flights, in 10 s: coarser edges (0.3 m/s reads 35 % and kp from 3.0), for
screening a sweep, with the full grid on the survivors.

```bash
python analysis/design/passive.py
```
```bash
python analysis/design/pid_band.py
```

**The reference layout** (12-10, the user's calls, in `no_diff.yaml`). The
first results came from stage A's layout, which still carried the built
bike's parts. They are superseded and not kept here.
- The steer is an XL330-M288 (`bike.steering.servo`, a new variant key). Its
  stall, kp, droop and armature are scaled from the XC330's by the same rules
  bike_params uses; its gearbox friction is the XC330's. All are GUESS.
- The electronics are the mini's: ESP32-S3, 2S Li-ion, IMU breakouts. The
  built bike's power board and its holder are gone.
- The righting ballast is 0 g. Its `at` stays, for trying it later as a
  balance lever.
- The front axle has no friction (0.015 N m was the built bike's fork rubbing
  its hub). The drive's pulley and belt sit on the centreline.
- **648 g, CoM 96.7 mm ahead of the rear axle, 100.8 up, 0.04 mm left.** At
  0.7 mm off-centre the bike fell the same way every time and the lower gains
  failed on that alone.

**Level 0: how fast a small lean grows** (`passive_stock.png`). From one
rolling state, two copies are kicked to +-0.5 deg/s of roll; half their
difference grows like exp(lam t). It's fitted over up to 2 s and averaged
over 3 wheel phases (spread mostly under +-0.03). The CoM is centred for the
test, so the reference stays upright.

| v m/s | -0.6 | 0.15 | 0.3 | 0.45 | 0.6 | 0.9 | 1.2 |
|---|---|---|---|---|---|---|---|
| steer held (servo) | 0.7 | 4.3 | 4.1 | 3.5 | 1.0 | 1.0 | 1.1 |
| steer torque-off | 2.8 | 4.3 | 2.7 | 2.8 | 3.1 | 3.6 | 3.9 |

lam in 1/s, lower is easier. Torque-off = no position loop and no back-EMF
drag, the gearbox's friction only (torque off and no command are the same
on the servo, user).
- **Nothing is self-stable,** but above ~0.5 m/s the servo-held steer
  nearly is: about 1 /s, a slow oscillation (~2.6 s period at 0.6). The
  servo's position loop is compliant (kp 1.7 N m/rad), so the front
  deflects ~0.4 deg into the lean and catches it.
- **Torque-off is better only at 0.3-0.45 m/s.** Above that the free front
  over-steers, and it gets worse with speed.
- **At walking pace (0.15-0.3) the lean grows at ~4 /s** whatever the steer
  does. That's the case the geometry sweep has to improve.

**Coast** (drives torque-off, held upright): 4.7 m from 1.2 m/s, 0.77 from
0.3. With no front axle friction left, this is the rear tyre's and the
hub's rolling losses.

**Level 1: the PD gain band** (`pid_band_stock.png`). steer = -(kp roll +
kd roll_rate), 200 Hz, true roll, clipped at 45 deg. The grid is 21 kp
(0.03-300) x 12 kd (0-1 s), each pair flown 6 s from a 15 deg/s kick.
Passes: under 20 deg throughout, under 3 deg RMS over the last 2 s, steer
on its clip under 10 % of that.

| v m/s | passing | kp min | kp max |
|---|---|---|---|
| 0.3 | 39 % | 1.2 | 119 |
| 0.6 | 50 % | 0.03 (grid edge) | 75 |
| 0.9 | 68 % | 0.03 (grid edge) | 119 |
| 1.2 | 72 % | 0.03 (grid edge) | 75 |

- **From 0.6 m/s the band reaches the grid's bottom,** because with kd
  near 1 the held steer barely needs a kp at all (level 0's ~1 /s).
- **The upper edge (75-119) is the steer saturating.**
- **0.3 m/s is the narrow case:** it needs kp above 1.2 at any kd. Pushing
  that edge down, and the passing share up, is what stage C compares
  geometries on.

**Reverse is out of level 1.** The PD balances nothing in reverse, with
either steer sign (checked on stage A's layout). With the CoM ahead of the
rear axle, a steer's first push on the CoM comes from the yaw acceleration,
x_c v (d steer/dt) / L, which flips with v, while the turn's
v^2 tan(steer) / L does not. So reversing is non-minimum phase. v7 does
reverse on the no-diff model, so the plant can be balanced, but not by
this. Reverse stays at level 2.

**Level 0.5 was dropped.** One physics step linearised with
`mjd_transitionFD` gives eigenvalues, but the soft contacts switch within a
step: the same bike at the same speed read 0.2-7.6 /s across 8 wheel phases
4 ms apart (stage A's layout, 0.6 m/s). The paired kick averages along a
trajectory instead, and replaces it. `control/linearize.py` wasn't tried; it
fits the LQR's reduced state.

**Caveats.**
- Truth sensing and no AHRS: the bands are optimistic.
- The XL330 steer and its friction are scaled guesses. A sine sweep like the
  XC330's (`analysis/servo/steer_response.py`) would replace them.
- The drive choice (M077 or M288) doesn't touch balance: the two agreed
  within noise on stage A's layout. It's a speed and torque choice only.

## Stage C: the design sweep (started 12-10)

`analysis/design/sweep.py` moves ONE lever at a time from the stock
`no_diff.yaml` (`plant.LEVERS`: wheelbase, rake, both wheels' radius and
crown, rear width, a 30 g ballast's height) and scores each version at 0.3
and 0.6 m/s. Level 1 uses the `--fast` gain grid. 32 versions take 156 s.
`plant.rolling` now settles with pitch free, so unequal wheels sit at their
own pitch. A version where anything but the tyres touches the floor while
rolling upright is reported and not scored (`plant.frame_on_floor`).

```bash
python analysis/design/sweep.py
```

**Sweep 1 (12-10, `sweep_levers.png`).** Scores at 0.3 m/s unless noted;
stock is crown 80 mm on both tyres:

| lever | best value tried | pass % 0.3 / 0.6 | lam held / torque-off | stock |
|---|---|---|---|---|
| rear crown | 200 mm | 85 / 77 | 0.22 / 0.39 | 38 / 47, 4.1 / 2.7 |
| rear crown | flat | 83 / 74 | -0.09 / 0.08 | |
| front crown | flat | 82 / 77 | -0.68 / -0.80 | |
| front crown | 200 mm | 71 / 74 | 0.84 / 0.87 | |
| rake | 30-40 deg | 35-36 / 52-53 | 4.1 / 3.1-3.6 | |
| wheelbase | 160 mm | 39 / 53 | 3.9 / 2.5 | |

- **The tyres' cross-section decides balance; everything else is second
  order.** A crown of 200 mm or flat on either tyre lifts the passing share
  from 38 % to 71-85 % and stops the lean growing. A crown of 20-40 mm makes
  it worse (lam 6-7, 20-32 %).
- **Why, as far as checked: the bike stands on its tyres.** A tyre rolling
  on a curved tread pivots about the tread's centre of curvature, a crown
  radius above the contact. With the crown above the CoM (~100 mm up), the
  bike sits below its pivot and rights itself, like a rocking chair. That's
  the textbook mechanism; the sim agrees with it but no derivation was done
  here. Checked directly: standing still, steer held, the 200 mm and flat
  crowns recovered from roll kicks up to 30 deg/s and fell at 60. Stock
  falls from 5. Only the two tyres touched the floor.
- **The margin is limited by the tread's width.** Once the contact rolls off
  the tread onto the shoulder, the bike is unstable again. So for a flat or
  big-crown tyre, width becomes the lever, which this sweep didn't vary
  (rear width at crown 80 barely moved anything).
- **Rake: 0 is clearly bad** (no trail: 18 % passing). 30-40 deg helps at
  0.6 m/s but not at 0.3.
- **Shorter is slightly better**, and so are smaller front and rear wheels.
  The ballast hardly matters at 30 g.
- **Coast** is 1.8-2.2 m from 0.6 m/s across all of them.
- **Invalid:** rear radius 35 mm. The built frame's rear pads
  (`hub_frame_contact_*`) reach the floor, and the bike stood on them. It
  first scored 79 %, which was the frame, not the wheel.

**What this means for the design (user, 12-10):** a fat, flat rear tyre.
The front tyre's profile has to keep a good contact across the WHOLE steer
range. Balancing policies steer mostly straight ahead, rarely past 30-45
deg, but the bike should still work at large steer angles: the plant can do
moves there that RL balance training rarely finds (user). With rake θ,
steering δ cambers the front wheel by about asin(sin θ sin δ) against the
floor: 10 deg at δ = 30, 14 deg at 45, and the full rake, 20 deg, at 90.
(The front is never "off the tread" in the model: past the crown its 7 mm
shoulders round down to the sidewall. What the camber does is move the
contact from the crown onto the shoulder, which turned out to decide which
turns can be held: see Turns below.)

**Turns (12-10).** Straight lines favour the flattest, widest tyre without
limit, so turns got their own level-1 tests. The command is the REAR
WHEEL's speed (the only thing the drive sets) and a curvature, named by its
kinematic steer angle. The controller is the straight-line PD about a
turning operating point, with a steer and a lean feedforward and a slow
trim that walks the lean target until the steer is where it was asked:

```bash
python analysis/design/turn.py --v 0.3 --steers 30,60     # one bike, a few circles
python analysis/design/turn_page.py                       # plots/turn_runs.html: 3D replay + traces
python analysis/design/lean_map.py                        # steady steer against lean, per bike
python analysis/design/profile.py "0@80/?@4"              # draw a tyre profile
python analysis/design/front_sweep.py                     # front width x profile, all scores
```

| | stock no_diff, kp 15 kd 0.1 ki 0.1 |
|---|---|
| tightest steady turn | 60 deg at 0.3 m/s (R 112 mm), 48-50 at 0.6; chaotic at the edge (a 1e-9 rad/s nudge decides 50 at 0.6) |
| without the trim | the PD balances but settles near 0 steer: the point-mass lean is 1-4 deg short |
| first gains (kp 30 kd 0.5) | the steer loop rang at 20-25 Hz and lifted the front off the floor on 30 % of steps; no mesh or contact change helped |
| tight turns | a ~2.2 Hz wobble (steer sd ~3.7 deg): the closed loop near its edge; not the tyre edge, sliding, bouncing, the servo's compliance or a lean pendulum, each ruled out by test |

- **The turn gap.** Holding a lean target and reading the steady steer
  (`lean_map.py`), every rake (10-30) and wheelbase (160-240) jumps at about
  2.5 deg of lean: at 0.3 m/s from ~4 deg of steer to 34-59, so no steady
  turn exists in between. Geometry only moves where the upper branch starts.
- **The gap is the edge of the front's tread.** The jump comes exactly as
  the contact leaves the 80 mm crown for the 7 mm shoulder (5.48 mm off
  centre, ~4 deg of camber): on the crown a degree of camber moves the
  contact 1.4 mm, on the shoulder 0.12. Not the facets: a 65-point shoulder
  jumps at the same lean.
- **A tyre is now its radius of curvature against camber**
  (`geometry.curvature_profile`, knots `camber@rho`; `profile:` on
  `bike.front_wheel` / `bike.rear_tire`, or `front_profile=` / `rear_profile=`
  in `plant.LEVERS`; a `?` camber is solved for the width). The stock splice
  is `0@80/3.927@80/3.927@7`, exactly.
- **Width, 24-50 mm (`front_sweep_width.png`):** not bigger-is-better. An
  80 -> 4 mm taper closes the 0.3 m/s gap with width (36 deg at 24 mm, 12 at
  36, 7 at 42, flat after); the straight-line band rises from 30 to 36-38 %.
  The stock shape made wider keeps its gap and loses tight turns (its 80 mm
  crown is still under the contact at large steer). A 40 mm crown holds 60
  deg at every width but balances on 20-23 % and won't run straight at 0.3.

**Next (sweep 2):**
- **A combined grid:** a flat or big-crown rear at several widths, against
  front profiles (an 80 -> 4 taper, 36-42 mm) from the turn tests.
- **A standing margin:** the largest roll kick survived at rest.
- **The front's mass at width**, held at 60 g so far, and a fork to fit it.

**Caveats.**
- **The tyre contact is MuJoCo's:** a crowned mesh on a plane, with the
  front tyre's measured stiffness. A poured urethane tyre flattens under
  load, which acts like a bigger crown.
- **"Stands on its tyres" also means it resists leaning.** A bike has to
  lean to turn; at these speeds the lean for a turn is small (v^2 / g R),
  but that hasn't been checked.
- **The built bike's real front tread** is a 10 mm flat, modelled as crown
  80 (bike_params, `crown_radius: model`) so the contact point doesn't jump
  across the flat from step to step. A real flat may balance a little
  differently from the model; the crown is a deliberate trade.
- **Sweep 1 is straight lines only,** which favours the flattest, widest
  tyres without limit; the turn tests above are the counterweight.
- **The turn tests' controller is a probe,** a PD with a trim, not a
  proposal; its gaps and wobble are this controller's on this bike.

