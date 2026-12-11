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
this. Reverse stays at level 2 (stage C, "Reverse", puts numbers on it).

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
python analysis/design/turn_page.py                       # plots/turn_runs.html: the current bike at 0.3-1.2 m/s, 3D replay + traces
python analysis/design/lean_map.py                        # steady steer against lean, per bike
python analysis/design/profile.py "0@80/?@4"              # draw a tyre profile
python analysis/design/score_sweep.py --tyre front        # front width x profile, all scores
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
- **The front is chosen (12-10): the 80 -> 4 taper at 36 mm,**
  `config/variants/no_diff_c1.yaml`, a variant of no_diff.yaml so every
  figure above stays reproducible. Later sweeps start from it.
- **Rear, 24-50 mm, on that front (`rear_sweep_width.png`,
  `score_sweep.py --tyre rear`, 292 s).** The crown radius is the lever, not
  the width, and it trades the straight line against turns, as sweep 1
  predicted:

  | rear (width 30-50 mm) | PD band 0.3 / 0.6 | turn gap 0.3 | tightest 0.3 / 0.6 |
  |---|---|---|---|
  | 80 mm crown, 7 mm shoulder (as is) | 33-38 / 44-45 % | 8-9 deg | 50-60 / 45-50 |
  | 80 -> 4 taper | 33-35 / 44-47 % | 12-16 | 55-60 / 45-50 |
  | 40 -> 4 taper | 27-29 / 33-38 % | 18 | 55 / 45-50 |
  | 200 -> 4 taper (nearly flat) | **82 / 77-79 %** | **43-54** | **30** / 45-50 |

  Width hardly matters from 30 mm; at 24 mm the stock shape's gap is back
  to 36 deg (the rear's own tread edge, as on the front). The flat rear
  more than doubles the gain band at every width, but at 0.3 m/s it holds
  no steady turn between a few degrees and ~50, and nothing tighter than
  30 deg. At 0.6 m/s every rear has a gap of ~2 deg. So the rear stays the
  80 mm crown at 30-36 mm for now. The tightest column is at the chaotic
  edge (+/- one 5 deg step), and the wobble panel is sparse because its
  fixed 60 / 50 deg turns fell on most bikes.
- **The crown, 80-200 mm at 36 mm wide, each tapering to 4 mm
  (`rear_sweep_crown.png`, `both_sweep_crown.png`; `score_sweep.py --crowns`):**

  | crown | rear only: PD 0.3 / 0.6, gap, tightest 0.3 | both tyres: PD 0.3 / 0.6, gap, tightest 0.3 |
  |---|---|---|
  | 80 | 35 / 44 %, 13 deg, 60 | 33 / 44 %, 13 deg, 60 |
  | 100 | 38 / 53 %, 13, 60 | 52 / 67 %, 39, 50 |
  | 120 | 45 / 65 %, 13, 55 | 82 / 80 %, 53, 40 |
  | 150 | 70 / 80 %, 33, 50 | 82 / 79 %, (4), 10 |
  | 200 | 82 / 79 %, 54, 30 | 82 / 77 %, (3), none |

  The front wants the 80 mm crown: anything rounder at both ends opens the
  gap. The rear alone takes up to 120 mm for +10 / +20 points of band with
  the gap unchanged. The bracketed gaps are not small gaps: those bikes
  never reach the upper branch within the lean map's 10 deg, and hold
  nothing past 10 deg of steer at 0.3 m/s.
- **Chosen (user, 12-10): one tyre at both ends, the 80 -> 4 taper at
  36 mm,** `config/variants/no_diff_c2.yaml`, for simplicity over the 120 mm
  rear's extra band. It scores as c1 does. Its turns:
  `turn_page.py` (`plots/turn_runs.html`, which now follows the current bike):
  steady at 50 deg / 0.6 m/s and 60 / 0.3, falls at 60 / 0.6 and 70 / 0.3.

- **The corner isn't the turn limit (12-10).** In c2's tightest turns the
  front rides the 4 mm corner (camber 22-28 deg, contact 15.5-15.9 mm off
  centre of 18) and the falls are the front sliding out (slip angle -13 deg,
  then the steer runs to its stop; steer torque ~0.1 of 0.6 N m). But
  softening the corner (`score_sweep.py --tyre both --knots "0@80/?@{}"`,
  4-12 mm at 36 and 42 mm, `both_sweep_corner.png`) holds nothing tighter
  than 60 / 50 deg anywhere, and at 36 mm opens the gap (8 mm: 34 deg, 12:
  41) because the corner eats the crown. Friction doesn't move it either:
  every contact's friction at 0.8 or 1.2 (from 0.52) still holds 60 / 50
  and falls at 65 / 55 (checked by hand with `turn.fly`, not scripted). So
  the limit is this probe controller at large steer, where curvature goes
  as tan(steer) and a degree of steer error is a large change of path; the
  4 mm corner stays.

- **Rake against wheelbase on no_diff_c2 (12-10, `score_sweep.py --vary
  rake=10,...,35 --by wheelbase=0.12,...,0.2005`, 470 s,
  `score_sweep_rake_wheelbase.png`).** Tightest turns as RADIUS, since a
  shorter bike needs less steer for the same circle:

  | wheelbase | rake 15-20: PD 0.3 / 0.6, gap 0.3, tightest R 0.3 / 0.6 mm |
  |---|---|
  | 120 | 35 / 64-68 %, 10-12 deg, 104-107 / 215-221 |
  | 140 | 36-38 / 56-59 %, 8-12, 104-122 / 173-178 |
  | 160 | 38-39 / 48-50 %, 8-12, 98-116 / 166-170 |
  | 180 | 33-38 / 39-47 %, 10-12, 108-111 / 186-192 |
  | 200 (now) | 32-35 / 41-47 %, 12-13, 120-123 / 179-208 |

  - **Rake 15-20 at every wheelbase.** From 25 the 0.3 m/s turn gap opens
    (26-43 deg); 35 holds nothing past 30 deg at 0.3 (its small "gap" is
    the lean map never reaching the upper branch); 10 loses the tight 0.6
    m/s turns (R 280-350 mm). Rake here also moves trail (fork offset 0:
    trail = r tan rake, 9-36 mm).
  - **Shorter is better down to ~140 mm.** The 0.6 m/s band rises (47 ->
    56-59 % at 140) and the 0.3 band holds; the tightest circles are as
    tight or tighter (0.6 m/s: ~170 mm against ~180-210). At 120 the band
    rises again but the 0.6 m/s circles open up (215-221 mm).
  - **Why shorter helps at 0.6 m/s** (full grid, rake 20, by hand): the
    stable gains extend DOWNWARD, kp from 1.2 (200 mm) to 0.75 (160) to
    the grid's floor of 0.03 (120) at small kd; the top end barely moves
    (30-48). A degree of steer moves the wheels' line under the CoM
    faster on a short bike (lateral acceleration ~ v^2 / L x steer +
    v a / L x steer rate, a the CoM's distance from the rear contact), and
    the CoM stays ~86-97 mm ahead of the rear axle, so a / L goes 0.48 ->
    0.72 and the front carries most of the weight. At 0.3 m/s the lower
    edge stays at kp ~2-5 for every wheelbase: something else sets it
    there (not established).
  - **At 0.9 and 1.2 m/s (`score_sweep.py --vary wheelbase=... --by
    rake=15,20 --speeds 0.3,0.6,0.9,1.2`, 291 s,
    `score_sweep_wheelbase_rake.png`).** The straight line gets easier
    with speed and wheelbase stops mattering: 58-74 % at 0.9 and 1.2 for
    every wheelbase from 140, no turn gap (under 1 deg). The 120 mm bike at
    rake 15 won't run straight at 1.2. Turns get much wider: the tightest
    held is 20-30 deg of steer at 0.9 (R 360-530 mm) and 10-20 at 1.2
    (R 455-970), with the steps at 10 deg so these are coarse. Two causes,
    both measured on the 160 mm bike:
    - **The rear slides.** Rear slip reaches -7 deg at 0.9 / 20 and -25
      at 0.9 / 25. With every contact's friction at 1.0 (from 0.52) one
      more step holds at each speed (0.9: 30 deg; 1.2: 20). Unlike at
      0.3-0.6 m/s, friction is a real limit at speed.
    - **The wide tyre needs extra lean.** On its corner the contact sits
      ~15.6 mm inboard, so the bike leans ~8-9 deg past a point-mass
      bike's lean (0.9 / 20: -18.6 against -10.2) to keep its CoM over the
      contact, and that lean is what the trim and the 25 deg fall margin
      run out of.
  - **The CoM, separated from the wheelbase (`com_x` in plant.LEVERS:
    the chassis's centre of mass moved in the model, mass and inertia
    unchanged; `score_sweep.py --vary com_x=-40,...,60 --speeds
    0.3,0.6,0.9,1.2`, 174 s, `score_sweep_com_x.png`), on the 200 mm bike
    (CoM 97 mm ahead of the rear axle, 48 %):**

    | com_x (CoM at) | PD 0.3 / 0.6 / 0.9 / 1.2 | gap 0.3 | tightest R 0.3 / 0.6 / 0.9 / 1.2 mm |
    |---|---|---|---|
    | -40 (28 %) | 29 / 48 / 53 / 53 %, not straight at 1.2 | 10 | 149 / 254 / 586 / - |
    | -20 (38 %) | 30 / 50 / 59 / 65 % | 12 | 149 / 213 / 586 / 1210 |
    | 0 (48 %) | 35 / 47 / 65 / 68 % | 13 | 123 / 179 / 370 / 586 |
    | +20 (58 %) | 38 / 47 / 64 / 70 % | 29 | 149 / 179 / 370 / 586 |
    | +40 (68 %) | 36 / 45 / 67 / 68 % | 32 | 149 / 179 / 370 / 1210 |
    | +60 (78 %) | 32 / 52 / 65 / 62 % | 7 | 254 / 213 / 586 / 1210 |

    - **The short wheelbase's 0.6 m/s gain is the length, not the CoM.**
      The 200 mm bike with its CoM at 68-78 % (where the 120 mm bike's
      sits) balances on 45-52 % at 0.6 m/s, against 68 % for the 120 mm
      bike. So the 1/L in the steer's authority does it.
    - **Mid-wheelbase is best for turns.** Back (-20, -40) widens the
      0.6 m/s circles (213-254 mm against 179) and fails to run straight
      at 1.2; forward (+20, +40) opens the 0.3 m/s turn gap to 29-32 deg;
      +60 holds only 40 deg at 0.3.
    - Caveat: at 1.2 m/s "held" means not fallen. The turn page's 1.2 /
      20 run drives a 350 mm circle for a 586 mm command, rear slip -25
      deg: a slide.
    - **A drift on purpose (by hand, not scripted).** That slide comes from
      the trim walking the lean out (-15 deg at 1.5 s to -22 at 8 s) until
      the rear, carrying 52 % of the weight and driving, lets go (slip -4
      -> -14 -> -22 deg); the ground speed falls to ~0.9 m/s with the rear
      wheel still at 1.2. Holding a fixed lean with lean_map's PD, ramped
      over 6 s: at 1.2 m/s, 22 deg settles into a steady drift (rear slip
      -20 +/- 2, front -3, ground 0.94 m/s, R 381 mm on 10 deg of steer,
      whose kinematic circle is 1.2 m). 20 deg only slips (-10); 24 and
      up fall. At 0.9 m/s every lean from 20 falls. A ~2 deg window, at
      the top speed only.
  - **The PD band has ~2-3 points of noise:** c2 itself reads 33 / 44 %
    in the crown sweep and 35 / 47 % here, from a 0.004 deg difference in
    a solved knot. Read differences under ~5 points as equal.

**Reverse (12-10, on no_diff_c2).** Stage B's reading holds, with the
numbers now behind it. Reversing, the steer's first push on the CoM
(x_c v d(steer)/dt / L) opposes the turn's (v^2 tan(steer) / L), with
x_c the CoM's distance ahead of the driven rear axle. That is a
right-half-plane zero near v / x_c, about 6 /s at 0.6 m/s on the stock
97 mm, against a lean that grows at ~4 /s. A zero that close to the fall
leaves no controller much room. The lever is x_c, so `com_x` moves the
CoM back (`pid_band_reverse_com.png`, fast grid):

| CoM ahead of rear axle | PD band, reverse 0.3 / 0.6 / 0.9 / 1.2 m/s | no-controller lean growth -0.6 m/s | forward (`score_sweep_com_x_back.png`) |
|---|---|---|---|
| 97 mm (stock) | 0 / 0 / 0 / 3 % | 4.3 /s | 35 / 47 % band, all turns |
| 72 mm (-25) | 0 / 0 / 0 / 5 % | | 29 / 48 %, tightest 55 / 50 deg |
| 47 mm (-50) | 0 / 8 / 9 / 11 % | 3.6 | 27 / 45 %, 0.3 m/s straight fails, tightest 45 / 30 |
| 27 mm (-70) | 0 / 12 / 21 / 12 % | 0.6 | 21 / 27 %, nothing turns |
| 17 mm (-80) | 0 / 14 / 18 / 9 % | | |
| 0 (-97) | front unloaded: won't roll on both wheels | | |

- **0.3 m/s reverse never balances,** at any CoM.
- **Faster doesn't help.** At -1.6 / -2.0 m/s the band is 9 / 3 % (stock),
  15 / 14 % (-50) and 5 / 3 % (-70), and every pass is at kp 0.5 or less:
  the steer's authority grows as v^2, so the usable gain shrinks.
- **Geometry doesn't help.** Rake 5 or 35, wheelbase 140 or 260: 0 % at
  -0.6 m/s and 0-5 % at -1.2.
- **An LQR on the fitted model doesn't help.** It was designed on
  `linearize.identify_lateral_model`'s 8-state model, steer only, and
  flown with the 4 ms delay. Forward it balances at 0.3 / 0.6 m/s. In
  reverse every design is stable on the fitted model (R^2 >= 0.985) and
  falls in the sim within 0.3-0.7 s, with or without the delay or a steer
  clip, down to -2.0 m/s. The model is the problem: a +3 deg steer step
  rolls the bike the wrong way for ~0.2 s at -1.2 and -2.0 m/s and for
  over 0.4 s at -0.6, a lag a one-step (5 ms) fit can't see. (Scratch.)
- **The PD's clip was mine.** pid_band clips the steer command at 45 deg;
  the model's steer has no limit, only the servo's torque and speed.
- **Circles with the turn PD don't help either** (turn.fly with v < 0, kp 15 down to 0.05,
  ki 0.1, steer 10-70 deg, -0.3 to -1.2 m/s). Entered from straight, every
  one falls within 0.6-1.9 s. Started already turning (a forward circle
  flown 10 s, every velocity negated: the same lean on the same side),
  every one falls within 0.1-0.9 s. With the CoM back 70 mm the longest
  survives 8.8 s (-0.6 m/s, 10 deg, kp 2 kd 0.3) and none hold 15 s. Run
  from a scratch script, not tracked.
- **A searched controller balances it** (`reverse.py`): steer from roll,
  steer, sideways speed, roll rate, yaw rate and steer rate, the six gains
  found by a cross-entropy search in the full sim. On the stock c2 at
  -1.2 m/s it holds roll to 0.13-0.18 deg RMS and survives 30-50 deg/s
  kicks; at -0.6 it survives 8 deg/s; at -0.3 nothing was found (the zero
  is slower than the fall there). The measured steer and the sideways
  speed carry it: a roll-only PD can't use either.
- **Geometry, scored by the controller found for each bike** (largest
  kick survived for 10 s, both signs). At -1.2 every bike tried balances
  (30-50 deg/s, mostly at the 50 cap), so -0.6 separates them:

  | bike (c2 +) | -0.6 m/s, max kick, seeds 0 / 1 / 2 [deg/s] |
  |---|---|
  | stock | 8 / 8 / 8 |
  | CoM 25 mm back (`com_x=-25`) | 16 / 20 / 20 |
  | CoM 50 mm back | 20 / 30 / 8 |
  | CoM 25 mm forward | 0 / 0 / 0 |
  | rake 5 | 0 / 0 / 4 |
  | rake 10 / 30 | 8 (seed 0) / 12 / 8 / 8 |
  | wheelbase 140 / 160 / 260 | 8 / 8 / 8 (seed 0) |

  The CoM toward the rear axle is the lever, as the zero predicts; 25 mm
  back is a steady 2x and costs little forward (`score_sweep_com_x_back`:
  29 / 48 % band against 35 / 47 %, tightest 55 / 50 deg against 60 / 50).
  Low rake hurts; above 15 and the wheelbase hardly matter. The tolerated
  extra steer delay scatters 0-60 ms between searches on similar bikes, so
  it is not used as a score.
- **Driving it (stock c2).** All three controllers are in `reverse.py`
  (`--mode straight | lean | stand`), and `reverse_page.py` flies the
  found gains into `plots/reverse_runs.html`. Straight: searched from a
  1 deg/s nudge, -0.5 m/s holds on every seed, -0.45 on one of four
  (three of three in an earlier search), -0.4 and slower fall. So the
  slowest straight reverse is ~0.45-0.5 m/s; faster is steadier (roll
  0.05 deg RMS at -2.0). Circles: asking for a steer (the forward turn
  controller's form) only ever settled near zero steer. Commanding a LEAN
  instead, with a seventh gain for a steer feedforward per degree of lean,
  each lean its own search warm-started upward from `LEAN_G0`:

  | v, lean asked | lean held | steer | radius |
  |---|---|---|---|
  | -1.2, 4 | 4.3 | 1.3 | 6.5 m |
  | -1.2, 8 | 8.4 | 3.8 | 2.7 m |
  | -1.2, 12 | 9.8 | 4.8 | 2.2 m |
  | -1.2, 16 | falls at 19 s | | |
  | -0.9, 4 | 2.6 | 0.7 | 12 m |
  | -0.9, 12 | 5.7 | 3.9 | 2.7 m |
  | -0.9, 16 | falls at 15 s | | |

  So reverse circles are ~2.2-2.7 m at best (forward, 1.2 m/s holds
  360-970 mm). The search is fragile: seeded from the straight gains with
  no feedforward it drove straight at every lean asked, and gains copied
  at 3-4 significant figures changed the 8 deg hold to 6.9 deg / 3.9 m.
  The page's gains are pasted at full precision.
- **A track stand, as searched, cheats** (user's idea: stand still, turn the front,
  and drive back or forward to stop the fall). With the steer held at
  steer0, a speed change pushes the CoM sideways by about
  x_c tan(steer0) dv/dt / L, so the drive becomes the balance actuator:
  v_cmd = kp roll + kd roll_rate + kx travel + kv v, the four gains
  searched (from a standing start, 1 deg/s nudge, 10 s), then flown 30 s:

  | steer0 | 30 s from a 1 deg/s nudge, seeds 0 / 1 |
  |---|---|
  | 0, 15, 90 | falls within 1-8 s |
  | 30 | 12-30 s |
  | 45 | holds: roll 1.0-1.4 deg RMS, rocks within 38-109 mm, speed RMS 0.11-0.14 m/s (peaks 0.3-0.8) |
  | 60 | holds (roll 0.46 deg RMS, 60 mm) / 14-18 s |
  | 75 | 15-25 s |

  The searches ran 10 s, so the 12-25 s falls are probably the search
  rather than the angle. The gains drive back when the bike leans away
  from the turned wheel. **It is not a clean stand:** the rear wheel rolls
  only +-4 cm, but the rear tyre is at its friction limit (mu 0.52) 38 %
  of the time at 45 deg (median use 0.80), skidding sideways, and over
  30 s the bike wanders round a loop ~40 cm across (rear hub 2.1 m of
  path, 0.37 m net). **And it hops the rear (user, from the page):** the
  rear tyre is off the floor on 13-19 % of control steps, its load
  swinging 0 to 1.4-1.6x the bike's weight (micro-hops, the hub moving
  0.1-0.2 mm), and the bike creeps sideways while it is unloaded. So the
  stand as found is the search exploiting the contact, not a result. A
  stand worth believing needs a cost that penalises rear unloading and
  skid; not done.
- **Left for later:** the wings (a blade on the floor as an outrigger,
  which is how v7 reverses on the no-diff model), and turning round
  instead of reversing (the tightest forward circle is ~170-180 mm).

      B=config/variants/no_diff_c2.yaml
      python analysis/design/pid_band.py "${B}" "${B}:com_x=-25" "${B}:com_x=-50" \
          "${B}:com_x=-70" "${B}:com_x=-80" --fast --speeds=-0.3,-0.6,-0.9,-1.2 --tag reverse_com
      python analysis/design/score_sweep.py --vary com_x=-70,-50,-25,0 --tag com_x_back
      python analysis/design/reverse.py "${B}" "${B}:com_x=-25" "${B}:com_x=-50" \
          "${B}:com_x=25" "${B}:rake=5" "${B}:rake=30" --speeds=-0.6 --seeds 0,1,2

**Next (sweep 3), from no_diff_c2:**
- **Tyre mass,** a design lever rather than a given: front (steer inertia,
  spin) and rear, each held at 60 g so far, and a fork to fit the front.
- **A standing margin:** the largest roll kick survived at rest.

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

