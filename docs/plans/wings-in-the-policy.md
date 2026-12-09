# Wings in the policy loop

> **Status: opened 2026-12-07. The CPU env is built and two 20M driving runs on
> general rules trained: they drive, turn and get up, always leaning on a blade.
> `run_bike` flies them, not tried on the bike. Next: drive one, then fix the
> blade's contact in the sim ("On the bike", below). Everything GPU is not built.** The Pi's
> undervoltage is its own study: `fall-and-undervolt-study.md`.

## What we want (user, 12-07)

- One policy drives, balances and gets up, the crank as its fourth action.
- The same eval grid and reward as the current general policy (v6).
- It may scrape the blades on the floor all the time. Fine at first.

## Every run so far with a wing or the crank in it

All SB3 on the CPU, one seed each. No GPU run has had them: v3 to v6 carry the
righting module as dead weight (`righting_rigid`).

**In the drive policy**, every episode ending at 60 deg of roll:

| run | steps | setup | what happened |
|---|---|---|---|
| `general_wings` 08-14 | 6M | both wings open together (the old mirrored pair), from step 0, cheap | Held them at 89 deg as bump stops that catch at ~5 deg of roll; 8-9 % of the weight on them. The best driving of the four (track 0.88) and crab at 0.65-0.70. Fell 20/20 with them forced shut |
| `general_wings2` 08-14 | 6M | the same, price ramped 0.05 -> 1.0 | Held them lower (67 deg), rolled to 38-43 deg and was caught harder, 24 % of the weight. Crab back to 0.27. Fell 20/20 forced shut |
| `general_wings3` 08-14 | 6M | shut until difficulty 0.5, price ramping too | Never used them (0.1 deg): they opened just as they got expensive. Drove fine, and flicked its 180s |
| `general_wings4` 08-14 | 6M | open from 0.4-0.6, cheap until 0.85 | Never used them (1.4 deg), with ~0.6M steps where they were open and nearly free |
| `general_swing_rl` 08-24 | 6M | the co-rotating pair (one down, one up), geared, opened late | Barely drove (track 0.40, speed 0.01 of the command). **The wing action was wired to nothing in training** (found 10-09), so it says nothing about wings |
| `general_swing_open_rl` 08-24 | 6M | the same, open from step 0 | Same: track 0.54, speed 0, **action not connected** |
| `general_rl_nodiff_2` 10-09 | 20M | the four-bar crank, 100 g tips, rear differential faded out, a wing touching = a fall | The only drive run with a connected crank. Survived 20/20 with no touch, crank ~60 deg on average; balanced without the differential. Heading poor (37 deg), drove reverse commands forwards. A one-off probe, not to be repeated (user) |

The swing runs' "wing duty 0" against "70 %" is settled: the eval's metric was
broken for a signed wing. The 70 % was what the policy ASKED for, on a channel
that moved nothing.

**The get-up alone** (11-03, XC330 crank model, drives held, 3M steps):

| run | setup | what happened |
|---|---|---|
| `righting_rl` | action = the crank goal's rate | Learned to lie still: going over cost 50, a lift paid ~12. Not exported |
| `righting_rl_v2` | action = a goal around 110 deg plus the current; starts lying | Props in 1.0-1.3 s at servo strength 0.7-1.0, never over the top; nothing lifts at 0.6. Catches falls it never trained on |
| `righting_rl_v3` | the same, 60 % of starts mid-fall from 60 deg | Same scores as v2, trained on what it would be handed. Never flown on the bike |

One policy for all of it was sized up on 11-03 and not trained: of 40 random
episodes from lying, none got up.

## What they say

- **An upright bike that cannot fall has no use for a wing.** Open early it
  leans on them; open late it ignores them. Ending the episode at 60 deg is
  why: the case where a wing pays never happens.
- **Getting up is learnable**, if the action is centred on a get-up, so random
  exploration finds one, and lying still does not pay.
- **Leaning on the wings is not all bad**: it drove best and crabbed best. The
  old pair could hold both down at once. Today's crank puts one down at a time.
- **Not tried: driving and getting up in one run.**

## Built: the CPU env (12-07)

`config/rl/rl_general_getup.yaml`, `rl_general_v6.yaml` with these changes.
All are off by default in `GeneralEnv`, so no other config or policy changes.

| | v6 | here |
|---|---|---|
| the righting module | welded, dead weight | live, its crank on the XC330 model |
| 4th action | -- | the crank's GOAL, as an offset from a centre (below) |
| observations | 20 | 22: crank angle and rate |
| past 60 deg of roll | the episode ends, -50 | it goes on, -10 once per fall |
| what it earns | v6's terms | the same x an upright factor: 1 to 10 deg, 0 by 60 |
| starts | upright | 75 % upright as v6's, 25 % lying, half on each side |
| a tripped crank | -- | the bench's overload law; -10 and the episode ends |
| servo strength | -- | 0.8-1.05 |
| commands | the full mix | hold and turns on the spot, for this small run |
| action noise at the start | std 1 | std 0.37 |

**The centre is what makes it learnable.** With a zero action the crank goal is
stow while riding and, once the bike is over (25 deg), 110 deg toward that side
until it is upright again (`general_spec.crank_side`, `crank_goal`), eased on
the way out as the bike's own lift is. The policy's offset spans the whole
stroke, stow included. So **a zero action already gets up**: 96 of 96 starts
at servo strength 0.8 to 1.05, going over the top first in 12. Centred on stow,
0 of 120. A get-up rate is therefore no sign of learning on its own; a policy has
to keep it while it stands and turns.

**The reward.** Upright it is v6's to the bit (tested). Lying still earns about
0: without the factor a hold command would pay it in full. The upright cost
fades too, or lying would cost 0.8 a step and tripping the crank to end the
episode would pay. `penalty_fall` is 10, not 50: at 50 a first wobbly get-up
costs more than lying still, which is what `righting_rl`'s first run learned.

**What four smoke runs taught (0.5-0.6M steps, ~10 min each, one seed).**
The first two started half the episodes down, lying or mid-fall:

| | first | second |
|---|---|---|
| the centre | faded with roll, 25 to 15 deg | latched to upright, the lift eased |
| the upright factor | 1 to 15 deg, 0 by 75 | 1 to 10, 0 by 60 |
| got up and stayed, of 12 | 6 | **12**, 1.2 s |
| what it did | hung at an 18-20 deg lean on a half-raised blade, paid 94 % | props at 5-7 deg |
| turns on the spot right, of 5 | 4 slowly (2-4 s) | 4, in 1-1.8 s; -90 fails |

The other two changed only the starts:

| | second: half down | third: all upright | fourth: 25 % lying (**used**) |
|---|---|---|---|
| got up and stayed, of 12 | 12 | 12 | 12, 1.1 s |
| turns on the spot right, of 5 | 4 | 2, falls on the three big ones | **5**, within 4-6 deg |
| falls a training episode, at the end | -- | 0.10 | 0.41 |
| on a blade, held upright 5 s | 77 % | 82 % | 66 % |

Starting upright only, it learns to get up and then stops falling, so over a
long run it would stop practising. One seed each: the starts may not be why the
turns differ. The fourth was trained with the rear wheel's slide in the plant
and flown again without it (12-07): the same, 12 and 5. None is asked for
anything that moves, and they fall on most driving commands.

**It lives on a blade.** Started upright it lets itself down onto one, props
and turns from there; a blade is on the floor 66-82 % of the time
(`traces/getup_smoke.mp4`, the second run). That is the old wing runs' crutch, and a prop at
6 deg earns everything balancing does. The user is fine with scraping, so the
5M run goes as it is. If balance does not come by itself, the knobs are, in
order: start the factor nearer 0 than 10 deg, then a price on
`blade_frac`.

### The pilot (5M steps, 12-07): it never balances

`general_rl_getup`, ~75 min on the remote. Got up and stayed 12 of 12, turned on the spot 5
of 5 within 3-10 deg. Started upright, it tips ITSELF to just past 25 deg, where
the crank's centre comes to the prop, and is caught in 0.24-0.66 s; it stands
and turns there, about a tenth of its weight on the blade, the front wheel
often across and the rollers swinging the back round. With the crank held at
stow it falls 12 of 12. `falls/blade_frac` was flat at ~0.5 from 1M on.

Two attempts to make it balance, 2M steps each, both dropped (the code too):

| | standing upright | crank at stow |
|---|---|---|
| a bike on a blade (or within 0.3 s of it) earns 60 % | on a blade within 0.65 s, 12 of 12 | fell 12 of 12 |
| that, and an episode started upright ends on tipping past 25 deg | tips over in 0.4-1.8 s | -- |

The second's upright episodes were so short that nearly all its steps went to
the lying ones.

### General rules (user, 12-07)

`config/rl/rl_general_rules.yaml`. Say WHAT, not how: do what the command says,
use little motor power, do not fall or trip the crank. Balancing, leaning and
resting should each show up where they are the best answer, and if leaning wins
everywhere, that is the answer. Against the pilot:

- **v6's driving commands**, on its curriculum. The pilot had none.
- **Starts**: 40 % upright, 30 % propped on a blade, 30 % lying. Fixed, not on
  a curriculum.
- **`w_power` 3**: the sum over all four motors of (torque / stall)^2, at any
  speed. The pilot's propped hold would pay 15 % of its reward for it, a bike
  doing nothing on its blade under 1 %. (`w_copper` does not see the drive
  motors under the detailed drivetrain, only the steer.)

The 0.5M smoke run gets up 12 of 12 and starts to drive, at ~0.26 of the
command forwards; on the blade 64 % of the time standing, 23 % at 0.6 m/s.

**The blade's drag will not push it off**: a tenth of the weight at mu 0.1 is
~0.1 N. If driving favours balancing it is in the turns.

**Later: rest.** No command for a while and it leans on its blade with every
motor quiet (the linkage holds a prop unpowered). An input set by the Pi after
x s, not learned: the CPU policy has no memory and the wait stays a setting.

**Eval.** The 20-command grid is unchanged and starts upright; a fall still
counts at 60 deg, though the episode goes on. Beside it, `getup_*`: 12 starts,
lying and mid-fall, both sides: got up, still up at the end, how fast,
overloads.

**Replay.** The crank block is in the move file and `DriveController` computes
the same goal (tested), in teleop and on the bike ("On the bike", below).

### The two driving runs (20M each, 12-07): they do everything, on a blade

`general_rl_rules` on the measured wheel contact (it bounces) and
`general_rl_rules_dead`, the same config on the old contact without the bounce
("The sim first?", below). One seed each. Both exports are the best-scoring
snapshot: 8M and 20M. Each flown on both floors:

| | rules, bouncy | rules, no bounce | dead, bouncy | dead, no bounce |
|---|---|---|---|---|
| 20-command grid, no fall | 20 | 20 | 18 | 20 |
| track | 0.748 | 0.759 | 0.755 | 0.771 |
| speed / command, forward | 1.05 | 1.03 | 0.95 | 1.06 |
| speed / command, reverse | 0.94 | 0.97 | 1.02 | 1.13 |
| got up and stayed, of 12 | 12, 1.1 s | 12, 1.2 s | 12, 1.1 s | 12, 1.1 s |
| crank held at stow, 60 drives | fell 60 | fell 60 | fell 60 | fell 60 |

- **The contact did not change the answer.** Both put a blade out in the first
  2 s and ride at a 4-10 deg lean with the crank at 101-111 deg, at every
  speed. The no-bounce one mostly swings it out without tipping itself past
  25 deg first (at most 9-14 deg in 7 of 8 commands; `general_rl_rules` 26-31 in all).
- **The blade holds it up while driving.** It touches only 10-35 % of the time,
  but it is skipping: the contact force averages 11 % of the weight at 0.6 m/s
  and 12 % standing (`general_rl_rules`, one run each). Stop the blades touching the floor at 4 s,
  nothing else changed, and it passes 25 deg of roll 0.2-0.3 s later, 48 of 48
  for both.
- Neither the score nor `falls/blade_frac` (~0.32) moved much after ~4M steps.
- **Balancing would pay a little more when driving.** Reward per step after the
  first 2 s, v6 s1 (which balances, the module welded) scored by the same
  rules, 4 seeds:

  | command | leaning (`general_rl_rules`) | balancing (v6 s1) |
  |---|---|---|
  | stand | 2.77 | 2.67 |
  | 0.6 m/s | 2.57 | 2.75 |
  | 1.0 m/s | 2.51 | 2.66 |
  | 0.6 m/s, turn 90 | 2.61 | 2.72 |

  Over half the leaning one's motor-power cost is the crank pushing (0.06 of
  0.11), though a still prop needs none. So the rules do not favour leaning on
  the move; it finds the blade first and never learns the other way. v6 is the
  worse of the two at reverse 0.8 m/s and at turning round at 0.6 m/s.

- **At speed it lifts the blade for up to a second** (seen in teleop by the user,
  then measured: 6 x 15 s a speed, from standing). Share of the time inside a
  gap of 0.2 s or more without a touch, and the longest gap:

  | | stand | 0.6 m/s | 0.9 | 1.2 | -1.2 |
  |---|---|---|---|---|---|
  | `general_rl_rules` | 0, 0.2 s | 9 %, 0.8 s | 18 %, 0.7 s | 28 %, 1.0 s | 27 %, 1.0 s |
  | `general_rl_rules_dead` | 1 %, 0.3 s | 5 %, 0.4 s | 17 %, 0.8 s | 15 %, 0.7 s | 18 %, 0.8 s |

  Much the same on the other's floor, so it is the policy, not the floor it
  flies on. One seed each. The crank stays out (median 103-107 deg).

**What the crank action is: the blade down on the side it leans.** Replaced by a
fixed goal, 105 deg on the lean side, everything else the policy's, 36 drives
each: fell 1 and 0 (its own: 0 and 0), track 0.86 and 0.85 (0.85 and 0.87). At
110 it fell 5 and 3; at 100 none, track 0.77. `general_rl_rules` gets the blade
out through the latch at 25 deg, the other swings it out itself.

### Two ways of riding (user, 12-07)

**On its wing**: righting in the loop from the start, and it just drives that
way. The two runs above. To be driven first.

**On two wheels, the crank for getting up**: start from a policy that balances
(user: rather than redo the first 5M each time). `rl_general_from_ride.yaml`,
`src/aow_sim/warm_start.py`: the actor is `general_puffer_5090_v5floor_s3_80M`'s,
the crank's inputs and output start at zero, so step 0 is that policy with the
crank stowed and the automatic get-up past 25 deg. v5 s3 because, of the 80M
v5 and v6 seeds, it and v6 s3 never passed 25 deg in 20 commands on either
contact, and v6 s3 hardly reverses (0.18-0.33 of the command; v5 s3 0.98-1.06).

A 1M smoke run (the actor held for the first 300k):

| steps | past 25 deg, of 20 | the same, crank at stow | track | got up and stayed, of 12 |
|---|---|---|---|---|
| 200k (untrained actor) | 0 | 0 | 0.712 | 11 |
| 600k | 0 | 0 | 0.688 | 10 |
| 1M | 0 | 0 | 0.675 | 10 |

It keeps balancing with the crank free, but training has not made it better.
One stretch of updates was far too big (KL 0.2); `target_kl` is in the config
for that, not yet run.

First tried: the crank locked at stow until difficulty 0.5, from scratch. It
reached 0.41-0.43 by 1.5M, and flown with the crank free it fell on 20 of 20,
the crank's output never having been trained. Dropped, the code too.
`general_wings3` and `4` (August) had learned balance first as well, and then
never used the wings, with nothing to get up from.

**A price on scraping**, `w_scrape`: a blade's force on the floor x its sliding
speed, over the weight. The two 20M policies: 0.003-0.006 m/s standing, 0.08-0.10
at 0.6 m/s, 0.15-0.17 at 1.0, ~1.7 summed over a get-up. So a still prop and a
get-up are nearly free. At 5, from scratch (`rl_general_scrape.yaml`, 1M): it
stands on its wing and hardly drives (0.14 of the command forwards). Too
early to judge, but for riding on the wing try ~1.

`swing_wing_*_floor` counts contacts, it is not a force: use `mj_contactForce`.

## The sim first?

`analysis/policy/fall_replay.py` (12-07) flies the bike's own commands through
the sim. Falls per minute of riding (bike: falls / minutes), without the rear
wheel's slide, 4 seeds of every run:

| sim | v4, axle 0.03 | v4, axle 0.015 | v5 s1, axle 0.03 | v6 s1, axle 0.015 |
|---|---|---|---|---|
| **the bike** | **1.8** (9 / 4.9) | **0.7** (2 / 2.8) | **1.3** (6 / 4.8) | **0** (0 / 2.1) |
| today's: mu 0.52, the wheels' bounce | 3.6 | 1.8 | 3.5 | 0 |
| mu 0.52, the old dead contact | 1.0 | 0.8 | 1.6 | 0 |
| mu 0.7, bounce | 1.0 | 0.4 | 0.8 | 0 |
| mu 0.9, the old contact (v4, v5 trained near this) | 0 | 0 | 0 | 0 |

- Today's sim falls 2.0 to 2.8 times as often as the bike. The old one never
  did. The truth is between them.
- The grip matters most. Of those tried, mu 0.52 with the old contact is the
  nearest; mu ~0.6 with the bounce might do as well, not run.
- A too-slippery, too-bouncy sim would teach caution, and v6, the one run on
  it, is too cautious. That is a suspicion: no retrain has tested it.
- Few falls on the bike side, and the commands are open loop (nobody reacts to
  the sim's bike).

## On the bike (12-07)

`run_bike --move general_rl_rules`: a move with a `crank:` block gets the
righting servo as its fourth. The plan (user): drive one of these as they are,
then fix the blade's contact in the sim from the log, then the long run.

| | a normal policy | one that drives the crank |
|---|---|---|
| engage (Enter) | upright within 12 deg | lying, propped or upright, once still |
| past 60 deg of roll | cut | goes on: getting up is its job |
| Backspace, lost link, low pack, a faulted servo | three servos off, the crank holds | all four off |
| stopped by itself | the fall cut | over 25 deg for 5 s (onboard.yaml `getup_down_deg`, `getup_max_s`), or the crank at 0.8 of its overload: all four off until Enter |
| lie down / get up / park keys | the scripted sequence | refused: it gets up itself |
| 9 / 4 and the triggers | the crank | only while it is not engaged |
| [ / ] | Goal Current | the same, from the 785 it trained with |

Engaged standing on a blade, it starts on that side (as a propped training
start does; `DriveController.engage_general`), or it would pull the blade in first.

**In the sim, through the bike's own code and servo registers**
(`tests/test_hw_policy_crank.py`): 16 rides of 40 s, changing speed and
heading every 3 s, from lying and propped on both sides, `general_rl_rules` and
`_dead`. No fall and no cut. The crank draws 150-190 mA on average, and its
overload estimate peaks at 0.08 of the trip.

**What the sim may have wrong, in the order to watch:**
1. The get-up. It is on its wheels in 0.6 s; the bike's scripted lift takes
   1.25 s and went over the top on 12-06 until it was slowed.
2. The blade on the floor. Friction is measured (0.10); its stiffness and bounce
   are the default contact, and the sim's floor has no seams to catch on.
3. The crank's rate: training sees the true one, the bike a 25 ms filter of its
   counts. The rides above fly the bike's.

**First time**: torque off (`bike.sh bench --move general_rl_rules`), Enter, tip
it by hand. The goal stays within 40 deg of the crank, so with the crank out at
+104 tipping it left reads +64, not negative: it must move TOWARD the side it is
tipped to. Then `bike.sh on --move ...` standing on a blade, not
lying, with a hand near it and Backspace ready.

### First ride (261207-151118, `general_rl_rules`): it stands, and slaps the floor

56 s engaged, almost all of it standing still: no servo fault, back up by itself
from 34 deg, and the blade slapping the floor all the time. About every 0.15-0.3 s
it pulls the blade in a few degrees, drops onto it, and answers the jolt.

`analysis/policy/blade_slap.py general_rl_rules --run traces/bike/261207-151118_run
--window 26 50` (standing, no command; 8 stands of 20 s a row; crank speed rms):

| | crank [deg/s] | reversals /s | lean [deg] | stands past 25 deg |
|---|---|---|---|---|
| **the bike, left blade, 24 s** | **110** | **6.0** | **4.2** | |
| blade 4 deg further out than its servo reads | 117 | 4.0 | 4.1 | 3 of 8 |
| 2 further out | 100 | 2.9 | 4.2 | 3 of 8 |
| where it reads | 55 | 1.9 | 4.1 | 0 |
| 2 further in | 20 | 0.3 | 4.3 | 0 |
| 4 further in | 6 | 0.1 | 5.1 | 0 |

**These rows had sensors 9.6 ms old** (the clock bug, "Training speed" below). With
it fixed, at the 0.5 ms step, the same command gives 89 / 56 / 38 / 18 / 5 deg/s
and 2.4 / 1.6 / 0.9 / 0.3 / 0.0 reversals a second, top to bottom: the offset still
decides how much it slaps, but 4 deg no longer reaches the bike's 110.

- **It slaps in the sim too**, and how much hangs on where the blade touches
  (the user's suspicion: the linkage is not perfect). It stands close to the top.
- The bike standing limp on its right blade leans ~1 deg less than the sim at
  the same crank (7.3 at 104.1, 4.5 at 108.9), as if the blade were ~1.5 deg
  further out than it reads.
- NOT the blade's bounce (dampratio 0.1-1.0 on the blades: no more crank), and
  linkage flex or play calms it. More delay makes it worse, and the sim had 9.6 ms
  too much until 12-07; the bike's is ~2.3 ms of sample age (`hw/ahrs.py`) plus
  the gyro's own 1-3 ms. A first comparison without the AHRS model blamed delay: wrong.
- Open: the bike's quick reversals, 6 a second, are more than any offset gives,
  more so with the clock fixed.

**Next run**, `config/rl/rl_general_offset.yaml`: `general_rl_rules` from scratch,
5M, with `randomization.crank_offset_deg: 4`, a different error for each blade
each episode, in the reading and the goal alike. Not a higher price on moving the
crank, which must sometimes swing from side to side quickly (user), and not a
sloped floor (earlier policies did not mind one, user).

**Result: `general_rl_offset2`** (12-07, 5M on the 0.5 ms step and the fixed clock,
exported at 4M; 1h18m at 1070 steps/s). One seed. Both policies on today's sim,
`blade_slap.py general_rl_rules general_rl_offset2 --seeds 8`, 16 stands a row:

| blade, against its reading | crank, rules | crank, offset2 [deg/s] | reversals /s | stands past 25 deg |
|---|---|---|---|---|
| 4 deg further out | 79 | **35** | 2.2 -> 0.7 | 9 -> 3 of 16 |
| 2 further out | 53 | **20** | 1.5 -> 0.3 | 2 -> 1 |
| where it reads | 37 | **16** | 0.9 -> 0.2 | 0 |
| 2 further in | 18 | **6** | 0.3 -> 0.0 | 0 |
| 4 further in | 4 | 3 | 0.0 | 0 |

The driving grid, 4 starts of 20 commands: falls 1 of 80 each, forward speed 1.06 ->
0.96 of the command, heading error 3.1 -> 7.1 deg, drift on a hold 3.6 -> 9.9 cm in
5 s. Get-ups 24 / 24 each, 1.08 -> 1.43 s. So less than half the slapping and somewhat
looser driving, after a quarter of the training. The offsets and the fixed clock
both changed, so which of them calmed it is not known. Not ridden yet.

**Counting the first 3 s of each stand** (the table drops them) it is not better:
85 deg/s against 102 with the blade 4 out, 62 against 41 where it reads (16 stands).
So where the blade is decides how much it slaps, not whether.

**What the slapping is** (12-07, one-off scripts, sim unless said):

- A balance loop at 4-5 Hz, the bike's at 4 Hz: it rolls toward upright, the crank's
  goal jumps ~15 deg in for a step or two, the bike drops back, the goal goes out
  again. The goal never points at the other side. Roll and roll rate drive it; the
  steer moves with it in `general_rl_rules` and on the bike, not in `offset2`.
- It does not pay. The crank goal held at 110 deg and the rest of the policy as is:
  0 deg/s, 3.1 deg of lean with the blade 4 out (5.8 where it reads), no stand lost.
- **In training it does pay**, because exploration shakes the crank goal by 18-21 deg
  (one sigma) every step. Reward a step, 16 stands of 15 s, blade where it reads:

  | | its own crank | held at 110 |
  |---|---|---|
  | rules, no noise | 2.79 | **2.87** |
  | rules, noise on the crank | **2.52** | 1.80 |
  | offset2, no noise | 2.72 | **2.79** |
  | offset2, noise on the crank | **2.51** | 1.95 |

  Whether less noise on the crank stops it needs a run.
- Smoothing the crank's goal on the policies as they are: 40 ms mixed, 100-200 worse.

### The crank as a rate

`config/rl/rl_general_rate.yaml` (12-07), from scratch. **The action moves the
crank's goal** (`crank.rate`), up to 573 deg/s, as the steer's moves its target; zero
leaves the blade where it is. Out goes the centre that jumped between stow and 110 deg
at 25 and 1 deg of roll: it was there for exploration only, and it changed what the
action meant without the policy being told (user: "sounds insane"). It is shown the
last action and the goal's lead over the crank (`obs_prev_swing`). Not the two blades'
angles, which follow from the crank's, and not the servo's current: Present Current is
the BUS current, which does not reflect the blade being backdriven (user).

A zero action no longer gets it up, so it has to be led there. 1.5M steps each, seed 0:

| smoke run | stands on a blade | gets up |
|---|---|---|
| the action is the goal's angle (noise averages to stow, pulls the blade in) | no | no |
| a rate, starts partway up a lift with the goal reset to the crank | yes | no |
| ... the starts keep the lift's goal (`p_partway`) | partly | almost never |
| ... and an episode down for 3 s ends (`down_max_s`) | yes | **12 / 12 in each eval, from 0.5M on** |

The last was the big one: 89 % of the third run's steps were past 45 deg of roll.

**It does not slap**, `blade_slap.py`, 16 stands a row, crank deg/s at the blade 4 out /
as read / 4 in: 1 / 1 / 1, against `offset2`'s 46 / 22 / 2, leaning 4.5-5.2 deg against
3.2-4.3. After its own get-up from the floor, 8 a row: 0.9 / 0.9 / 0.7, `offset2` 61 / 16
/ 1, `rules` 84 / 31 / 7. Driving is early: 11 of 20 commands without a fall at 1.5M.

**A bug on the way**: the standing starts were made on the masses their episode had
drawn, and a light bike goes over the top on the scripted lift. Made that way again, 7
of 32 envs had the left blade only and one had none. `rules` and `offset2` trained so.
Now on the nominal bike (`DomainRandomizer.nominal`).

**Result: `general_rl_rate`** (12-07, 10M, exported at the last eval, its best).
One seed, sim only. `blade_slap.py general_rl_rules general_rl_offset2 general_rl_rate`,
8 stands a row:

| blade, against its reading | crank [deg/s]: rules | offset2 | rate | lean [deg]: rules | offset2 | rate |
|---|---|---|---|---|---|---|
| 4 deg further out | 75 | 43 | **3** | 3.4 | 3.5 | 6.0 |
| where it reads | 35 | 23 | **3** | 3.8 | 3.2 | 6.4 |
| 4 further in | 3 | 3 | **3** | 5.1 | 4.3 | 6.6 |

The rest with the training randomization on (one-off script):

| | rules | offset2 | rate |
|---|---|---|---|
| falls, 6 x 20 commands of 5 s | 3 / 120 | 0 / 120 | 1 / 120 |
| tracking score / heading error | 0.738 / 3.5 deg | 0.683 / 5.4 | 0.704 / 5.4 |
| drift on a 5 s hold | 7 cm | 11 | 28 |
| gets up, lying and mid-fall | 76 / 80 | 76 / 80 | 75 / 80 |
| crank reversals /s, 24 drives of 60 s | 2.5 | 2.0 | **0.3** |
| falls past 60 deg in those 24 min | 3 | 11 | 14 |

- The falls on the long drives are mostly from 1.0-1.2 m/s, within a second of it, and
  it is up again in under a second in nearly all of them.
- Four of the five failed get-ups are one draw of the randomization, which trips the
  crank's overload in all three policies.
- **It can get stuck past 90 deg**: the fifth, and one of the 24 drives. It rolls on to
  110 deg, puts the blade all the way out there, and the blade holds it. It does not
  bring it back in. On the bike `getup_max_s` ends that.

**After teleop (user, 12-08)**, checked with `crank_commands.py` (the 20 commands from
each blade, `analysis/policy/plots/crank_commands.html`) and one-off scripts:

- **Stuck past 90 deg**: all three policies stay there. Bringing the blade in, slow or
  fast, drops it back to lying at 64-74 deg, and `general_rl_rate` gets up from that. No
  start in training has the blade out past 94 deg of roll.
- **It does not turn round standing on a blade**: left 150-170 deg off in all 6 turns of
  170-180 deg. 90 deg works, so do 180s on the move, and the other two policies do all 6.
- **Left**: 61 % of a minute's driving on the left blade, 32 starts; `rules` 68 % and
  `offset2` 74 % on the right. From upright all three take the side they lean to.
- **Angled**: at 1.2 m/s it points 7 deg (left blade) and 11 deg (right) away from where
  it goes, opposite ways. `rules` 3-4 deg.
- **Scrape**: not priced in this run (`w_scrape` absent = 0). 0.13 at 0.8 m/s, 0.18 at
  1.2, against `rules` 0.10 and 0.14; load 15-18 % of the weight against 9-13.
- **Crabbing is possible on a blade**: scripted (front wheel across, ring driven, crank
  still) it goes sideways at 0.22 m/s at half the ring's range and 0.33-0.45 at all of it,
  both ways on both blades, lean at most 7 deg. Heading was not held. `cmd_families` has
  no sideways commands, so no policy here has seen one.

**On the bike** (run 261208-120003, 218 s engaged, driven by the user): no fall and no
slapping. The sim column is the same policy on the recorded commands, 8 runs of 210 s
(one nominal, 7 randomized; ranges over the first four), none fell:

| | bike | sim |
|---|---|---|
| crank, standing without a command [deg/s] | 5 (right wing), 6 (left) | 3 |
| lean, standing, left / right wing [deg] | 6.0 / 7.6 | 4.9-6.0 / 7.3-8.0 |
| heading error, standing on the right wing [deg] | +8 | +6 to +8 |
| drift, standing, left / right wing [m/s] | -0.06 / -0.01 | -0.04 to -0.06 / -0.01 to -0.03 |
| largest roll [deg] | 21 | 12-28 |
| swaps of wing | 6 | 1-2 |
| crank, all of it, swaps too [deg/s] | 51 | 20-31 |
| share of the time on the right wing | 0.33 | 0.17-0.40 |

`general_rl_rules` on the bike was 110 deg/s standing. The bike's speed is its own
odometry. It was set down on its wing and never fell, so no get-up was tried.

**Getting up on the bike** (run 261208-121737): 8 / 8 from lying, 4 a side, the wings
left by hand at 30-42 deg of crank (4 times) and 82-108 (4). Sim: 64 starts, randomized,
crank at 36 or 98.

| | bike | sim |
|---|---|---|
| up and stayed | 8 / 8 | 64 / 64 |
| time to inside 15 deg, crank near 35 / near 100 [s] | 0.52-0.55 / 0.62-0.66 | 0.69 / 0.81 |
| fastest roll [deg/s] | 248-312 | 181-187 |
| peak crank current [A] | 0.55-0.61 (bus) | 0.64 (the model's) |

The bike comes up faster than the sim. **The rear wheel spins while it is down** (user).
It is not needed: with the drive held at zero until 20 deg of roll the sim gets up 60 /
64 in the same time. Past 60 deg nothing is earned for speed or heading, and a wheel in
the air costs almost no power, so little tells it not to.

Corrected: the sim above ran with the crank servo randomized 0.8-1.05 and the rest of the
randomization on. The nominal sim (strength 1) takes 0.60-0.62 s at 242-248 deg/s from the
same cranks; strength 1.1 takes 0.54-0.56 s at 271-276, the bike's 0.53-0.55 and 248-283. So the
bike's lift is about 10 % stronger than the model, above what training covers (1.05).

**Tipped over by hand** (user, run 261208-122752, 118 s engaged, some of it carried): nine
times past 20 deg. Twice, tipped to the right, it ended on its side 45 deg nose up with the
right wing all the way out (crank 112, goal 117, 0.15 A), the rear wheel spinning, until it was
picked up. The sim has the same rest: 85 deg of roll, 48 nose up, on the rear cage, the hub
frame and the wing, either side; `general_rl_rate` pushes the wing out at full rate and stays.
Wing in, it drops to 71 deg and the policy gets up in 0.5 s, as from 110 deg ("stuck past 90").
Pushing further, to 129, does not free either.

**Three smoke runs toward the next one** (one seed each, in the sim):

| | continued from `general_rl_rate` 9.5M, 1M | the same + `w_scrape` 1 | from scratch, 2M: `w_scrape` 1, crab from the start, crank to 129 |
|---|---|---|---|
| scrape at 0.8 / 1.2 m/s | 0.139 / 0.208 | **0.111 / 0.132** | (hardly moves) |
| points off at 1.2 m/s, left / right wing [deg] | +6 / -7 | **+1 / -2** | |
| forward speed / command at 2M | | | 0.11 (`general_rl_rate` at 2M: 0.23) |
| crabs at 0.15-0.3 m/s | no | no | no |

The price works on a policy that already drives. From scratch the run stands still and turns,
and the curriculum still reached 0.93.

**The pose is real** (user held it, run 261208-132554, 53 s still): roll 80.9, nose 46.6 up,
crank 112, on the hub, the rear ring and the wing's corner. The sim: 85 and 47-48, the same
three. The roll is about the raised nose; the axle is tilted 43 deg from level (sim 42).

**It stalled near the top, on the left** (same run as the tips): 22 deg of lean, crank 87 for
3.5 s, then 17 deg at 96 for 1.7; 34 s later 96 again for 2 s. The goal was as far ahead of the crank as
`lead_end_deg` 8 lets it (15.4 and 12.6 deg; 482 and 394 mA), and that did not move it. The
easing is in training too, the same `crank_goal`, but there 0.8 of the servo finishes the lift
from standing still; it takes 0.7 for it to fail. The left costs 5-7 % more current than the right in
the 8 get-ups (13 % on 12-06; the November sim 2 %). Stops of the left crank under load, all recordings:
before the horn drive 71 of 178 below crank 30 and 41 past 90, since then 2 and 3 of 6. With the
servos off the bike gives way at 9-10 deg of lean on the right and 10-11 on the left (user),
the sim between 6 and 9 and between 7 and 10: the friction near the top is about right, and
alike. The idle wing's linkage turns round at crank 72 (the model; user: correct).

**Toward `rl_general_rate2.yaml`**: on from `general_rl_rate` at 9.5M, `w_scrape` 1, starts in
both stuck rests and on the way out of them, the crank to 129. Smoke runs, one seed each:

| | `general_rl_rate` | 1M, `lead_end_deg` 16 | 1.5M, no easing, `w_held` 1 |
|---|---|---|---|
| frees itself from the stuck rests | 0 / 24 | 0 / 24 | **0 / 24** |
| finishes a lift from standing at crank ~82, servo 0.7 | 14 / 24 | 24 / 24 | 24 / 24 |
| over the top, lying, servo 1.2 | 0 / 24 | 0 / 24 | 1 / 24 |
| crank standing on a wing [deg/s] | 3 | 1 | 1 |
| scrape at 0.8 / 1.2 m/s | 0.133 / 0.184 | 0.160 / 0.195 | 0.110 / 0.142 |
| standing turns of 170-180 | 0 / 6 (9.5M: 5 / 6) | 3 / 6, two of them 26 deg off | 0 / 6 |

- The easing can go: pushing at the full lead it goes over the top about never.
- **It cannot learn to get free from there.** `w_held` makes it worth it (return +95 for
  pulling the wing in and going on, -88 for staying), but the crank's output is +1.0 to +1.5 in
  those states, full out, with an exploration sigma of 0.27: it never tries the other way.

- **From scratch it does**: the same starts, `w_held` 1, no easing and no `w_scrape`, 1.5M steps:
  free and up 14 / 24, and 0.49 of the commanded speed forwards. Lying it gets up 21 / 24 at
  servo strength 1 but goes over the top on the way in 10 (19 at 1.2), where
  `general_rl_rate` does in none. Whether that goes with more steps is for the long run.
- So `rl_general_rate2.yaml` is now 10M from scratch, without `w_scrape`, and the price on
  scraping comes after it, on from its checkpoint (`algo.start_from: {checkpoint: ...}`).
- **Pitch** is an input (`obs_pitch`) and nothing prices it. `general_rl_rate` sees it clipped at
  +-7 deg, ten sigma of what its training met: 47 deg nose up reads as 7.
- If the long run does not get free: a rule on the bike, wing in once it has held it down for
  a second, then the policy. It works from both rests in the sim.

**`general_rl_rate2` (10M from scratch, 12-08; the export is its 9.5M)**, not ridden yet. The
sim, both policies on `rl_general_rate2.yaml`'s env:

| | `general_rl_rate` | `general_rl_rate2` |
|---|---|---|
| frees itself from the stuck rests and stays up | 0 / 24 | **24 / 24**, 0.83 s |
| lying, servo strength 0.8 / 1.0 / 1.2 | 18 / 24 / 24 of 24 | 18 / 24 / 24 |
| over the top on the way up, the same | 0 / 0 / 0 | 0 / 0 / 2 |
| finishes a lift from standing at crank ~82, servo 0.7 | 14 / 24 | 24 / 24 |
| crank standing on a wing, at every offset [deg/s] | 2-3 | 8-10 |
| falls in 24 runs of 60 s, changing commands | 10 | 12 |
| drift on a 5 s hold, randomized [cm] | 17 | 2 |
| speed over the command, forwards / back | 1.02 / 1.24 | 0.99 / 1.20 |
| standing turns of 170-180 from a wing | 0 / 6 | **0 / 6** |
| 0.8 m/s forward with a turn of 180 | turns, drives | **drives there backwards** |

- **It does not turn round.** Turns to 120 deg work, 135 mostly, 150 to the right only, and past
  that it stays put. At 2M steps it did all of them, from 5M none of 180: every checkpoint after that is
  the same, so there is no better one to export. `eval_on_blade` saw it
  (`turn_big` heading error 171 deg) and had nothing better to pick. Why is not established.
- **Two 90s instead of one 180** (from a wing, both wings and both ways, so 4 each; gap
  between the snaps 0.1 / 0.2 / 0.3 / 0.5 / 0.8 s): standing 0 / 0 / 3 / 4 / 4 of 4, at 0.6 m/s
  0 / 1 / 2 / 3 / 4. `general_rl_rate` standing 0 / 1 / 4 / 4 / 4. The turn keys lead
  the heading by 35 deg at most, so they never ask for more than it does.
- **Not plainly a matter of more steps.** `general_rl_rules` turns round every time (one 180
  snap, standing and moving), had it by 1M steps and kept it to 20M (grid heading error 3-8
  deg throughout); `general_rl_offset2` has it at 5M. The two rate-crank runs had it and lost
  it. One seed each, and it has always varied by seed (`seed-sweep-and-personalities.md`:
  1 of 8 turned). What fixed it before was `obs_pitch` (`sensor-workstream.md`), on here.
  Worked out there and never trained: `w_head` 1.5 (1.0 now), at which driving there
  backwards no longer pays as well as turning.
- In teleop (user, 12-08) it drives fine and always gets up when knocked over, without the
  stuck pose.

**`general_rl_rate2` ridden** (12-08, runs 261208-194137, 370 s, and 261208-200006, 445 s).
It stands, drives, and mostly gets up when tipped, but nose up on its side it sits for
up to 1.7 s before it brings the wing in, and `run_bike` cut it at 5 s six times.

- **It waits for the front wheel.** In that pose the wheel is in the air and the policy turns
  it; nothing in the code ties the two. The wing came in with the wheel within 22 deg of straight
  in 15 of 16 get-ups (the other 36), from anywhere at the start. Every stuck start in training
  had it straight, so the way out was only ever learned there. The sim does the same: wing in
  after 0.1-0.2 s with the wheel straight, 0.4-3 s at 60-90 deg, and past 90 deg of
  roll sometimes never. The stuck starts now have it at four angles (`general_env._stuck_starts`).
- Straight is not always enough: twice it turned three half turns without letting go, and once
  it did not turn at all (the second run).
- **Engaged while held down** (second run; the user set it there with the servos off): wheel within
  7 deg of straight, right side, up 10 of 10 in 0.6-0.8 s. Wheel 60-85 deg off: right 2 of 4 (1.0
  and 2.1 s, two cut at 5 s), left 3 of 3 (1.1-2.2 s). Both that got up on the right first pushed the wing
  further out, 94 -> 127 and 103 -> 126. The sim has the same side worse: nose up with the wheel
  90 deg off, wing in after 1.8-2.0 s on the right and 0.9 on the left. Nothing makes the policy
  treat its sides alike.
- **The first run's crank stopped at 116.9 deg**, the model's range, where the policy had asked
  for up to 129 and was told it had it. `DriveController` uses the policy's own cap now; the
  second run had it (129.0). It did not help there: 4 tips cut against 2.
- **It scrapes louder than `general_rl_rate`** (user: forwards, backwards and pivoting). Neither
  had a price on scraping: `w_scrape` has only been in smoke runs, and
  `rl_general_rate3.yaml` is its first full one. The
  logs do not show why. Roll on the left wing, `general_rl_rate` / this: standing 5.8 / 7.5 deg, back
  4.5 / 5.7, forward 6.1 / 6.0, pivoting 5.9 / 5.7; crank current no higher driving. The sim
  on both rides' commands: the same load and scrape below 0.5 m/s, a quarter more load above.
- **Next: `rl_general_rate3.yaml`**, 4M on from its 9.5M: those starts, and `w_scrape` 1.

1M steps of that (a smoke run, one seed), in the sim:

| | `general_rl_rate2` | + 1M |
|---|---|---|
| free and up from the 16 stuck starts, two seeds | 24 / 32 | 32 / 32 |
| wing in, nose up with the wheel 90 deg off [s] | 0.9-2.0 | 0.7-0.9 |
| wing in, past 90 with the wheel 90 deg off [s] | never | 1.6-2.7 |
| scrape at 0.8 / 1.2 m/s forward [m/s] | 0.137 / 0.182 | 0.098 / 0.115 |
| scrape at 0.5 m/s back | 0.058 | 0.066 |
| falls in 24 runs of 60 s | 12 | 14 |
| drift on a 5 s hold, randomized [cm] | 2 | 24 |

It still waits in some of them, and still does not turn 180.

## Getting it onto a pod

The GPU env (`src/aow_sim/gpu/`) refuses this build today. Tried 12-07 on
CPU Warp: MJWarp itself steps the bike with the live four-bar and blades. From
15 deg of roll, crank limp, it lies at 73.74 deg in both it and C MuJoCo, the
crank at -52.9 against -49.7. So the physics is there and the rest is ours:

The recipe to port is `general_rl_rate3`'s (`rl_general_rate3.yaml`): the crank driven at
a rate, so no side latch (12-09). State of each piece:

| | what | where | state |
|---|---|---|---|
| 1 | the XC330 crank servo: command delay, PID at Goal Current, the traced law, gearbox and pin-load friction, and the overload trip (ends the episode) | `gpu/crank.py` (new) | **built 12-09**; `check_crank.py` against righting_servo.c in the loop, 13k substeps from lying, propped, stuck: torque, current, duty, friction and charge to 2-9e-7 of their range, the trip at the same step |
| 2 | the 4th action: `crank_goal` with `rate`, eased lead, the blades' read offsets | `gpu/action.py` `apply_crank` | **built 12-09**; `check_crank_action.py`, 700 steps: goal and ctrl to 3e-7 rad. The trainer's net 3 -> 4 outputs (`aow_bike.cu`) not yet |
| 3 | observation: `swing_angle`, `swing_rate`, `prev_swing`, `swing_lead`; reward: `upright_fade` on what is earned and on the upright cost, `w_power` (4 motors), the crank's `w_smooth` (0.05), `w_held`, `penalty_overload`; `w_scrape` 0 (above) | `obs_reward.py` (`crank_on`), `crank.add_power` | **built 12-09** |
| 4 | falls go on: `penalty_fall` once per fall, the down / up-again state per world, truncation after `down_max_s` 3 s down (a zero score to the curriculum); the trainer's fall rate counts a fall, not the trip | `obs_reward.py`, `env.py` | **built 12-09** |
| 5 | starts: 60 % not upright, of those 20 % lying, 30 % propped, 20 % partway up a lift, 15 % stuck, 15 % freeing; one pool for every world, dropped once on the CPU at 24 a side (a CPU env drops 3): 48 lying, 48 propped, 681 part way, 16 stuck, 168 freeing, a 14 s build | `reset.py` (`StartPool`, `draw_start`) | **built 12-09** |
| 6 | per world at a reset: servo strength 0.8-1.2, the supply, Goal Current 785, the blades' read offsets +-4 deg, the goal (a lift's own, else where the crank is); the servo's ring and the trip cleared | `reset.py` (`reset_crank_worlds`), `crank.reset_crank` | **built 12-09** |
| 7 | wiring: the crank in the substep loop beside the steer's gearbox; the action 4 wide through `export_graph` and `install.sh` (`NUM_ATNS`, `ACT_SIZES` from the graph) | `env.py`, `export_graph.py`, `install.sh` | **built 12-09**; `check_crank_env.py --zero-clock`, the whole env against `hybrid.py`'s (GeneralEnv's hooks on MJWarp) from lying, stuck, propped and upright: obs, reward, crank torque, current, friction and power equal to float rounding at step 1-2, qpos to ~1e-7, then within the env's own chaos (a 1e-6 nudge of the Warp env against itself, from the same state). One exception: lying, equal to step 4, then qpos 4e-5 apart at step 5 (yardstick 2e-7) as the crank swings at 6.4 rad/s, and within the yardstick again from step 10; not traced (the nudge is on a drive shaft, not the crank). `--zero-clock` is needed: the CPU twin's clock runs on from its pool drops, and the steer's delay-line timestamps lose their place in float32. Not yet compiled for CUDA or run on a pod |

SmoothPPO's temporal term is OFF on the GPU since 12-09 (user): on the MinGRU it was 0.5-1.6 %
of PPO's gradient and that policy was no smoother (`gpu-training.md`, the 10-15 run); never
ablated, so the next run is the test. The CPU stack keeps it; the reward's `w_smooth` stays.

Each checked against the Python env on CPU Warp, as the others were
(`analysis/gpu/phase2/check_*.py`). On the CPU the live module costs 1.45x a
step (2.27 ms against 1.57, random actions, one run); not measured on a GPU.

**The wheel play in that run.** Keep it on most seeds and zero it on one
(`CONFIGS=` gives each seed its own config). v4, the first trained with play
(front axle 1.0 mm, headset 1.5, rear axle 2.5), shook 4x less on the bike, but
it got the sawtooth detent in the same run, so which did it is not known. Flying
v4, the sim WITHOUT play is the nearer to the bike (7-12 Hz roll rate 3.2-3.3
deg/s against the bike's 4.0; 7.6-8.1 with it), before the front was tightened.
The play is not v6's caution: v5 had the same. The rear wheel's sideways slide
(v5, v6) is already out of `bike_params.yaml` (12-07). The axle's drag is separate,
0-0.035 N m at random in v6; with the nut left loose (0.015 measured) ~0.02
would do as the top.

## The smallest local run worth doing

SB3 PPO, 32 envs x 512, on the M4 Mac, measured 12-07 over 49k steps: 2395
steps/s on v6's plant, **1470 with the crank live** and as a fourth action.

| run | asks | steps | here |
|---|---|---|---|
| stand and get up: zero speed command, small turns, a quarter of the starts lying | does one policy learn both, and does it use the crank to save a fall? | 5M | ~1 h |
| the full commands | does it still drive? | 20M | ~3.8 h |

The steps are estimates. For scale: `righting_rl_v2` got up 80 % of the time
by 0.26M, the old wing runs survived the grid by ~2M, and the CPU drive
policies used 20M. The first run is the one to do before any GPU port: if it
fails, the reward or the starts are wrong and a pod would not fix that.

## Training speed

Measured 12-07 on the M4, `rl_general_offset.yaml`, random actions. Collecting is
32 workers without the learner; one env is alone on a core.

| | one env step | collecting |
|---|---|---|
| v6, crank welded (before) | 1.73 ms | |
| crank live (before) | 3.1 | 1204 steps/s |
| + sparse Jacobian (`build_model._apply_options`) | 2.24 | 1644 |
| + the crank servo in C (`righting_servo.c`) | 1.96 | |
| + 0.5 ms physics step, was 0.4 | **1.61** | **2580** |

- **Sparse.** A constraint row (a contact direction, a linkage pin, a friction)
  touches only the joints between it and the chassis: 23 % of the 25 x 30 Jacobian
  is non-zero with a blade down. MuJoCo's auto setting stores it dense below 60
  dofs. The solver took 35 of the 48 us of a step, and an elliptic contact that
  slides re-updates the Hessian's factor every Newton iteration, dense or on its
  non-zeros alone. Same problem, same answer: one step agrees to ~1e-13.
- **C.** Compiled on first use by `native.py`, Python where there is no compiler
  (`AOW_NATIVE=0` forces it), equal bit for bit (`test_righting_native.py`):
  311 -> 41 us a policy step. The other hooks are still Python, ~0.35 ms a step.
- **0.5 ms.** `analysis/contact/timestep_policies.py`: `general_rl_rules` and a v6
  seed drive, stand on a blade and get up alike at 0.2, 0.4 and 0.5 ms.
- **The clock bug it turned up.** 25 steps of 0.4 ms sum to just under 10 ms, so
  each 100 Hz sensor tick fired one step late and the policy read sensors 9.6 ms
  old: every CPU-trained policy and CPU eval since 2026-08-26, not the GPU runs,
  which count steps. At 0.2 and 0.5 ms it was 0. Fixed (`sim_odometry.ticks_due`).
  Standing on a blade with the bug, at 0.4 ms only, the crank worked at 119 deg/s
  against 84 without (4 deg out). The sim's age is now 0 where the bike's is
  ~2.3 ms: modelling that is open.

**The GPU is the next big one, and it will be ported** (the table above), once a
policy stops slapping.

## Order

1. ~~The CPU env, tests, a smoke run.~~ Done 12-07.
2. ~~The 5M pilot. The driving run, 20M, on both contacts.~~ Done 12-07. Ridden
   12-07: it slaps. ~~`rl_general_offset.yaml`, 5M~~: slaps less than half as much
   in the sim. **Next: `rl_general_rate.yaml`, 10M**, which did not slap at 1.5M; then the bike. In teleop: `--no-auto-up`, or the scripted
   get-up takes over.
3. The GPU port: the kernels (the table above), each with its check. Waits for a
   policy that does not slap.
4. Pick the sim's grip and contact ("The sim first?").
5. ~~The full command mix as `rl_general_v7.yaml`, then a pod through
   `scripts/gpu.sh`, four seeds.~~ Done 12-09: 80M x 4 on a 5090, 85-93 min.
6. ~~Judge it~~ (12-09, the v7 section below). Not with `per_command.py`: it
   scores from upright and counts a lean onto a blade as a fall, so every crank
   policy, rate3 included, "falls" 20 / 20. `standstill.py` and `chatter.py` fly
   three actions and drop the crank. The crank-aware set is `crank_commands.py`
   and `analysis/policy/crank_eval/`.
7. ~~The bike: `run_bike` gives the crank to the policy.~~ Done and flown 12-07.

### `general_rl_rate3` (12-08, 4M on from `general_rl_rate2`'s 9.5M)

`rl_general_rate3.yaml`: stuck starts at four wheel angles and `w_scrape` 1. The export
is the best-scoring snapshot, 1.8M into the 4M. In the sim, against `general_rl_rate2`:

| | `general_rl_rate2` | `general_rl_rate3` |
|---|---|---|
| free and up from the 16 stuck starts, two seeds | 24 / 32 | 32 / 32 |
| wing in, nose up, wheel 90 deg off [s] | 0.9-2.0 | 0.6-1.0 |
| wing in, past 90, wheel 90 deg off [s] | never | 0.8-1.0 |
| scrape at 0.8 / 1.2 m/s forward [m/s] | 0.137 / 0.182 | 0.068 / 0.117 |
| scrape at 0.5 m/s back | 0.058 | 0.061 |
| lean standing / at 0.8 m/s [deg] | 7.0 / 6.3 | 5.0 / 3.2 |
| crank standing on a wing, blade offsets -4..+4 [deg/s] | 8-10 | 3-4 |
| falls in 24 runs of 60 s | 13 | 13 |
| over the top in those runs | 0 | 2 |
| drift on a 5 s hold [cm] | 2 | 13-15 |
| standing 180 / two 90s 0.3 s apart / 0.5 s / 0.8 s | 0 / 0 / 4 / 4 of 4 | 0 / 3 / 3 / 4 of 4 |

Gets up from lying, randomized, 24 / 24 at servo strength 1.0 and 1.2, 19 / 24 at 0.8; went over
the top 3, 1 and 3 times. A stalled lift at 0.7: 22 / 24. Sideways at 0.4 m/s on the left wing
it fell once of two. Still no standing 180, and it holds its spot worse.

**Ridden 12-08** (run 261208-224458, 372 s; `general_rl_rate2` again for comparison,
261208-225151, 82 s). Scrapes less (user), and leans less on the right wing: forward 3.9 deg
against 6.8, standing 5.6 against 6.9. More chattery, and swaps wings more often (user).

| on the bike, standing / driving | `rate2` (3 rides) | `rate3` |
|---|---|---|
| drive-wheel command jitter (high-passed rms) | 1.8-2.0 / 2.7-2.8 | 2.7 / 3.6 |
| body shake, gyro [deg/s] | 4.4-7.4 / 11-14 | 10.7 / 19.7 |
| body shake, accel [m/s2] | 0.5-0.9 / 1.4-3.2 | 1.4 / 4.3 |

The sim on this ride's commands agrees in direction and less in size: drive-wheel action
jitter up 15-20 %, gyro 5 % more, wing swaps 0.4-0.8 a minute against 0.2. The swaps come
with the 90 deg turns (user: L/R bumpers), and clearly more often than with `rate2` (user):
within 3 s of a turn command it changed wings 6 times in 29 turns, `rate2` 0 in 8. The cause
is the two changes above, the shake and less weight on the wing, which let a turn tip it
across (user's read, and the numbers fit). The sim hardly does it (standing 90s every 3 s,
1 swap in 144 turns against 0), so it is a bike-side consequence of those, not a new habit. Stuck on the right 8 times: the wheel came round to within
10 deg of straight before it let go in 5, up 0.5-0.7 s later; once it turned the wheel 506
deg in 3.6 s without letting go and was cut; two more were cut. It still straightens the
wheel first, now from 90 deg as well.

### `general_puffer_5090_v7_s{1..4}` (12-09, 80M from scratch on a pod)

rate3's recipe from scratch, `w_scrape` 0; s4 without the wheel play (`_noplay`). The
run: `gpu-training.md`, v7. Judged in C at 80M against `general_rl_rate3`; every
script is in `analysis/policy/crank_eval/` (shared env: `judge2.mk`, the
`rl_general_rate2.yaml` eval settings), every log in
`analysis/gpu/phase3/results_5090_v7/eval/`.

| | heading err, grid [deg] | vel err | reverse / cmd | falls, 24 x 60 s | stuck starts | stuck x 6 commands |
|---|---|---|---|---|---|---|
| rate3 | 51.3 | **0.10** | 1.08 | 13 | 32 / 32 | 82 / 96 |
| s1 | 12.9 | 0.17 | 1.39 | 8 | 24 / 32 | 62 / 96 |
| s2 | **4.4** | 0.18 | 1.33 | **2** | 24 / 32 | 63 / 96 |
| s3 | 16.5 | 0.20 | 1.40 | 6 | **32 / 32** | **88 / 96** |
| s4 | 27.6 | 0.18 | 1.42 | 10 | 24 / 32 | 60 / 96 |

Grid with randomization on (`judge2.py`; off reads the same); stuck starts
`pool16.py`, up within 10 s; commands `stuck_cmd.py` (hold, turn +-90 / 180, 0.4 m/s
fwd / back). v7 does the standing 180s rate3 never did (rate3's 51 deg is mostly those)
and ends 35-40 of `crank_commands.py`'s 40 flights within 20 deg (rate3 29). Get-ups from
lying and stalled lifts are as good or better (`getup7.py`: 24 / 24 at strength 1.0
and 1.2, 19 / 24 at 0.8 like rate3, a stalled lift at 0.7 24 / 24 against 22, over the
top 0-2 times against 1-3). Stuck, s1, s2 and s4 each have a start they never leave
under any command (s4 nose up on the left, s2 past 90 on the right); "turn +90"
from a right-blade stuck start fails for every policy, rate3 too. It scrapes about
twice as much and leans 1.5-2.5 deg more (no `w_scrape`).

**It never drives faster than ~0.9 m/s**: at 1.2 m/s every seed holds the drive
action at its rail and **pins the differential** at +-1 (rate3: 0.95 and 0.07). One
shaft runs at ~28 rad/s and the other ~8, against 27 / 27 with the differential at 0
(1.39 m/s). What we know of it:

| | measured | script |
|---|---|---|
| when | from 0.6 m/s up; near 0 on a hold, in the mean | `diff_by_side.py` |
| sign | -sign(steer) x sign(v) in 90-100 % of states, all four (rate3 62 %); roll: 0-40 %. The rear goes sideways with the steered front: a crab, both ends ~0.1 m/s sideways, no yaw | `diff_vs_steer.py`, `contact_yaw.py` |
| inputs | its own last command (`prev_diff`) first, then `v_cmd_lon`; zero `prev_diff` and 91-99 % of pinned states leave the rail. s1, s3 also read the crank angle | `diff_inputs.py` |
| when learned | 13-20M, as each seed first drives; never trained out | `diff_over_training.py` |
| what prices it | `w_power` is torque^2 and spinning slipping rollers takes little torque: s4 pays 4 % more (0.134 against 0.129 a step, at the same speed), s1 0.2 a step. What it costs is shaft SPEED, which nothing prices; `w_smooth` sees a constant | a one-off check, not kept as a script |
| the port | GpuGeneralEnv and C give the same speed and reward, own and forced to 0 | `diff_gpu_vs_c.py` |
| without it | forward the steer centres and heading holds as well or better; in reverse heading worsens in 7 of 8 runs (also off-distribution: `prev_diff` reads 0) | `diff_zero.py` |

In the sim the rollers spin ~25 rad/s with it pinned, yet the rear's sideways force
hardly changes (-0.014 against -0.015 W): the slipping roller delivers far less than
mu N. `impratio` is already 10 and is not it (`rest_grip.py`). Not explained.

With the differential forced to 0 over 60 s drives (`judge2.py`, `ZERO_DIFF=1`): forward
speed overshoots by 22-33 % (the drive command was learned against the pin), 22-71
falls in 24 drives against 2-10, track 0.49-0.56; it gets up from most (14-21 of 24
end up). Best: s4 52M (22 falls, heading 44 deg), s3 80M (heading 10.8, 71 falls).

**Ridden 12-09** (runs 261209-160209 to -162242; `bike_rest.py`). With the
differential: all four **shake in yaw at rest**, 69-112 deg/s rms at 4.4-4.9 Hz,
the differential command at the same frequency (25-29 rad/s rms above 2 Hz,
against rate3's 5, which did not shake: 37 deg/s at 1.2 Hz). Driving, the
pin cuts the loop and it is fine (user). The sim has the same loop smaller (at
rest s2 39-47 deg/s, s1 on its right blade 20, 2-4 Hz; s4 and rate3 ~2-3), so the
bike's loop has more gain or less lag; the drive servos' response, the gyro's
timing and the detent model are the candidates, unchecked. The obs are not in the
record. Also untested: v7 trained with SmoothPPO's temporal term off (rate3 had it).
**With `--zero-diff`** (`run_bike`, teleop: Home) the command is 0 and the yaw at
rest drops to 9-41 deg/s at 1-2.6 Hz. "Surprisingly good" (user): s1 serviceable;
s2 does not like to turn; s3 pretty good, but takes snap turns in reverse; s4 drives
forward into turns and does short wheelie turns (`bike_rest.py`: nose up 7-10 deg
for 0.1-0.2 s, 30-47 deg of yaw at 250-290 deg/s, twice in 164 s, on the left
blade). They fall now and then, often into a wall, and get up; one cut, in a corner.

Picks (user's three, 12-09): get-ups `s3_80M`; driving with the differential
`s2_80M`; without it `s3_80M`, or `s4_52M` if it falls too much.


## Scrape: for later (user, 12-09)

Not settled; written down so it is not lost. Letting the policy scrape as it likes (`w_scrape`
0) is acceptable (user), and it is the plan for the first pod run: the term is the one reward
that needs each wing's floor force in every world, so dropping it is one kernel fewer.

**Measured either way, after the fact.** `analysis/policy/crank_commands.py` gives every
policy's scrape per command in the sim (`GeneralEnv._scrape`: the blade's floor force x its
sliding speed / weight, summed over substeps), whether it trained with the term or not. So
a run without it can still be scored, and the term added back later.

**A shaped version, if wanted.** Price the scrape only where it is not wanted: driving
straight, forward or back. Turning, it may use a wing to drift.

- gate on the turn command: `w_scrape x scrape x exp(-(yaw_rate_cmd / sigma)^2)`;
- or on the heading error, which also frees it while catching up on a turn (the drift);
- either way it stays free standing still, where leaning on a wing is how it holds.

What `rate3`'s ride cannot separate: the term came with less lean and more shake on the
bike, and the wing swaps on 90 deg turns (above).

**How good is the blade's friction?** The model: ASA on the floor, `friction_sliding` 0.10,
measured once by a pull scale with the bike lying on its side on the marmoleum (11-03, +-0.013),
and 2 mm of rolling resistance fitted to the lying rest (11-08, `model`). What matters here is
the blade scraping along the floor while it rides, its edge down and the wheels on the floor
too, and NOTHING CHECKS THAT YET. The data so far cannot: a ride leaning on a wing puts the
blade's drag, the wheels' and the drives' own unmeasured torque into one push, and stuck spells
do not slide. Not the get-up lifts either: those price the linkage, not a scrape. Propped on a
wing, the wheels are on the floor as well, so a pull scale reads all three (user, 12-09). Open.
