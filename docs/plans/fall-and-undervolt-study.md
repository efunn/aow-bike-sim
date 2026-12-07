# The 10-28 fall, and the Pi's undervoltage since

> **Status: STUDY, opened 2026-12-07, rewritten the same day** (the first
> draft read the evidence wrongly: last section). The undervoltage starts in
> one run, at one fall: 261028-235942, 58.7 s in. What that fall damaged, if
> anything, is not known. The 5 V wiring has not been inspected or metered.

## How an old run shows an undervoltage

No run logs the Pi's throttle state, but a throttled Pi is slow, and every run
logs how long each servo read takes: 1.9 ms normally, 4-5 ms throttled. A
"slow spell" here is 0.5 s or more with the median read over 2.9 ms.

Checked against the kernel's own log, run 261206-220203: four "Undervoltage
detected!", four spells.

| | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| kernel, s after the first | 0 | 14.1 | 34.3 | 104.8 |
| slow reads, s after the first | 0 | 13.9 | 33.9 | 104.5 |

A spell lasts ~3 s because the Pi holds the throttle that long, so the dip
itself can be much shorter. A dip with no run going leaves no trace here.

## Before and after

The regulator (Traco 5 V 2 A, to the Pi's GPIO pins) has fed the Pi since
10-17. All runs from 10-19 on. A run is on the brick if its voltage holds at
11.9 V, on the pack if it starts elsewhere or runs down.

| | supply | runs | minutes | falls while riding | knocks > 25 m/s2 | runs with a spell | spells |
|---|---|---|---|---|---|---|---|
| before 10-28 23:59 | brick | 48 | 94 | 17 | 75 | 0 | 0 |
| | pack | 20 | 88 | 31 | 259 | 0 | 0 |
| from 10-28 23:59 | brick | 42 | 99 | 4 | 35 | **9** | **52** |
| | pack | 21 | 53 | 19 | 136 | **1** | **11** |

48 falls in three hours before it, and not one spell. Every run with one:

| run | supply | spells | slow s | the first one starts |
|---|---|---|---|---|
| **261028-235942** | brick | 1 | 3 | 0.2 s after the fall's knock |
| 261105-143426 (really 11-07, 13:58) | brick | 1 | 3 | 0.6 s after a 53 m/s2 knock, in a lie-down |
| 261107-162115 | brick | 8 | 37 | at the start, standing by |
| 261107-162439 | brick | 6 | 76 | in a get-up |
| 261107-170412 | brick | 25 | 114 | servos off, nothing moving |
| 261107-175827 | pack, 11.7 -> 11.5 V | 11 | 66 | 6 min in, in a get-up |
| 261206-213402 | brick | 1 | 3 | 0.1 s after the bike dropped off its prop |
| 261206-214434 | brick | 6 | 18 | in a lie-down |
| 261206-220203 | brick | 4 | 10 | at the bottom of a lie-down |
| 261206-221827 | brick | 1 | 3 | as a fall landed (67 m/s2) |

(220203's third is 2 s long and one count short in the table above it.)

**Brick or battery: nearly always the brick, once the battery.** The pack rode
10-29 to 11-05 with 19 falls and no spell, and the brick's 11-03 was clean.
One folder's date is wrong: 261105-143426's clock was 47 h slow (its SNTP
check), so it was flown on 11-07. The spells are on three days: 10-28, 11-07
and 12-06. The one pack run that has them is
the evening of 11-07, the worst day on the brick too.

**It comes and goes.** Clean on the brick: all 11-03 (37 min), 11-07 22:52 and
all 11-08 (23 min). Bad: 11-07 afternoon, 12-06.

**Hardware work came before each bad patch**, as a pattern only: the steerer
out and shimmed earlier on 10-28 (six clean runs between it and the fall); the
72 g ballast and a reprinted upper case by 11-07; the new horn drive and servo
case by 12-06.

## The fall

Run 261028-235942, 102 s, policy v4, on the brick (11.90 V throughout).

**What was being tested: the roller detent, not the steering.** At 23:52 the
bike was on its side on the brick, wheels up, to find out whether the detent's
phase is fixed in the drive encoders. The user, 00:08: "A I ran right away,
then I power cycled, rode the bike around a bit, power cycled, then ran B/C/D".
This run is that ride, there to move the rollers between captures A
(261029-000007) and B (-000445).

**The steering**: not a swap that night. The steerer was shimmed and a nut put
on the front axle before 21:28. The tight axle made standing left turns fall
(7 of 11 until it was loosened on 10-31, `physical-bike-tests.md`, test 11).

| time, s | |
|---|---|
| to 57 | standing, no speed command, the front wheel turned right round (steer -150 to -184 deg) |
| 57-58.4 | **turning left on the spot**: the heading command goes from 4 to 52 deg, the bike follows to 38. The turn the tight front axle made fall |
| 58.3 | creeping forward at 0.3 m/s, roll -1 deg, starting to go |
| 58.5 | roll -14 deg, 130 deg/s; the knock, 25.6 m/s2, a mild one |
| 58.7 | roll -69 deg, **down on its LEFT side**; the policy cuts; reads jump from 2.0 to 4.4 ms |
| 59.0 | at rest at -72 deg |
| 61.6 on | got up, propped, lay down, rode again: no second spell in this run |

Replay (the record redrawn, then 1/8 speed): `traces/bike/261028-235942_run/fall.mp4`.

## The evening, in order

True times: the Pi's clock was 73 s slow in the last run (its SNTP check), so
the fall was at about **00:02 on 10-29**, though the folder says 23:59. Run
232511 was really at 23:34.

| start | run | supply | riding | falls | spells |
|---|---|---|---|---|---|
| before 21:35 | steerer out, shimmed, refitted; front axle nut | | | | |
| 21:36 | 212855, driving on several floors | pack | 3.5 min | 4 | 0 |
| 21:44 | 214417, standing still | pack | 2.2 | 0 | 0 |
| 23:14 | 231419, reversing, `fixes_72M` | pack | 1.7 | 3 | 0 |
| 23:18 | 231802, reversing, `rake20` | pack | 2.1 | 4 | 0 |
| 23:21 | 232101, reversing, v4 | pack | 2.0 | 2 | 0 |
| 23:34 | 232511, standing still, `fixes_72M` | pack | 2.1 | 0 | 0 |
| ~23:52 | **onto the brick**, on its side, wheels up | | | | |
| 00:00 | detent capture A, then a power cycle | brick | | | |
| **00:01** | **235942, the ride; down left at 00:02** | brick | 1.0 | **1** | **1** |
| 00:05-00:08 | power cycle, detent captures B, C, D, on its side | brick | | | |
| 13:02, next day | v5 flights, six runs | pack | 8.4 | 9 | 0 |

So it was the LAST fall of the night, the 14th, and the only one on the brick.
The 13 before it came after the steering work, many harder (43-109 m/s2
against 26), all on the pack, all clean. It was also the **first ride on the
brick since the steerer came out** (the one before it: 10-27, 15:48). So two
readings stand, and the records cannot separate them: the fall did it, or the
brick's side (its lead, or the wiring as left by that day's work) already had
it and this was the first chance to show.

## What could have changed

What fits has to be: intermittent, set off by knocks at first and by nothing
at all on 11-07, mostly on the brick, and absent before this fall.

| | for | against | settled by |
|---|---|---|---|
| the regulator-to-Pi jumpers or their crimps | shared by brick and pack; knocks set it off; it trips with the servos off; worse after the bike is worked on | the user finds them firm (a crimp can be firm and still resistive) | short thick soldered wires; spells stop |
| the regulator, or a cracked joint on its board | the same | -- | a meter on its output while the Pi sags: low there too |
| the brick's lead, the barrel-to-XT30 adapter | 9 of the 10 runs are on it | the pack run on 11-07; the 12 V side never read low at 100 Hz, and the regulator works down to 6.5 V | wiggle it with a run up, watching the kernel log |
| more load on the Pi | it trips more with a run up | the same program ran three hours clean; it has tripped with no run going | -- |

Not the fall's force by itself: the knock was smaller than many before it.
Either it moved something already loose, or it is where a fault that began
with the day's work first showed. The records cannot separate those.

## The brick's lead broke, and when

The user (12-07): the brick's lead broke while the bike was running, they ran
on batteries for a while, then had it resoldered. The date is not remembered
and no chat or doc has it. What the records say:

- **The battery-only stretch that fits is 10-29 to 11-02**: 13 runs over five
  days, none on the brick, and the brick back at 11:41 on 11-03. (10-28
  21:28-23:34 was battery only too, but for two hours; the brick was in use
  at 17:06 the day before. On 10-26 they swapped to charge the packs.)
- Read that way: the failing lead gave the first undervoltage on the night of
  10-28, went soon after, and was mended by 11-03, when the brick ran clean
  for 37 min. A story that fits, not a finding.
- **No recorded ride dies on the brick that week.** The runs cut off by a power
  loss are 10-21 18:00 (brick, 35 s), 10-24 16:38 (brick, riding, 1 s after
  knocks to 69 m/s2) and 11-05 14:16 (a pack, swapped for a fresh one a minute
  later). A break with no run recording leaves nothing. If the 10-24 cut-off
  was it, the repair then held for days: 82 brick minutes to 10-27, no spell.
- **It cannot be the whole fault.** The spells came back on 11-07 and 12-06,
  after any repair, and 11-07 17:58 has 11 of them on a battery.

So the lead explains 10-28 at best. Worth looking at the mended joint too: a
joint that sags or opens for a moment under a knock is what the brick runs
look like.

## The test

No meter under the board, no waiting for it to happen. The Pi loads itself and
says the moment it undervolts, while one thing at a time is wiggled
(`hw/power_watch.py`; servos off).

    ./scripts/bike.sh sync
    ./scripts/bike.sh power --note "as is, brick"      # ~7 min, 10 steps

**Before touching anything:**

| | do | tells |
|---|---|---|
| 1 | `power`, on the brick, as the bike is now | which step sets it off |
| 2 | repeat any step that did, twice | a step that does it again is the place; once is luck |
| 3 | `power` on a battery | gone: the brick's lead or its mended joint. Still there: the board, the jumpers, the regulator |

Wiggle by the plastic and the insulation. A 5 V jumper that comes off only
restarts the Pi; one that touches pin 1 (3.3 V, beside it) can kill it.

**Then one change at a time, cheapest first**, each followed by `power` again:

| | change | if it stops |
|---|---|---|
| 4 | swap both jumpers for short thick wires, the 5 V soldered at the board | the jumpers |
| 5 | the second 5 V pin and another ground as well (pins 2 + 4, 6 + 14) | the pins or crimps at the Pi |
| 6 | the spare regulator (TSR 2-2450, one in the parts) | the regulator |
| 7 | cut back and redo the brick's lead | the joint |

**If nothing sets it off** (likely on a good day): the fault is hiding, not
gone. Do 4 and 5 anyway, they cost little, and keep count.

**When to call it fixed.** Not after one clean session: 11-03 had 37 clean
minutes and 11-08 had 17, with the fault still in there. Call it fixed after
the wiggle test is clean twice, a `power --soak 20` is clean on the brick, and
three evenings of riding have no slow spell.

**A number, if wanted.** A USB voltmeter stick in a spare USB port reads the
Pi's 5 V to within a little (it sits behind the port's switch). Under 4.8 V
with the cores loaded is too low, whatever the log says: the Pi complains at
about 4.63.

Still to build: the throttle bit in each `run_bike` record, so a ride shows it
without the slow-read trick.

## Undervoltage elsewhere, not this one

The AHRS fixture logged it on 09-23 / 24 with the Pi on a USB wall brick other
than the usual one, and not on the usual one. That is before the regulator
existed on the bike, so it says nothing about 10-28.

## What the first draft got wrong

It said the undervoltage predates 10-28 (the fixture, above), that before and
after could not be shown, and that the low voltages of 10-26 and 10-27 were
unexplained dips. Those are the pack running down over an evening: 12.3, 12.0,
11.7, 11.4, 11.3 V on 10-26, then the brick at 11.9. None of those runs has a
spell.
