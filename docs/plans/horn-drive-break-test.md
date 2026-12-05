# Horn drive: break test for the bar's crank lobes

Goal: measure the torque at which the racetrack bar's crank lobe breaks off at its
root, and use it to set the strength behind the **crank lobe root** check on the
horn-drive page (`analysis/mechanism/plots/horn_drive.html`). Today that check is
scaled from older snaps: the fixture hub pins (the page's default, the weaker) or
the righting cross's lugs, which give about 2.95× more. The first coupon broke at
the root but its torque was not measured (2026-11-29).

## What the model predicts

Coupon geometry: the bar on size (5.5 in a 5.5 slot), the crank face resting on
the dummy horn (5.2 mm engaged), 0.45 mm lines, 15 % infill. Break torque in N·m,
the push spread along the face at mid-depth, both lobes bearing:

| crank print | pins calibration | lugs calibration |
|---|---|---|
| 2 walls | 0.93 | 2.74 |
| 6 walls (solid lobes) | 1.37 | 4.04 |
| 6 walls, 3° anti-cam | 1.27 | 3.73 |

If the crank cams out (lifts, one lobe at its open edge), all of these drop to
about a third: 0.35 / 0.48 / 0.46 under the pins calibration.

Two things in that table don't depend on the calibration, so the test checks the
model itself as well as setting its strength:

- 6 walls over 2 walls: **1.47×**.
- 3° anti-cam over none, both at 6 walls: **0.92×**. The dovetail's pull opens the
  root a little, and its slot is 0.11 mm a side wider at the roof; in exchange the
  crank can't lift.

## Setup

Run the coupons **in pairs, back to back**, so one torque goes through both and
the weaker one breaks:

    vise ── horn A ── bar A ── crank A ══ sleeve ══ crank B ── bar B ── horn B ── wrench

- The crank ends' 15 mm hexes join through the **hex sleeve**: Ø26 × 18, a 15.4 mm
  AF bore straight through, each hex 9 mm in, butting in the middle. Print it
  solid.
- **Measure the torque at the break** with a spring or luggage scale that holds
  its peak, hooked on the wrench at a marked radius r and pulled square to the
  handle. T = reading (kg) × 9.81 × r (m). Hanging weights on a lever do the same
  in steps.
- **Keep each crank from lifting off its bar**: a couple of rubber bands from
  hex to hex across each joint, or a hand pressing along the axis. Lifting is the
  cam-out case, which the bike's mount may not allow; note it if it happens.
- Pull slowly, about 5 s from zero to the break.

Each pair then gives a ranking (which design broke) and one calibration point
(the torque the weaker one broke at).

## Coupons

From `analysis/mechanism/horn_drive_coupons.py` (Onshape tab `horn coupon`, or
`--stl`). The anti-cam pair leans 3° out going up from the horn, a dovetail, with
its widths set at the bar's counterbore floor: the bar is 5.14 wide at the horn,
5.50 there and 5.69 at its top, and the crank's slot follows it, on size. Over a
0.2 mm layer the lean is 0.01 mm, so the slicer steps it a layer at a time; the
STL is stepped the same way and the Onshape part is a true slope.

| part | count | print |
|---|---|---|
| dummy horn | 12 | as before |
| bar | 12 | as before, 2 walls |
| crank end, on size (1 dimple) | 6 | 2 walls, 15 % infill |
| crank end, on size (1 dimple) | 6 | 6 walls, 15 % infill |
| bar, 3° anti-cam (dimple on top) | 3 | 2 walls |
| crank end, 3° anti-cam (one dimple, on the half without the others') | 3 | 6 walls, 15 % infill |
| hex sleeve | 2 | solid |
| M2 × 6 tapping screws | 24 | two per bar |

Mark each crank end's walls on its hex (a pen dot) so the halves can be told apart
after the break.

## Runs

| run | pair | repeats | expect |
|---|---|---|---|
| A | 2 walls vs 2 walls | 3 | which side breaks is a coin toss; the spread of the torques is the scatter of one design |
| B | 2 walls vs 6 walls | 3 | the 2-wall crank breaks every time |
| C | 6 walls vs 6 walls | 1 | a 6-wall break torque, to check the 1.47× |
| D | 6 walls vs 6 walls, 3° anti-cam | 3 | close (8 % apart): the anti-cam side should break a little more often, and it should not lift |

Run A first: if its torques scatter by more than about 30 %, three repeats of B
can't confirm 1.47×, and D can't separate 8 %: read D for the lift, not the
ranking.

## Record, per pair

- the peak torque, and r and the scale reading it came from
- which side broke, and which part: a crank lobe at its root, a lobe elsewhere,
  the bar, the dummy horn's threads (that run says nothing about the drive)
- whether either crank lifted before the break
- a photo of the broken face: where the crack started (the page predicts the slot
  face, at the root)

## What changes after it

- The page gets a third strength source beside the pins and the lugs: the bar's
  lobes at their measured torque. If it agrees with one of the two, that one
  becomes the default.
- If run B doesn't come out 2-wall-first, or the crack doesn't start at the slot
  face, the root check is wrong, not just its strength.
- If D shows no lift and no real cost, the bar gets its 3° anti-cam.
