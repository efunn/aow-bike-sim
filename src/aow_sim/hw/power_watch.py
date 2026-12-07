"""Find the Pi's bad 5 V connection by hand: the Pi works hard, you wiggle one
thing at a time, and it says the moment it undervolts and what you were on.

    ./scripts/bike.sh power                      # the hand test, ~7 min
    ./scripts/bike.sh power --soak 20            # 20 min untouched, for a count
    ./scripts/bike.sh power --note "new 5V wires"

Servos: none are touched, torque stays off, run_bike must not be running.

It loads all four cores and polls `vcgencmd get_throttled` ten times a second.
Bit 0 is the Pi's own "5 V under about 4.63 V now", the same thing the kernel
logs as "Undervoltage detected!", minus the kernel's few seconds of polling.
A dip between two polls, 0.1 s, is missed; the sticky bit says if there was one
since boot, and is printed at the start and the end.

A clean step is NOT a clean bill: on 11-08 the same wiring ran 17 min without
one, the day after its worst. What finds the fault is a step that sets it off
twice. See docs/plans/fall-and-undervolt-study.md, "The test".

Runs on the Pi: no mujoco, no numpy.
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

UV_NOW, THROTTLED_NOW, UV_SINCE_BOOT = 1 << 0, 1 << 2, 1 << 16
POLL_S = 0.1

#: (name, what to do, seconds)
STEPS = (
    ("still", "hands off", 45),
    ("12 V lead at the bike", "wiggle the lead where it plugs into the bike", 30),
    ("12 V lead, mended joint", "flex the brick's lead along its length and at the solder joint "
                                "(on the battery: its XT30 wires)", 30),
    ("switch", "press the power switch's body and its tabs sideways, do not switch it", 20),
    ("power board", "press on the regulator and the board around it with something plastic", 30),
    ("5 V jumper", "wiggle the 5 V jumper: at the board, along the wire, at the Pi's pin", 40),
    ("ground jumper", "the same for the ground jumper", 40),
    ("USB leads", "wiggle the two USB plugs at the Pi", 20),
    ("knocks", "lift one end of the bike 2 cm and drop it, once a second", 30),
    ("still again", "hands off", 45),
)


def parse_throttled(text: str) -> int:
    """"throttled=0x50005" -> 0x50005."""
    return int(text.strip().split("=")[1], 16)


def read_throttled() -> int:
    return parse_throttled(subprocess.run(["vcgencmd", "get_throttled"], check=True,
                                          capture_output=True, text=True).stdout)


def spells(samples) -> list:
    """[(t, undervolted)] -> [(start, seconds)] of each undervolted stretch; one
    still going at the end counts to the last sample."""
    out, t0, last = [], None, None
    for t, uv in samples:
        if uv and t0 is None:
            t0 = t
        elif not uv and t0 is not None:
            out.append((t0, t - t0))
            t0 = None
        last = t
    if t0 is not None:
        out.append((t0, last - t0))
    return out


def watch(name: str, seconds: float, read=read_throttled, clock=time.monotonic,
          sleep=time.sleep, say=print) -> dict:
    t0, samples, was = clock(), [], False
    while (t := clock() - t0) < seconds:
        uv = bool(read() & UV_NOW)
        samples.append((t, uv))
        if uv and not was:
            say(f"   >>> {t:5.1f} s  UNDERVOLTAGE  <<<   ({name})", flush=True)
        was = uv
        sleep(POLL_S)
    sp = spells(samples)
    return {"step": name, "seconds": round(seconds, 1), "spells": len(sp),
            "low_s": round(sum(s for _, s in sp), 1),
            "at_s": [round(a, 1) for a, _ in sp]}


def _burn():                                   # one core, flat out
    x = 1.0
    while True:
        x = (x * 1.0000001) % 7.0


def table(rows) -> str:
    out = [f"{'step':26s}{'seconds':>8s}{'times':>7s}{'low, s':>8s}"]
    out += [f"{r['step']:26s}{r['seconds']:8.0f}{r['spells']:7d}{r['low_s']:8.1f}"
            + ("   <--" if r["spells"] else "") for r in rows]
    return "\n".join(out)


def _countdown(what: str, n: int = 5):
    for k in range(n, 0, -1):
        print(f"\r   {what}: starts in {k} ", end="", flush=True)
        time.sleep(1)
    print(f"\r   {what}: NOW" + " " * 20, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--soak", type=float, metavar="MIN",
                    help="no steps: hands off under load for this many minutes")
    ap.add_argument("--note", default="", help="what is fitted: brick, battery, new wires ...")
    ap.add_argument("--no-load", action="store_true", help="leave the cores idle")
    ap.add_argument("--out", type=Path, default=Path("traces/power"))
    a = ap.parse_args(argv)
    if subprocess.run(["pgrep", "-f", "aow_sim[.]hw[.]run_bike"],
                      capture_output=True).returncode == 0:
        raise SystemExit("run_bike is running: stop it first")
    before = read_throttled()
    print(f"before: {before:#x}" + ("  (it has undervolted since it booted)"
                                    if before & UV_SINCE_BOOT else "  (clean since it booted)"))
    load = [] if a.no_load else [mp.Process(target=_burn, daemon=True)
                                 for _ in range(mp.cpu_count())]
    for p in load:
        p.start()
    rows, done = [], True
    try:
        if a.soak:
            rows.append(watch("soak", a.soak * 60))
        else:
            print("Each step is announced 5 s ahead. Ctrl-C ends it early.\n")
            for i, (name, what, secs) in enumerate(STEPS, 1):
                print(f"{i}/{len(STEPS)}  {name}: {what} ({secs} s)")
                _countdown(name)
                rows.append(watch(name, secs))
    except KeyboardInterrupt:
        done = False
        print("\nstopped early")
    finally:
        for p in load:
            p.terminate()
    after = read_throttled()
    print("\n" + table(rows) + f"\nafter: {after:#x}")
    d = a.out / f"{datetime.now():%y%m%d-%H%M%S}.json"
    a.out.mkdir(parents=True, exist_ok=True)
    d.write_text(json.dumps({"note": a.note, "load": bool(load), "complete": done,
                             "before": before, "after": after, "rows": rows}, indent=1) + "\n")
    print(f"wrote {d}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
