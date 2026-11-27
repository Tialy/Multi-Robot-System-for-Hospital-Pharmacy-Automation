#!/usr/bin/env python3
"""
r2_station.py -- the Webots entry point for R2. Wiring only.
=============================================================

Deliberately thin, the same way pharmabot.py is thin. Everything worth testing
lives in station_core.py and is exercised by test_station.py without Webots;
this file exists to connect that logic to a simulator and to bootstrap a demo.

Run the logic tests first, always:

    python3 test_station.py

Then in Webots, open worlds/hospital_fast.wbt. R2 is in the pharmacy room and
starts its own controller.

KEYS (click the 3D view first)
    O  start an order -- drops three medicines through the funnel
    C  re-spawn the container set
    R  clear a fault
    P  print a status report
"""

import os
import sys

# Anchor to this file, not the working directory. Webots normally runs a
# controller with cwd set to its folder, but "." breaks the moment anything
# launches it differently — and the failure is an ImportError at startup that
# looks like a missing controller.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import config as C            # noqa: E402
import geometry as G          # noqa: E402
import station_core as SC     # noqa: E402
from station_io import WebotsStationIO   # noqa: E402
from r2_backend import R2Backend       # noqa: E402
from scene import Scene               # noqa: E402

# Seconds to wait for a backend order before starting a demo one. The station
# is otherwise silent and motionless in IDLE, which reads as "broken".
#
# Long enough for R1's coordinator to seed the queue. Until it has, R1 shows
# zero outstanding line items and looks exactly like an R1 that is not running,
# so a short window here lets the demo order jump ahead of the real one.
AUTOSTART_AFTER = 20.0
HEARTBEAT_EVERY = 2.0


# ═══════════════════════════════════════════════════════════════════════
#  Demo scaffolding -- stands in for R1 until team8's arm exists
# ═══════════════════════════════════════════════════════════════════════

# Bootstrap moved to scene.Scene so the bench controller and this one do the
# same thing to the world rather than each carrying a copy. The copy here had
# a mirrored rotation that put four containers on the floor.


# ═══════════════════════════════════════════════════════════════════════

def main():
    io = WebotsStationIO()
    station = SC.SortingStation(io, verbose=True)
    boot = Scene(io)

    from controller import Keyboard
    kb = io.robot.getKeyboard()
    kb.enable(int(io.control_period() * 1000))

    print("=" * 62)
    print("R2 SORTING STATION")
    print(f"  grid      {C.R2_GRID_ROWS}x{C.R2_GRID_COLS} at deck Y="
          f"{C.R2_DECK_Y:.3f}")
    print(f"  gantry    X {C.GANTRY_X_MIN:+.3f}..{C.GANTRY_X_MAX:+.3f}  "
          f"lift 0..{C.GANTRY_LIFT_MAX:.3f}")
    print(f"  dock      x={C.R3_DOCK_CX:+.3f} tol={C.DOCK_POS_TOL*100:.0f} cm")
    print("  orders    from the pipeline database; autostart after "
          f"{AUTOSTART_AFTER:.0f}s if none")
    print("  keys      O=order  C=containers  R=reset fault  P=report")
    print("            (keys reach only the SELECTED robot — click R2 first)")
    print("=" * 62)

    # Let physics settle, then place the container set.
    for _ in range(10):
        io.step()
    boot.spawn_containers(station, n=4)

    order_n = 0
    pending_drops = []

    # Orders arrive from the pipeline database, not from a keypress. The
    # keyboard reaches only the SELECTED robot, so in a six-robot world R2
    # never received its O and sat in IDLE — no order, no motion, which looks
    # exactly like a controller that failed to start.
    backend = R2Backend(station, autostart_after=AUTOSTART_AFTER)
    last_beat = -1e9

    while station.tick():
        now = io.now()

        ids = backend.poll(now)
        if ids and not backend.from_r1:
            # Space the drops out; three tablets arriving together would jam a
            # real hopper, and the station should not depend on them not doing so.
            #
            # ONLY for a fabricated order. When the order came from R1, real
            # strips are already falling down the chute — dropping stand-ins as
            # well would double-feed the hopper and fill the containers the
            # real strips need.
            pending_drops = [(now + 1.0 + 5.0 * i, t)
                             for i, t in enumerate(ids)]

        # A heartbeat, because "is it even running?" should be answerable from
        # the console rather than by staring at a motionless gantry.
        if now - last_beat >= HEARTBEAT_EVERY:
            last_beat = now
            r = station.report()
            print(f"[R2] t={now:6.1f}  state={r['state']:<9} "
                  f"r2={r['r2']}  r3={r['r3']}  queued={r['queued_moves']}"
                  + (f"  FAULT: {r['fault']}" if r['fault'] else ""))

        key = kb.getKey()
        if key == ord('O') or key == ord('o'):
            order_n += 1
            ids = [f"m{order_n}_{i}" for i in range(3)]
            station.start_order(ids)
            pending_drops = [(now + 1.0 + 5.0 * i, t)
                             for i, t in enumerate(ids)]
        elif key == ord('C') or key == ord('c'):
            boot.spawn_containers(station, n=4)
        elif key == ord('R') or key == ord('r'):
            station.reset_fault()
        elif key == ord('P') or key == ord('p'):
            for k, v in station.report().items():
                print(f"    {k:<14} {v}")

        while pending_drops and pending_drops[0][0] <= now:
            _, tag = pending_drops.pop(0)
            boot.drop_strip(tag)

    print("[R2] controller exiting")


if __name__ == "__main__":
    main()
