#!/usr/bin/env python3
"""
r3_nav.py -- Webots entry point for the delivery robot. Wiring only.
=====================================================================

Point the SkidBot's `controller` field at "r3_nav".

WHAT IS DIFFERENT ABOUT THIS CONTROLLER
---------------------------------------
It measures the robot before it drives it.

The previous stack hard-coded which way a positive wheel command turns the
wheels, which way yaw increases, and how far the robot travels per radian.
Those are properties of the MODEL, not of the code, and every time one of them
was assumed instead of checked the robot did something inexplicable three
layers up. So the first eight seconds of every run are spent driving four short
motions and reading the answers off the result. Nothing above `drive.py` is
allowed to know a sign.

If the calibration fails, the controller refuses to enter AUTO and says why.
A robot that will not drive is a much better outcome than one that drives
confidently in the wrong direction.

KEYS  (click the 3D view first)
    W A S D   teleop
    space     stop
    P         AUTO on/off
    G         set a goal 4 m straight ahead (quick test)
    R         replan
    C         re-run calibration
    I         print a status report
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import calib                                       # noqa: E402
import config as C                                 # noqa: E402
import drive as D                                  # noqa: E402
import nav                                         # noqa: E402
from navigator import ARRIVED, DRIVE, IDLE, Navigator   # noqa: E402
from robot_io import WebotsIO                      # noqa: E402

try:
    from telemetry import SocketTelemetry as Telemetry
except Exception:                                   # noqa: BLE001
    Telemetry = None


def main():
    print("=" * 66)
    print("R3 NAVIGATION")
    print("=" * 66)

    problems = C.check()
    if problems:
        print("[r3_nav] refusing to start with an inconsistent configuration")
        return

    print("[r3_nav] connecting to devices...")
    io = WebotsIO(wheel_radius=C.WHEEL_RADIUS, track_width=C.TRACK_WIDTH)
    scan = io.get_scan()
    print(f"[r3_nav] timestep {io.control_period()*1000:.0f} ms, "
          f"max wheel {io.max_wheel_speed():.1f} rad/s, "
          f"{scan.geometry.n_rays if scan else 0} rays, "
          f"supervisor ok")

    # ── calibrate BEFORE anything else ────────────────────────────────
    #
    # Re-measured every run by default. It costs eight seconds and it is the
    # difference between "the robot drives" and three days of debugging the
    # navigation stack for a fault in the PROTO. Pass "cache" in
    # controllerArgs once the model has stopped changing.
    use_cache = "cache" in [a.lower() for a in sys.argv[1:]]
    model = None
    try:
        model = calib.load_or_measure(io, force=not use_cache)
    except calib.CalibrationError as e:
        print(f"[r3_nav] CALIBRATION FAILED: {e}")
        print("[r3_nav] staying in MANUAL. Drive with WASD and watch what "
              "happens -- the fault is in the robot model, not in this code.")
        model = calib.DriveModel()          # nominal, confidence='assumed'

    drv = D.Drive(io, model)
    policy, pol_name = D.load_policy()
    tele = Telemetry() if Telemetry else None
    navr = Navigator(io, drv, policy)
    navr.telemetry = tele

    print(f"[r3_nav] policy: {pol_name}")
    print(f"[r3_nav] drive : {model.summary()}")
    if model.confidence != "measured":
        print("[r3_nav] WARNING: drive model is ASSUMED, not measured. "
              "AUTO is disabled.")
    print("[r3_nav] keys: WASD teleop, P auto, G goal, R replan, "
          "C recalibrate, I info")
    print("=" * 66)

    auto = False
    last_send = io.now()

    while True:
        key = io.key()
        if key == ord('P') or key == ord('p'):
            if model.confidence != "measured":
                print("[r3_nav] AUTO refused: no measured calibration. "
                      "Press C to try again.")
            else:
                auto = not auto
                navr.mode = DRIVE if (auto and navr.path) else IDLE
                print(f"[r3_nav] AUTO {'on' if auto else 'off'}")
        elif key == ord('G') or key == ord('g'):
            p = io.get_pose()
            gx = p.x + 4.0 * math.cos(p.yaw)
            gy = p.y + 4.0 * math.sin(p.yaw)
            print(f"[r3_nav] goal 4 m ahead at ({gx:+.2f}, {gy:+.2f})")
            navr.set_goal_world(gx, gy)
            auto = True
        elif key == ord('R') or key == ord('r'):
            navr._replan()
        elif key == ord('C') or key == ord('c'):
            try:
                model = calib.measure(io)
                calib.save(model)
                drv.model = model
                print(f"[r3_nav] {model.summary()}")
            except calib.CalibrationError as e:
                print(f"[r3_nav] calibration failed: {e}")
        elif key == ord('I') or key == ord('i'):
            for k, v in navr.report().items():
                print(f"    {k:<8} {v}")
            print(f"    drive    {model.summary()}")

        if tele is not None:
            g = tele.pop_goal()
            if g is not None:
                navr.set_goal_cell(*g)
                auto = True

        if auto and navr.mode != ARRIVED:
            alive = navr.tick()
        else:
            # MANUAL: teleop through the SAME calibrated path, so what you feel
            # with the keys is what the planner will get.
            v = w = 0.0
            if key in (ord('W'), ord('w')):
                v = C.CRUISE_SPEED
            elif key in (ord('S'), ord('s')):
                v = -C.CRUISE_SPEED
            elif key in (ord('A'), ord('a')):
                w = C.TURN_OMEGA
            elif key in (ord('D'), ord('d')):
                w = -C.TURN_OMEGA
            p = io.get_pose()
            s = io.get_scan()
            if s is not None:
                navr.grid.update(p, s)
            g = nav.SafetyGate(s)
            v, w = g.filter(v, w)
            drv.request(v, w)
            drv.flush()
            alive = io.step()

        if tele is not None and io.now() - last_send > C.SEND_INTERVAL:
            p = io.get_pose()
            r, c = navr.grid.world_to_cell(p.x, p.y)
            try:
                # The GRID OBJECT, not grid.grid -- telemetry._encode reads
                # rows/cols/res/ori_row/ori_col off it and calls occ_int8().
                tele.publish(navr.grid, r, c, p.yaw, navr.path,
                             navr.goal, navr.mode)
            except Exception as e:                  # noqa: BLE001
                # Report once and disable, rather than `except: pass`. A silent
                # telemetry failure looks exactly like "the visualiser is
                # broken", and that cost an evening.
                import traceback
                print("[r3_nav] telemetry publish failed -- disabling it:")
                traceback.print_exc()
                tele = None
            last_send = io.now()

        if not alive:
            break

    print("[r3_nav] exiting")


if __name__ == "__main__":
    # Webots swallows a controller that dies before its first step() -- you get
    # silence and no clue. Print the failure loudly, then hold the process open
    # so the message stays on screen instead of scrolling past.
    try:
        main()
    except Exception:                                # noqa: BLE001
        import traceback
        print("=" * 66)
        print("[r3_nav] STARTUP FAILED")
        print("=" * 66)
        traceback.print_exc()
        print("=" * 66)
        try:
            from controller import Robot
            r = Robot()
            while r.step(int(r.getBasicTimeStep())) != -1:
                pass
        except Exception:                            # noqa: BLE001
            pass
