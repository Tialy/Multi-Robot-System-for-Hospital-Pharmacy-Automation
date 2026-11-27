#!/usr/bin/env python3
"""
pharmabot.py — Webots entry point.
===================================

Compare this to the original 917-line fused_controller.py. Everything below is
wiring: choose a platform driver, choose a policy, build a Navigator, loop.

That is the deliverable of Phase 1. Porting to the Raspberry Pi later means
changing ONE line:

    io = WebotsIO(...)        ->      io = PiIO(...)

Usage in Webots
---------------
  1. python visualizer.py     (in a normal terminal, optional)
  2. Press Play in Webots
  3. WASD to drive and build the map
  4. P to switch to AUTO
  5. left-click the visualiser map to set a goal
  6. Q to save the map and quit
"""

import os
import sys

# Webots runs controllers with this directory on sys.path already, but being
# explicit means `python pharmabot.py --headless` also works from anywhere.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import config as C
from nav_core import Navigator, OccupancyGrid, Planner
from policy import load_policy
from telemetry import SocketTelemetry


def main():
    here = os.path.dirname(os.path.abspath(__file__))

    # ── 1. platform ───────────────────────────────────────────────────
    from robot_io import WebotsIO
    io = WebotsIO(
        lidar_name="LIDAR",
        max_wheel_speed=15.0,    # SkidBot.proto maxVelocity
        wheel_radius=0.04,       # SkidBot.proto wheel Cylinder radius
        track_width=0.22,
    )

    # ── 2. policy ─────────────────────────────────────────────────────
    # Look next to this file first, then fall back to the old controller
    # folder, so you do not have to duplicate a 2 MB checkpoint.
    # Prefer the exported NumPy policy -- it is the deployment path, so it is
    # the one that should be exercised every day. A backend you only run on the
    # robot is a backend you discover is broken on the robot.
    candidates = [
        os.path.join(here, "skidbot_policy.npz"),
        os.path.join(here, C.RL_MODEL_PATH),
        os.path.join(here, "..", "fused_controller", C.RL_MODEL_PATH),
        os.path.join(here, "..", "2nd", C.RL_MODEL_PATH),
    ]
    model_path = next((p for p in candidates if os.path.exists(p)),
                      candidates[1])
    policy = load_policy(model_path)

    # ── 3. navigation ─────────────────────────────────────────────────
    nav = Navigator(
        io=io,
        policy=policy,
        grid=OccupancyGrid(),
        planner=Planner(),
        telemetry=SocketTelemetry(),
        save_dir=here,
    )

    print("\n[PharmaBot] WASD drive | P toggle AUTO | R replan | Q save+quit")
    print("[PharmaBot] In AUTO, left-click the visualiser map to set a goal.\n")
    _print_active_flags()

    # ── 4. the loop ───────────────────────────────────────────────────
    while io.step() and nav.running:
        nav.tick()

    io.stop()
    nav.grid.save(here)
    print("[PharmaBot] " + nav.timing_report())


def _print_active_flags():
    flags = {k: v for k, v in vars(C).items() if k.startswith("FIX_")}
    on = [k for k, v in flags.items() if v]
    if on:
        print("[PharmaBot] fixes ENABLED: " + ", ".join(on))
    else:
        print("[PharmaBot] all FIX_* flags off -- original behaviour (Phase 1)")


if __name__ == "__main__":
    main()
