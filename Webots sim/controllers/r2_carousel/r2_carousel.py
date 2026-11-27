#!/usr/bin/env python3
"""
r2_carousel.py -- Webots entry point for the carousel R2. Wiring only.
=======================================================================

The level comes from controllerArgs in the world file:

    controllerArgs [ "--level=3" ]

    1  R2 STANDS UP      static self-check
    2  R2 MOVES          stepper + servo exercised, every move checked
    3  R2 SORTS          strips dropped where R1 drops them, one order
                         discharged into a box at the dock
    4  R2 HANDS TO R3    the mini tank docks, loads, delivers, returns
    5  END TO END        R1 + R2 + R3 on the shared database (default)

Headless check of the logic, no Webots needed:

    python3 test_carousel.py
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from controller import Supervisor          # noqa: E402

import levels                              # noqa: E402
from carousel_io import WebotsCarouselIO   # noqa: E402


def main():
    level = 5
    for a in sys.argv[1:]:
        if a.startswith("--level="):
            level = int(a.split("=", 1)[1])
    robot = Supervisor()
    io = WebotsCarouselIO(robot)
    run = {1: levels.level1, 2: levels.level2, 3: levels.level3,
           4: getattr(levels, "level4", None),
           5: getattr(levels, "level5", None)}.get(level)
    if run is None:
        print("[R2] no such level: %s" % level, flush=True)
        return
    run(io)
    # levels 1 and 2 finish; keep the controller alive so the world stays up
    while io.step():
        pass


if __name__ == "__main__":
    main()
