#!/usr/bin/env python3
"""
lint_controllers.py — catch undefined names before Webots does.

    python3 tools/lint_controllers.py

WHY

`import config as C` was missing from r3_nav/robot_io.py while the file used
`C.FIX_WORLD_ANCHORED_FRAME`. py_compile passed — a NameError inside a function
body is invisible to compilation — and the headless tests exercised SimIO, not
the Webots path. So the only place the bug lived was the one path no test could
reach, and it surfaced as a crashed controller in the simulator.

pyflakes catches exactly this in under a second. Run it before shipping.
"""
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TARGETS = ["controllers/r3_nav", "controllers/r2_station",
           "controllers/r2_gantry",
           "controllers/r1_controller",
           "backend", "tools"]
# Webots supplies `controller` at runtime; it is not installable here.
IGNORE = ("'controller'", "unable to detect undefined names")


def main():
    bad = 0
    for t in TARGETS:
        d = os.path.join(ROOT, t)
        if not os.path.isdir(d):
            continue
        files = sorted(f for f in os.listdir(d) if f.endswith(".py"))
        out = subprocess.run([sys.executable, "-m", "pyflakes"]
                             + [os.path.join(d, f) for f in files],
                             capture_output=True, text=True)
        lines = [l for l in (out.stdout + out.stderr).splitlines()
                 if l.strip() and not any(i in l for i in IGNORE)]
        # Undefined names are the ones that crash; unused imports are noise.
        fatal = [l for l in lines if "undefined name" in l]
        noise = len(lines) - len(fatal)
        print(f"  {t:28s} {len(files):2d} files   "
              f"{'OK' if not fatal else str(len(fatal)) + ' UNDEFINED NAME(S)'}"
              f"   ({noise} style notes)")
        for l in fatal:
            print("      " + l)
        bad += len(fatal)
    print()
    print("undefined names: %d" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
