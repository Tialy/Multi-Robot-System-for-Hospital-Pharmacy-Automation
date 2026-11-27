#!/usr/bin/env python3
"""
test_gantry.py — run the gantry controller's REAL main loop, headless.

    python3 test_gantry.py

WHY THIS EXISTS

The first version of r2_gantry.py shipped with a TypeError three lines into
main(): `reachability_report()` returns `(count, text)` and was iterated as if
it were a list of lines. It crashed on the first tick in Webots.

It got past me because the only dry run I could do was to exec the file up to
`def main()` and inspect the sequence it builds. That checked the data and
never executed a single line of the loop. The lint pass did not catch it
either -- it finds undefined names, and this was a type error on a name that
was perfectly well defined.

So `main()` now takes an `io` and a tick budget, and this runs it against
`SimStationIO`: the same loop, the same sequence, the same prints, driven by a
model that refuses to pretend an illegal actuator move succeeded.
"""

import io as _io
import os
import sys
import contextlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "r2_station"))

import config as C                                            # noqa: E402
from station_io import SimStationIO, _AXIS_LIMITS             # noqa: E402
import r2_gantry as RG                                        # noqa: E402

_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name
          + (f"  [{detail}]" if detail else ""))
    return ok


def main():
    print("=" * 70)
    print("R2 gantry controller — headless")
    print("=" * 70)

    print("\n1. The sequence is well formed")
    seq = RG.build_sequence()
    check("it has steps", len(seq) > 10, f"{len(seq)}")
    def groups(st):
        return sum([any(v is not None for v in (st.gx, st.gz)),
                    st.lift is not None,
                    any(v is not None for v in (st.ct, st.cr))])
    mixed = [st.label for st in seq if groups(st) != 1]
    check("every step moves exactly one group: gantry, lift, or conveyor",
          not mixed, str(mixed[:2]))
    check("the platform is aimed at all nine slots",
          sum(1 for st in seq if st.label.startswith("AIM")) == 9,
          f"{sum(1 for st in seq if st.label.startswith('AIM'))}")
    # From station_io, not hand-copied. The copy that used to live here knew
    # about gx/gz/lift only, so the day the conveyor gained two axes it threw
    # a KeyError instead of checking them.
    lim = _AXIS_LIMITS
    out = [f"{s.label}: {a}={v:+.3f}" for s in seq
           for a, v in s.targets().items()
           if not (lim[a][0] - 1e-9 <= v <= lim[a][1] + 1e-9)]
    check("every target is inside its axis limits", not out, str(out[:2]))
    check("the tour visits all nine R2 slots",
          sum(1 for s in seq if s.label.startswith("TOUR  — lower"))
          == C.R2_GRID_ROWS * C.R2_GRID_COLS,
          f"{sum(1 for s in seq if s.label.startswith('TOUR  — lower'))}")

    print("\n2. main() runs — the whole loop, not just the data")
    # This is the check that would have caught the shipped crash.
    sim = SimStationIO(quiet=True)
    buf = _io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            result = RG.main(io=sim, kb=None, max_ticks=40000)
        crashed = None
    except Exception as exc:                                   # noqa: BLE001
        result, crashed = None, "%s: %s" % (type(exc).__name__, exc)
    check("main() runs without raising", crashed is None, crashed or "")
    if crashed:
        print("\n".join(buf.getvalue().splitlines()[-6:]))
        return 1

    log = buf.getvalue()
    check("it printed the reachability report", "r2[0,0]" in log)
    check("it reported no unreachable slot", "OUT OF RANGE" not in log,
          [l for l in log.splitlines() if "OUT OF RANGE" in l][:1])

    print("\n3. It actually completed laps")
    check("at least one full lap finished", result["laps"] >= 1,
          f"{result['laps']} lap(s) in {result['ticks']} ticks "
          f"({result['ticks'] * C.CONTROL_PERIOD:.0f} s)")
    stuck = [l for l in log.splitlines() if "did not arrive" in l]
    check("no step timed out", not stuck, stuck[0] if stuck else "")

    print("\n4. The simulator saw nothing illegal")
    # SimStationIO records a violation for a horizontal move with the lift
    # extended, or a descent onto an occupied slot. It is the reason the
    # interlock claim in the docstring is a claim about behaviour and not
    # about intent.
    check("no interlock violation", not sim.violations,
          sim.violations[0] if sim.violations else "")
    # NOT "the lift ends stowed" -- the run is cut at a tick budget, which can
    # land mid-descent, so that asserted something the test itself made
    # arbitrary. The invariant that actually matters is structural: every
    # lower is followed by a raise, so the lift can never be left extended
    # going into a traverse. The zero violations above is the runtime half of
    # the same claim.
    lowers = [n for n, st in enumerate(seq) if st.label.startswith("TOUR  — lower")]
    unmatched = [seq[n].label for n in lowers
                 if n + 1 >= len(seq)
                 or seq[n + 1].targets().get("lift") != 0.0]
    check("every lower is immediately followed by a raise", not unmatched,
          str(unmatched[:2]))

    print("\n" + "=" * 70)
    bad = [n for n, ok in _res if not ok]
    print(f"{len(_res)-len(bad)} / {len(_res)} checks passed")
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
