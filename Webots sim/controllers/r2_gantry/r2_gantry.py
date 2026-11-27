#!/usr/bin/env python3
"""
r2_gantry.py — make R2's gantry move like a gantry, and nothing else.
=============================================================================

No orders, no containers, no funnel, no database. Three prismatic axes and a
sequence of moves, so that "does the gantry work" has an answer independent of
everything the last two days went into.

WHAT IT DOES, in order

    1. HOME         all three axes to a known start, lift stowed
    2. RAIL         the long X traverse, min to max and back -- the motion
                    that makes a gantry a gantry
    3. CROSS        the Z carriage, min to max and back
    4. LIFT         extend and retract at a spot where nothing is underneath
    5. GRID TOUR    over each of the 9 R2 slots in turn: traverse, lower to
                    just above where a container's lid would be, hold, raise.
                    This is exactly the motion a real pick makes, minus the
                    latch.

    then it loops.

THE ONE RULE IT ENFORCES

A horizontal move with the lift extended would drag the head through whatever
is on the deck. `station_core` has an interlock for that; this controller does
not reuse `station_core`, so it enforces the rule structurally instead: every
step is EITHER a horizontal move OR a lift move, never both, and a horizontal
step refuses to start until the lift reads stowed. A sequencer that cannot
express the illegal move cannot perform it.

WHY NOT JUST RUN THE STATION

Because the station only moves the gantry in SWAPPING, which needs a docked
R3, which needs a container deck that does not exist yet. This gets the axes
proven now, in a world with R1 and R3 switched off, with nothing else able to
be the cause.

    KEYS (click R2 in the 3D view first — Webots sends keys to the selection)
      SPACE  pause / resume        N  skip to the next step
      R      restart the sequence  I  print the axis readout
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "r2_station"))

import config as C                                            # noqa: E402
import geometry as G                                          # noqa: E402
from station_io import WebotsStationIO                        # noqa: E402

HOLD = 0.35          # s to dwell at the bottom of a lower, so it reads as a
                     # deliberate pick rather than a bounce
STEP_TIMEOUT = 25.0  # s before an axis that is not arriving is called out
MARGIN = 0.004       # m clear of a commanded limit, so we never sit on a stop

# Solids worth asking the simulator about at boot. DEF names, defined inside
# R2SortingStation.proto, read back with getFromProtoDef().
WATCH = (("TURNTABLE_PLATE", "the rotating platform — its face must be level"),
         ("CONVEYOR_BELT", "the radial belt — its deck must be level"))


def _cardinal(v):
    """Name the world direction a unit vector points, in this Y-up world."""
    best, name = -2.0, "?"
    for n, a in (("+X", (1, 0, 0)), ("-X", (-1, 0, 0)),
                 ("UP", (0, 1, 0)), ("DOWN", (0, -1, 0)),
                 ("+Z", (0, 0, 1)), ("-Z", (0, 0, -1))):
        d = sum(v[i] * a[i] for i in range(3))
        if d > best:
            best, name = d, n
    return name, math.degrees(math.acos(max(-1.0, min(1.0, best))))


def report_orientation(io):
    """
    Ask the SIMULATOR which way the platform is facing, and say so out loud.

    This exists because of a disagreement worth not repeating. The report from
    the world was "the base is vertical instead of horizontal"; parsing the
    PROTO and drawing it (tools/draw_r2.py) put the turntable's face dead
    level, and the device's copy of the PROTO turned out to differ from mine
    in physics only -- not by a single millimetre of geometry.

    Two readings of one file is not evidence. A number out of the running
    simulator is. Each Solid's local +Y is its face normal: a platform whose
    +Y reads UP is level; one that reads sideways is standing on edge.
    """
    robot = getattr(io, "robot", None)
    if robot is None or not hasattr(robot, "getFromProtoDef"):
        return                                   # headless: nothing to ask
    print("-" * 68)
    print("ORIENTATION, as the simulator has it (each Solid's own +Y):")
    for name, what in WATCH:
        node = robot.getFromProtoDef(name)
        if node is None:
            print("  %-16s NOT FOUND — the PROTO in this world is an older "
                  "copy without the DEF" % name)
            continue
        o = node.getOrientation()                # row-major 3x3, world frame
        up = (o[1], o[4], o[7])                  # the Solid's local +Y
        where, err = _cardinal(up)
        p = node.getPosition()
        verdict = "LEVEL" if where == "UP" and err < 5.0 else "!! NOT LEVEL"
        print("  %-16s at (%+.3f %+.3f %+.3f)  face normal -> %-4s "
              "(%.1f deg off)  %s"
              % (name, p[0], p[1], p[2], where, err, verdict))
        print("      %s" % what)
        if verdict != "LEVEL":
            print("      the platform is tilted in the WORLD, not in the "
                  "PROTO — look for physics on a kinematic part")
    print("-" * 68)


class Step:
    """
    One move, in exactly one of three groups:

        horizontal   gx / gz     the gantry rail and cross carriage
        lift         lift        the gantry head, straight down
        conveyor     ct / cr     the turntable angle and the belt's reach

    Keeping them separate is the interlock. A horizontal gantry move with the
    lift extended drags the head across the deck; a lift descent with the belt
    under it drives the head into the belt. Neither can be expressed here.
    """

    def __init__(self, label, gx=None, gz=None, lift=None,
                 ct=None, cr=None, hold=0.0):
        groups = [any(v is not None for v in (gx, gz)),
                  lift is not None,
                  any(v is not None for v in (ct, cr))]
        assert sum(groups) == 1, \
            "a step moves the gantry OR the lift OR the conveyor, not two"
        self.label, self.hold = label, hold
        self.gx, self.gz, self.lift, self.ct, self.cr = gx, gz, lift, ct, cr

    @property
    def horizontal(self):
        return self.gx is not None or self.gz is not None

    @property
    def lowers(self):
        return self.lift is not None and self.lift > C.LIFT_TRAVEL_SAFE

    def targets(self):
        t = {}
        for name in ("gx", "gz", "lift", "ct", "cr"):
            v = getattr(self, name)
            if v is not None:
                t[name] = v
        return t


def build_sequence():
    """The whole routine, as data. Easy to read, easy to reorder."""
    x_lo = C.GANTRY_X_MIN + MARGIN
    x_hi = C.GANTRY_X_MAX - MARGIN
    z_lo = C.GANTRY_Z_MIN + MARGIN
    z_hi = C.GANTRY_Z_MAX - MARGIN
    mid_x = (x_lo + x_hi) / 2.0

    s = [Step("HOME  — stow the lift", lift=0.0),
         Step("HOME  — centre both horizontal axes", gx=mid_x, gz=0.0),

         Step("RAIL  — traverse to the R1 end", gx=x_lo),
         Step("RAIL  — traverse to the R3 dock end", gx=x_hi),
         Step("RAIL  — back to the R1 end", gx=x_lo),

         Step("CROSS — carriage to -Z", gz=z_lo),
         Step("CROSS — carriage to +Z", gz=z_hi),
         Step("CROSS — carriage centred", gz=0.0),
         ]

    # ── The rotating platform ─────────────────────────────────────────
    # Park the gantry at the far end first: the belt sweeps over the deck, and
    # the two must not be in the same place at the same time.
    s += [Step("PARK  — gantry to the R3 end, clear of the deck", gx=x_hi),
          Step("TURN  — platform hard left", ct=C.TURNTABLE_MIN + 0.02),
          Step("TURN  — platform hard right", ct=C.TURNTABLE_MAX - 0.02),
          Step("TURN  — platform centred", ct=0.0),
          Step("REACH — belt out to the far row", cr=C.REACH_MAX - 0.005,
               hold=HOLD),
          Step("REACH — belt back to receive", cr=C.REACH_PARK)]

    # Aim at each slot the way a real discharge does: rotate, then extend.
    for slot in sorted(G.all_slots(G.R2), key=lambda q: (q.row, q.col)):
        th, reach = G.slot_polar(slot)
        s += [Step("AIM   — platform to %s (%+.0f deg)"
                   % (slot, math.degrees(th)), ct=th),
              Step("FEED  — belt out to %s (r=%.3f)" % (slot, reach),
                   cr=reach, hold=HOLD)]
    s += [Step("PARK  — platform centred", ct=C.TURNTABLE_PARK),
          Step("PARK  — belt retracted, clear of the gantry", cr=C.REACH_PARK)]

    # Lift, somewhere with clear air beneath: over the deck's front row, which
    # the tour has not filled with anything.
    front_x, _ = G.slot_xz(G.Slot(G.R2, C.R2_GRID_ROWS - 1, 1))
    s += [Step("LIFT  — move clear before extending", gx=front_x, gz=0.0),
          Step("LIFT  — extend to the deck", lift=G.lift_for_y(
              C.R2_DECK_Y + C.CONTAINER_TOP), hold=HOLD),
          Step("LIFT  — retract", lift=0.0)]

    # The real motion: over every slot, down, hold, up.
    for slot in sorted(G.all_slots(G.R2), key=lambda q: (q.row, q.col)):
        x, z = G.slot_xz(slot)
        s += [Step("TOUR  — traverse over %s" % slot, gx=x, gz=z),
              Step("TOUR  — lower onto %s" % slot,
                   lift=G.lift_for_slot(slot), hold=HOLD),
              Step("TOUR  — raise from %s" % slot, lift=0.0)]

    s.append(Step("HOME  — recentre", gx=mid_x, gz=0.0))
    return s


def main(io=None, kb=None, max_ticks=None):
    """
    `io` and `max_ticks` exist so this can be run headless against
    SimStationIO. The previous version could only be executed by Webots, so
    the only dry run possible was to exec the file up to `def main()` and
    inspect the sequence -- which walked straight past a TypeError on the
    third line of main() and shipped it.

    A controller whose main loop cannot be run outside the simulator has no
    test, only a review.
    """
    if io is None:
        io = WebotsStationIO()
        from controller import Keyboard                        # noqa: F401
        kb = io.robot.getKeyboard()
        kb.enable(int(io.control_period() * 1000))

    seq = build_sequence()

    print("=" * 68)
    print("R2 GANTRY EXERCISE   —  R1 and R3 are switched off in this world")
    print("  rail  gx  %+.3f .. %+.3f m" % (C.GANTRY_X_MIN, C.GANTRY_X_MAX))
    print("  cross gz  %+.3f .. %+.3f m" % (C.GANTRY_Z_MIN, C.GANTRY_Z_MAX))
    print("  lift      %+.3f .. %+.3f m  (positive lowers the head)"
          % (0.0, C.GANTRY_LIFT_MAX))
    print("  speeds    %.2f m/s horizontal, %.2f m/s lift"
          % (C.GANTRY_XZ_SPEED, C.GANTRY_LIFT_SPEED))
    print("  %d steps in the sequence, then it loops" % len(seq))
    print("  keys      SPACE=pause  N=next  R=restart  I=axis readout")
    print("=" * 68)

    # Report reachability once, from geometry rather than from hope.
    # reachability_report() returns (bad_count, text), not a list of lines.
    bad, report = G.reachability_report()
    print(report)
    print("  %s" % ("every slot is reachable" if bad == 0
                    else "!! %d slot(s) OUT OF RANGE" % bad))
    print("=" * 68)
    report_orientation(io)

    # Write the whole scene tree to data/r2_scene_dump.txt. A picture of a
    # disc standing on edge and a PROTO that says it is flat cannot both be
    # right; this is the file that settles it.
    robot = getattr(io, "robot", None)
    if robot is not None and hasattr(robot, "getRoot"):
        try:
            from scene_dump import dump_scene                  # noqa: E402
            me = robot.getSelf()
            here = me.getPosition() if me is not None else None
            dump_scene(robot, around=here, radius=1.4)
        except Exception as exc:                               # noqa: BLE001
            print("[scene] dump skipped: %r" % (exc,))

    # ...and again once the solver has had a couple of seconds. A part that is
    # level in the file and level at t=0 but tilted at t=2 was pushed there by
    # physics, which is a different bug from a mistyped rotation and wants a
    # different fix.
    recheck_at = 2.0

    i = 0
    started = None
    holding = None
    paused = False
    laps = 0
    commanded = False

    ticks = 0
    while io.step():
        ticks += 1
        if max_ticks is not None and ticks > max_ticks:
            return {"laps": laps, "step": i, "ticks": ticks}
        now = io.now()
        step = seq[i]

        if recheck_at is not None and now >= recheck_at:
            recheck_at = None
            print("[gantry] re-checking orientation at t = %.1f s" % now)
            report_orientation(io)

        k = kb.getKey() if kb is not None else -1
        if k == ord(' '):
            paused = not paused
            print("[gantry] %s" % ("PAUSED" if paused else "resumed"))
        elif k in (ord('N'), ord('n')):
            print("[gantry] skipping %s" % step.label)
            i = (i + 1) % len(seq)
            started = None
            commanded = False
            continue
        elif k in (ord('R'), ord('r')):
            print("[gantry] restarting the sequence")
            i, started, commanded, holding = 0, None, False, None
            continue
        elif k in (ord('I'), ord('i')):
            print("[gantry] gx=%+.4f  gz=%+.4f  lift=%+.4f  (stowed=%s)"
                  % (io.axis("gx"), io.axis("gz"), io.axis("lift"),
                     io.lift_is_stowed()))
        if paused:
            continue

        # ── start the step ────────────────────────────────────────────
        if not commanded:
            # The interlock, enforced by refusing to command rather than by
            # detecting afterwards.
            if step.horizontal and not io.lift_is_stowed():
                io.command_axis("lift", 0.0)
                continue
            # ...and the belt has to be out of the way before anything
            # descends over the deck.
            if step.lowers and not (io.at("ct", C.TURNTABLE_PARK)
                                    and io.at("cr", C.REACH_PARK)):
                io.command_axis("ct", C.TURNTABLE_PARK)
                io.command_axis("cr", C.REACH_PARK)
                continue
            for axis, target in step.targets().items():
                io.command_axis(axis, target)
            started = now
            commanded = True
            print("[gantry] %2d/%d  %-34s -> %s"
                  % (i + 1, len(seq), step.label,
                     "  ".join("%s %+.3f" % (a, t)
                               for a, t in step.targets().items())))

        # ── wait for arrival ──────────────────────────────────────────
        arrived = all(io.at(a, t) for a, t in step.targets().items())

        if arrived and holding is None and step.hold > 0.0:
            holding = now
        if holding is not None and now - holding < step.hold:
            continue

        if arrived:
            i = (i + 1) % len(seq)
            started, commanded, holding = None, False, None
            if i == 0:
                laps += 1
                print("[gantry] ---- lap %d complete ----" % laps)
            continue

        if started is not None and now - started > STEP_TIMEOUT:
            stuck = ["%s wanted %+.3f, reads %+.3f" % (a, t, io.axis(a))
                     for a, t in step.targets().items() if not io.at(a, t)]
            print("[gantry] !! %s did not arrive in %.0f s: %s"
                  % (step.label, STEP_TIMEOUT, "; ".join(stuck)))
            i = (i + 1) % len(seq)
            started, commanded, holding = None, False, None

    print("[gantry] controller exiting")
    return {"laps": laps, "step": i, "ticks": ticks}


if __name__ == "__main__":
    main()
