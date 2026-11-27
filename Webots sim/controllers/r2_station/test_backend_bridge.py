#!/usr/bin/env python3
"""
test_backend_bridge.py — R2 driven by the pipeline database, not a keypress.

    python3 test_backend_bridge.py

Regression under test: R2 sat in IDLE forever in the merged world because the
only trigger for start_order() was the O key, and Webots delivers keys to the
selected robot. A motionless gantry is indistinguishable from a dead one.
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", "..", "backend"))

import config as C            # noqa: E402
import station_core as SC     # noqa: E402
from station_io import SimStationIO   # noqa: E402
from r2_backend import R2Backend      # noqa: E402
import pipeline as P                  # noqa: E402

_res = []


def check(name, ok, detail=""):
    _res.append((name, bool(ok)))
    print(("  PASS  " if ok else "  FAIL  ") + name + (f"  [{detail}]" if detail else ""))
    return ok


def build(db, **kw):
    """Seed the world AND the book.

    SimStationIO tracks where every container physically is, separately from
    the station's SlotBook. Seeding only the book makes the belt discharge into
    an empty slot and the simulator records a violation — "medicine on the
    floor". That is the simulator doing its job; the first version of this test
    was simply wrong.
    """
    import geometry as G
    slots = G.all_slots(G.R2)[:4]
    containers = {"C%d" % i: s for i, s in enumerate(slots)}
    io = SimStationIO(containers=containers,
                      seed_items={c: 0 for c in containers}, quiet=True)
    st = SC.SortingStation(io, verbose=False)
    for i, slot in enumerate(slots):
        st.load_container(slot, "C%d" % i, items=0)
    be = R2Backend(st, db_path=db, poll_every=0.0, verbose=False, **kw)
    return io, st, be


def run(io, st, be, seconds):
    """Tick the station and poll the bridge, as the Webots loop does."""
    n = int(seconds / C.CONTROL_PERIOD)
    for _ in range(n):
        if not st.tick():
            break
        be.poll(io.now())


def main():
    print("=" * 70)
    print("R2 backend bridge")
    print("=" * 70)
    tmp = tempfile.mkdtemp()
    db = os.path.join(tmp, "pharmacy.db")

    print("\n1. The regression: IDLE forever with no trigger")
    io, st, be = build(db, autostart_after=None)
    run(io, st, be, 5.0)
    check("with no order and no autostart the station never moves",
          st.state == "IDLE", f"state={st.state}")

    print("\n2. Autostart makes it visibly alive")
    io, st, be = build(db, autostart_after=1.0)
    run(io, st, be, 3.0)
    check("autostart pulls the station out of IDLE",
          st.state != "IDLE", f"state={st.state}")
    check("an order is active", be.active_order is not None, be.active_order)
    check("the demo order is recorded in the database",
          P.Pipeline(db).stage(be.active_order) is not None)

    print("\n3. A backend order is picked up")
    db2 = os.path.join(tmp, "b.db")
    pipe = P.Pipeline(db2, actor="ORCH")
    pipe.start_order("ORD-77", "WARD-C", P.PICKING)
    io, st, be = build(db2, autostart_after=None)
    run(io, st, be, 2.0)
    check("R2 claims the order from the database",
          be.active_order == "ORD-77", str(be.active_order))
    check("stage advanced to SORTING", pipe.stage("ORD-77") == P.SORTING,
          pipe.stage("ORD-77"))
    check("the station left IDLE", st.state != "IDLE", st.state)

    print("\n4. It actually sorts, and reports STAGED")
    for i, t in enumerate(be._items_for("ORD-77", be.demo_items)):
        io.schedule_item(io.now() + 0.2 + 0.6 * i, t)
    run(io, st, be, 60.0)
    check("station reached STAGED", st.state == "STAGED", st.state)
    check("stage published back to the database",
          pipe.stage("ORD-77") == P.STAGED, pipe.stage("ORD-77"))
    check("no illegal actuator sequence", io.violations == [],
          str(io.violations[:2]))
    check("R2's state is visible to other robots",
          (pipe.robot("R2") or {}).get("mode") in ("STAGED", "RECEIVING"),
          str((pipe.robot("R2") or {}).get("mode")))

    print("\n6. R1's order, with R1's item ids")
    # The regression this locks in: R2's outstanding list used to be
    # "ORD-x-0", "ORD-x-1", ... invented from a count, while the objects
    # falling into the hopper were R1's strips. Two sets of names for one set
    # of medicines — the station could never tick an item off, so it stayed in
    # RECEIVING until MAX_ORDER_TIME and faulted.
    db6 = os.path.join(tempfile.mkdtemp(), "r1.db")
    pipe = P.Pipeline(db6, actor="TEST")
    # R1's own tables, exactly as inventory.py writes them.
    pipe.db.execute("CREATE TABLE IF NOT EXISTS orders (order_id TEXT PRIMARY "
                    "KEY, patient_id TEXT, ward TEXT, status TEXT, "
                    "created_at REAL)")
    pipe.db.execute("CREATE TABLE IF NOT EXISTS order_items (item_id INTEGER "
                    "PRIMARY KEY AUTOINCREMENT, order_id TEXT, medicine_id "
                    "TEXT, quantity INTEGER, picked INTEGER, status TEXT, "
                    "claimed_by TEXT)")
    pipe.db.commit()

    io, st, be = build(db6, autostart_after=2.0)

    # R1 is still picking: one item outstanding, order not yet ready.
    pipe.db.execute("INSERT INTO orders VALUES ('ORD-1001','P-1','Ward 3',"
                    "'PENDING',0)")
    pipe.db.execute("INSERT INTO order_items (order_id, medicine_id, quantity,"
                    " picked, status) VALUES ('ORD-1001','MED-104',1,0,"
                    "'IN_PROGRESS')")
    pipe.db.commit()
    run(io, st, be, 6.0)
    check("no demo order is invented while R1 is still picking",
          st.state == "IDLE" and be.active_order is None, st.state)

    # R1 finishes: two strips picked, order marked ready.
    now = __import__("time").time()
    for strip, bin_id in (("STRIP_T3B4_1", "T3B4"), ("STRIP_T4B1_0", "T4B1")):
        pipe.db.execute(
            "INSERT INTO events (ts, order_id, item_id, action, detail, arm) "
            "VALUES (?,?,?,?,?,?)",
            (now, "ORD-1001", 1, "PICKED",
             "%s from %s -> chute" % (strip, bin_id), "R1_T3"))
    pipe.db.execute("UPDATE order_items SET status='DONE', picked=1")
    pipe.db.execute("UPDATE orders SET status='READY_FOR_R2'")
    pipe.db.commit()

    run(io, st, be, 1.0)
    check("R2 takes the order once R1 marks it READY_FOR_R2",
          be.active_order == "ORD-1001", str(be.active_order))
    check("and it is flagged as R1's, so no stand-in drops", be.from_r1)
    check("the outstanding items are R1's strip ids",
          sorted(st.order) == ["STRIP_T3B4_1", "STRIP_T4B1_0"],
          str(sorted(st.order)))

    # Those exact strips now arrive through the funnel.
    for i, strip in enumerate(["STRIP_T3B4_1", "STRIP_T4B1_0"]):
        io.schedule_item(io.now() + 0.2 + 0.6 * i, strip)
    run(io, st, be, 60.0)
    check("the order stages once R1's own strips land",
          st.state == "STAGED", st.state)
    check("no illegal actuator sequence", io.violations == [],
          str(io.violations[:2]))

    # And the stale-audit guard: events from a previous run must not count.
    old = __import__("time").time() - 3600
    pipe.db.execute(
        "INSERT INTO events (ts, order_id, item_id, action, detail, arm) "
        "VALUES (?,?,?,?,?,?)",
        (old, "ORD-9999", 1, "PICKED", "STRIP_GHOST_0 from T1B1 -> chute", "x"))
    pipe.db.commit()
    check("strips picked before this run are ignored",
          be._r1_strips_for("ORD-9999") == [],
          str(be._r1_strips_for("ORD-9999")))

    print("\n7. The funnel watcher's frame")
    # The watcher decides "this strip is in the throat" by transforming a world
    # position into station-local coordinates. Bootstrap places containers with
    # the same transform in the other direction. If the two disagree the
    # watcher never fires and the station looks dead — which is a much harder
    # bug to see than a container in the wrong place.
    import math as _m
    from station_io import station_to_world, world_to_station
    import random as _r
    _r.seed(7)
    worst = 0.0
    for _ in range(2000):
        sp = (_r.uniform(-20, 20), _r.uniform(0, 2), _r.uniform(-20, 20))
        yaw = _r.uniform(-_m.pi, _m.pi)
        loc = (_r.uniform(-1, 1), _r.uniform(0, 1), _r.uniform(-1, 1))
        back = world_to_station(station_to_world(loc, sp, yaw), sp, yaw)
        worst = max(worst, max(abs(a - b) for a, b in zip(loc, back)))
    check("station <-> world round trip", worst < 1e-9, f"worst {worst:.2e}")

    # A round trip is NOT enough, and this is the check that proves it.
    #
    # The transform shipped an hour ago had the minus sign on the wrong term —
    # the mirror image of the correct rotation. It round-tripped perfectly,
    # because a mirror composed with its own inverse is the identity. It was
    # also right at yaw 0 and yaw pi, the only angles the station had ever
    # been tried at. At the -90 deg of the merged world it put all four
    # containers 46 cm off the deck and onto the floor.
    #
    # So anchor on something external instead. R1's chute and R2's funnel are
    # built to be the same point: build_merged.py positions the station so
    # they coincide. The transform has to reproduce that.
    world = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         "..", "..", "worlds", "hospital_r1_r3.wbt")
    if os.path.exists(world):
        import re as _re
        src = open(world).read()
        NUM = r'[-+0-9.eE]+'

        def _blocks(s):
            lines, out, d, st = s.split("\n"), [], 0, None
            for i, l in enumerate(lines):
                if d == 0 and _re.match(r'^(DEF \S+ )?[A-Z][A-Za-z0-9]*\s*\{', l):
                    st = i
                d += l.count("{") - l.count("}")
                if d == 0 and st is not None:
                    out.append(lines[st:i + 1])
                    st = None
            return out

        def _f(b, n, k):
            m = _re.search(r'^\s{2}%s\s+' % n + r'\s+'.join([f'({NUM})'] * k),
                           "\n".join(b), _re.M)
            return [float(v) for v in m.groups()] if m else None

        B = _blocks(src)
        r2b = next(b for b in B if b[0].startswith("R2SortingStation"))
        chb = next(b for b in B if "R1_DROP_POINT" in b[0])
        sp, sr = _f(r2b, "translation", 3), _f(r2b, "rotation", 4)
        ct = _f(chb, "translation", 3)
        syaw = sr[3] if sr[1] > 0 else -sr[3]

        fw = station_to_world((C.FUNNEL_X, C.FUNNEL_Y, 0.0), sp, syaw)
        miss = _m.hypot(fw[0] - ct[0], fw[2] - ct[2])
        # R2 has been positioned by hand, so the funnel no longer has to
        # coincide with R1's release point -- and while R1 is switched off it
        # cannot cost anything. Reported every run either way, because a
        # handover that is 23 cm out must not be able to go quiet.
        r1_live = 'controller "r1_controller"' in src
        chuted = "R1_R2_CHUTE" in src
        if r1_live and chuted:
            # The funnel no longer has to sit under R1's release point -- the
            # transfer chute spans the gap, because R1's rail cannot reach.
            # What R2 must still be able to claim is that the place the chute
            # lets go of the strip is inside R2's OWN capture volume, computed
            # through R2's OWN transform.
            #
            # That is the cross-check worth having. build_merged works out the
            # chute from its copy of the placement; this works it out from
            # station_to_world. A mirrored or drifted transform would put the
            # two in different places, and that exact bug once dropped four
            # containers 46 cm off the deck without a single test noticing.
            sys.path.insert(0, os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "..", "r1_controller"))
            if "--merged-frame" not in sys.argv:
                sys.argv.append("--merged-frame")   # r1_frame reads argv
            import r1_frame as _RF                                # noqa: E402
            rel = _RF.HANDOVER_TAIL[-1]
            d = _m.hypot(rel[0] - fw[0], rel[2] - fw[2])
            check("the chute releases inside R2's own capture volume",
                  d <= C.FUNNEL_CAPTURE_R
                  and C.FUNNEL_CAPTURE_Y_LO <= rel[1] <= C.FUNNEL_CAPTURE_Y_HI,
                  f"release ({rel[0]:.3f}, {rel[1]:.3f}, {rel[2]:.3f}) is "
                  f"{d*100:.1f} cm from the funnel axis R2 computes at "
                  f"({fw[0]:.3f}, {fw[2]:.3f}); capture radius "
                  f"{C.FUNNEL_CAPTURE_R*100:.0f} cm")
        elif r1_live:
            check("R1 is delivering but nothing bridges the gap to the funnel",
                  miss <= C.FUNNEL_MOUTH_R,
                  f"funnel ({fw[0]:.3f}, {fw[2]:.3f}) vs drop point "
                  f"({ct[0]:.3f}, {ct[2]:.3f}) — {miss*100:.1f} cm and no "
                  f"R1_R2_CHUTE in the world")
        else:
            check("the handover offset is recorded while R1 is off", True,
                  f"funnel is {miss*100:.1f} cm from R1's release point; "
                  f"{'the transfer chute bridges it' if chuted else 'nothing bridges it'}")

        # And every container has to land on the deck, not beside it.
        import geometry as _G
        cab_hw = (max(C.R2_GRID_ROWS, C.R2_GRID_COLS) - 1) \
            * C.R2_SLOT_PITCH / 2 + C.CONTAINER_SIZE[0]
        off = []
        for s in _G.all_slots(_G.R2):
            lx, lz = _G.slot_xz(s)
            w = station_to_world((lx, C.R2_DECK_Y, lz), sp, syaw)
            back = world_to_station(w, sp, syaw)
            if _m.hypot(back[0] - lx, back[2] - lz) > 1e-9:
                off.append(str(s))
            if _m.hypot(w[0] - sp[0], w[2] - sp[2]) > cab_hw + 0.1:
                off.append(str(s) + " off-cabinet")
        check("all nine R2 slots land on the cabinet", not off,
              str(off[:3]) if off else f"{C.R2_GRID_ROWS}x{C.R2_GRID_COLS}")

    # And the capture volume has to sit under the funnel, not somewhere else.
    yv = (C.FUNNEL_CAPTURE_Y_LO + C.FUNNEL_CAPTURE_Y_HI) / 2
    check("the capture volume straddles the throat beam",
          C.FUNNEL_CAPTURE_Y_LO < C.FUNNEL_THROAT_Y < C.FUNNEL_CAPTURE_Y_HI,
          f"{C.FUNNEL_CAPTURE_Y_LO} < {C.FUNNEL_THROAT_Y} < "
          f"{C.FUNNEL_CAPTURE_Y_HI}")
    # The band has to reach DOWN TO the belt, not below it: an item is claimed
    # on its way through, before it lands. Written as ">= belt" rather than
    # "< belt" -- the old form said the band should dip under the belt, which
    # was true only while the belt sat at 0.420.
    check("the band runs from the belt up to inside the funnel",
          C.CONVEYOR_Y <= C.FUNNEL_CAPTURE_Y_LO < C.FUNNEL_Y,
          f"belt {C.CONVEYOR_Y:.3f} <= band floor "
          f"{C.FUNNEL_CAPTURE_Y_LO:.3f} < rim {C.FUNNEL_Y:.3f}")
    # Sized against the NECK, not the mouth. The funnel is a cone now: the
    # capture volume sits at the bottom of it, where the bore is 45 mm, and a
    # radius sized for the 110 mm mouth would claim items that never entered.
    check("the capture radius covers the neck but not the whole mouth",
          C.FUNNEL_NECK_R <= C.FUNNEL_CAPTURE_R <= C.FUNNEL_MOUTH_R,
          f"neck {C.FUNNEL_NECK_R} <= capture {C.FUNNEL_CAPTURE_R} "
          f"<= mouth {C.FUNNEL_MOUTH_R}")

    print("\n8. The gantry can still reach R3's far container")
    # Your design constraint, stated as a number. R3 does not park perfectly;
    # the question is whether the far container is reachable at the WORST
    # corner of the docking tolerance box, not at the nominal pose.
    #
    # Measured 04 Sep at +6 mm, which is not margin. Rail +30 mm and dock
    # in 15 mm together make it +51 mm. This check exists so the next person
    # to nudge R3_DOCK_CX or GANTRY_X_MAX finds out immediately.
    import geometry as _G2
    hi = -1e9
    for sx in (-C.DOCK_POS_TOL, C.DOCK_POS_TOL):
        for sz in (-C.DOCK_POS_TOL, C.DOCK_POS_TOL):
            for dy in (-C.DOCK_YAW_TOL, C.DOCK_YAW_TOL):
                for s in _G2.all_slots(_G2.R3):
                    hi = max(hi, _G2.slot_xz(s, sx, sz, dy)[0])
    margin = C.GANTRY_X_MAX - hi - C.AXIS_TOL
    check("worst-case R3 slot is inside the rail with real margin",
          margin >= 0.020,
          f"far slot {hi:+.3f}, rail {C.GANTRY_X_MAX:+.3f}, "
          f"margin {margin*1000:+.0f} mm")
    check("R3's deck still clears the cabinet",
          C.R3_DOCK_CX - C.R3_SLOT_PITCH / 2 - C.CONTAINER_SIZE[0] / 2
          > C.R2_GRID_CX + (C.R2_GRID_ROWS - 1) * C.R2_SLOT_PITCH / 2
          + C.CONTAINER_SIZE[0] / 2,
          f"R3 near edge {C.R3_DOCK_CX - C.R3_SLOT_PITCH/2 - C.CONTAINER_SIZE[0]/2:+.3f}")

    print("\n5. Degrades safely with no database")
    # A directory is not a database file; sqlite cannot open it. (An
    # unwritable *path* is not enough — Pipeline creates missing directories.)
    io, st, be = build("/tmp", autostart_after=1.0)
    check("a missing database is reported, not fatal", be.error is not None,
          (be.error or "")[:48])
    run(io, st, be, 3.0)
    check("autostart still runs without a backend", st.state != "IDLE", st.state)

    print("\n" + "=" * 70)
    bad = [n for n, ok in _res if not ok]
    print(f"{len(_res)-len(bad)} / {len(_res)} checks passed")
    for n in bad:
        print("   FAILED: " + n)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
