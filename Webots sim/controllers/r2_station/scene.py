#!/usr/bin/env python3
"""
scene.py — the supervisor-side scene manipulation R2 needs.
=============================================================================

Creating containers and dropping medicines are things a Webots SUPERVISOR does
to the world; they are not part of the station's control logic and they are not
part of its IO abstraction either. They live here so that the merged world's
controller and the bench controller do exactly the same thing, rather than each
carrying its own copy.

That mattered immediately: the first version of `_station_to_world` lived in
r2_station.py, was the mirror image of the correct rotation, and put four
containers 46 cm off the deck. It is now `station_io.station_to_world`, used
by this module and by the funnel watcher, tested against the world file.
"""

from __future__ import annotations

import math

import config as C
import geometry as G
from station_io import station_to_world, world_to_station


class Scene:
    """Supervisor operations on R2's surroundings."""

    def __init__(self, io):
        self.io = io
        self.robot = io.robot
        self.root_children = self.robot.getRoot().getField("children")
        self.self_node = self.robot.getSelf()
        self._spawned = 0
        self._dropped = 0

    # ── frame ─────────────────────────────────────────────────────────
    def to_world(self, x, y, z):
        p = self.self_node.getField("translation").getSFVec3f()
        r = self.self_node.getField("rotation").getSFRotation()
        return station_to_world((x, y, z), p, r[3] if r[1] > 0 else -r[3])

    def verify_frame(self):
        """
        Put a probe at a known station-local point, ask Webots where it ended
        up, and convert back. Report the error.

        EVERY transform test so far has checked the ARITHMETIC — that
        station_to_world and world_to_station agree with each other, and that
        they reproduce a pair of numbers read out of the world file. None of
        them checked the thing that actually decides where a container lands:
        that `getSelf()` hands back the pose those functions are being fed.
        A PROTO whose root Robot did not carry `translation IS translation`
        would pass every one of those tests and still put everything in the
        wrong place, and the symptom would be items appearing somewhere
        plausible-but-wrong with no error anywhere.

        So this is the runtime anchor: it round-trips through the simulator,
        not through my own two functions.
        """
        target = (C.FUNNEL_X, C.FUNNEL_Y, 0.0)
        wx, wy, wz = self.to_world(*target)
        self.root_children.importMFNodeFromString(
            -1, 'DEF _FRAME_PROBE Transform { translation %.6f %.6f %.6f '
                'children [ ] }' % (wx, wy, wz))
        node = self.robot.getFromDef("_FRAME_PROBE")
        if node is None:
            return None, "probe import failed"
        got = node.getPosition()
        back = world_to_station(got,
                                self.self_node.getField(
                                    "translation").getSFVec3f(),
                                self._yaw())
        node.remove()
        err = max(abs(a - b) for a, b in zip(target, back))
        return err, ("intended local (%+.3f, %.3f, %+.3f) -> world "
                     "(%.3f, %.3f, %.3f) -> read back (%+.3f, %.3f, %+.3f)"
                     % (target + tuple(got) + tuple(back)))

    def _yaw(self):
        r = self.self_node.getField("rotation").getSFRotation()
        return r[3] if r[1] > 0 else -r[3]

    # Known landmarks inside the PROTO, with where they are SUPPOSED to be in
    # the station's own frame. Deliberately one low and one high, one on the
    # funnel axis and one off it, so a tipped, mirrored or mis-scaled station
    # cannot pass by coincidence.
    LANDMARKS = [
        ("CABINET", (-0.100, 0.150, 0.000), "the white cube, bottom on the floor"),
        ("FUNNEL_SENSOR", (C.FUNNEL_X, C.FUNNEL_THROAT_Y, -0.030),
         "the through-beam in the funnel throat"),
    ]

    def describe_pose(self):
        """
        Ask the RUNNING simulation where R2's own parts are, and compare with
        where the PROTO says they should be.

        Reading the .wbt and reading the PROTO tells you what was authored. It
        does not tell you what Webots loaded — a cached PROTO, a stale copy on
        a different path, or a node that failed to instantiate all look
        identical from the files. This is the only check that closes that gap,
        and it is the one that was missing while three of us argued about a
        screenshot.
        """
        p = self.self_node.getField("translation").getSFVec3f()
        yaw = self._yaw()
        lines = ["[R2] station node: translation (%.3f, %.3f, %.3f)  yaw %.4f rad"
                 % (p[0], p[1], p[2], yaw),
                 "     local +Y maps to world %s"
                 % (tuple(round(v, 4) for v in
                          station_to_world((0, 1, 0), (0, 0, 0), yaw)),)]
        worst = 0.0
        for name, local, what in self.LANDMARKS:
            node = self.robot.getFromProtoDef(name)
            if node is None:
                lines.append("     %-14s NOT FOUND in the loaded PROTO -- "
                             "Webots is not running the file you edited"
                             % name)
                worst = float("inf")
                continue
            want = station_to_world(local, p, yaw)
            got = node.getPosition()
            err = max(abs(a - b) for a, b in zip(want, got))
            worst = max(worst, err)
            lines.append("     %-14s want (%.3f, %.3f, %.3f)  got (%.3f, "
                         "%.3f, %.3f)  off by %.3f m   %s"
                         % (name, want[0], want[1], want[2],
                            got[0], got[1], got[2], err, what))
        lines.append("     -> %s"
                     % ("upright and where it should be"
                        if worst < 5e-3 else
                        "MISPLACED by %.3f m -- the loaded model is not the "
                        "authored one" % worst))
        return "\n".join(lines), worst

    # ── containers ────────────────────────────────────────────────────
    def spawn_containers(self, station, n=4, slots=None):
        """
        Put n empty containers into R2's first free slots.

        VERIFIES THE IMPORT, because Webots refuses to instantiate a PROTO the
        world has not declared IMPORTABLE and reports it by printing rather
        than by raising. `importMFNodeFromString` returns normally either way.
        Without the getFromDef check the station's book records four containers
        that do not exist and the only symptom is an empty deck.
        """
        colours = ["0.20 0.55 0.85", "0.85 0.45 0.15", "0.30 0.70 0.35",
                   "0.75 0.25 0.60", "0.90 0.80 0.20"]
        free = slots or sorted(station.r2.free_slots(),
                               key=lambda s: (s.row, s.col))
        placed, failed = 0, 0
        for slot in free[:n]:
            self._spawned += 1
            cid = "C%d" % self._spawned
            x, z = G.slot_xz(slot)
            wx, wy, wz = self.to_world(
                x, C.R2_DECK_Y + C.CONTAINER_SIZE[1] / 2 + 0.002, z)
            colour = colours[(self._spawned - 1) % len(colours)]
            self.root_children.importMFNodeFromString(
                -1,
                'DEF %s MedicineContainer { translation %.4f %.4f %.4f '
                'name "%s" lidColor %s }' % (cid, wx, wy, wz, cid, colour))

            if self.robot.getFromDef(cid) is None:
                print("[R2] !! import of %s FAILED. The world must declare\n"
                      "     IMPORTABLE EXTERNPROTO \"../protos/"
                      "MedicineContainer.proto\"" % cid)
                self._spawned -= 1
                failed += 1
                continue

            station.load_container(slot, cid, 0)
            placed += 1
            print("[R2] spawned container %s into %s" % (cid, slot))

        if placed == 0:
            print("[R2] !! no containers were created. The station will report "
                  "'nothing staged' and do nothing, which is correct given an "
                  "empty deck -- the fault is upstream, in the import.")
        return placed

    # ── medicines ─────────────────────────────────────────────────────
    def drop_strip(self, item_id, pick_index=None):
        """
        Release one medicine strip exactly where R1 releases it.

        NOT a tidy drop down the funnel's axis. R1 fans its releases across the
        chute so four arms do not stack strips on one spot, and the very first
        pick of a run lands at the far edge of that fan — which is precisely
        the case a centred test drop would never exercise. The offsets in
        config are measured from R1's own controller through the generated
        frame adapter, not guessed.
        """
        i = self._dropped if pick_index is None else pick_index
        self._dropped += 1
        dz = C.R1_RELEASE_FAN_Z[i % len(C.R1_RELEASE_FAN_Z)]
        dy = C.R1_RELEASE_ABOVE_RIM[i % len(C.R1_RELEASE_ABOVE_RIM)]
        wx, wy, wz = self.to_world(C.FUNNEL_X, C.FUNNEL_Y + dy, dz)
        self.root_children.importMFNodeFromString(
            -1,
            'DEF %s Solid { translation %.4f %.4f %.4f name "%s" '
            'children [ Shape { appearance PBRAppearance { '
            'baseColor 0.95 0.95 0.90 roughness 0.6 } '
            'geometry Box { size %.4f %.4f %.4f } } ] '
            'boundingObject Box { size %.4f %.4f %.4f } '
            'physics Physics { density -1 mass 0.002 } }'
            % (self._def_for(item_id), wx, wy, wz, item_id,
               C.STRIP_SIZE[0], C.STRIP_SIZE[1], C.STRIP_SIZE[2],
               C.STRIP_SIZE[0], C.STRIP_SIZE[1], C.STRIP_SIZE[2]))
        # Read it back. Asking for a position and assuming you got it is how
        # three strips ended up on top of the gantry bridge while the console
        # cheerfully reported them fed into the funnel.
        node = self.robot.getFromDef(self._def_for(item_id))
        if node is None:
            print("[R2] !! %s did not import -- nothing was fed" % item_id)
            return None
        lx, ly, lz = world_to_station(
            node.getPosition(),
            self.self_node.getField("translation").getSFVec3f(), self._yaw())
        off = math.hypot(lx - C.FUNNEL_X, lz)
        print("[R2] fed %s  (R1's pick %d: %+.0f mm off axis, %+.0f mm above "
              "the rim)%s" % (item_id, i, dz * 1000, dy * 1000,
                              "" if off <= C.FUNNEL_MOUTH_R else
                              "\n     !! it landed at local (%+.3f, %.3f, %+.3f)"
                              " -- %.0f mm off the funnel axis, OUTSIDE the "
                              "%.0f mm mouth" % (lx, ly, lz, off * 1000,
                                                 C.FUNNEL_MOUTH_R * 1000)))
        return item_id

    @staticmethod
    def _def_for(item_id):
        """The funnel watcher matches on the DEF prefix, and strips R1 picked
        already carry STRIP_. Anything else is tagged MED_ so it is watched
        too; station_io strips that prefix back off when it reports the id."""
        return item_id if item_id.startswith("STRIP_") else "MED_" + item_id
