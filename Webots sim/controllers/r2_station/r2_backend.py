#!/usr/bin/env python3
"""
r2_backend.py — connects R2's state machine to the shared pipeline database.
=============================================================================

WHY THIS EXISTS

R2 worked. It just had no reason to move.

`SortingStation` starts in IDLE and only leaves it when `start_order()` is
called, and the only caller was the `O` keypress in r2_station.py. Webots
delivers keyboard input to the *selected* robot; in a six-robot world R2 is not
selected, so the key never arrived. No order, no conveyor, no gantry — visually
identical to a controller that failed to start.

A keyboard was always going to be the wrong trigger here. Orders come from a
pharmacy backend, not from someone clicking the right robot first.

WHAT IT DOES

Polls the pipeline database for orders that need sorting, hands them to the
station, and publishes the station's state back. Deliberately a separate module
from r2_station.py so it can be tested headless against SimStationIO, which is
how the 53 existing checks run.
"""

from __future__ import annotations

import os
import sys
import time

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "backend"))

try:
    import pipeline as P
except Exception as exc:                     # pragma: no cover
    P = None
    _IMPORT_ERROR = exc


class R2Backend:
    """
    Bridge between the pipeline database and one SortingStation.

    `poll_every` throttles database reads. The station ticks at 32 ms; asking
    SQLite for work 31 times a second across six processes is pointless
    contention when an order arrives every few minutes.
    """

    def __init__(self, station, db_path=None, poll_every=0.5, verbose=True,
                 autostart_after=None, demo_items=3, follow_r1=True):
        self.station = station
        self.verbose = verbose
        self.poll_every = poll_every
        self.autostart_after = autostart_after
        self.demo_items = demo_items
        self.follow_r1 = follow_r1

        self.pipe = None
        self.error = None
        self.active_order = None
        self.demo_n = 0
        self.from_r1 = False        # True when the live order came from R1
        self._done_orders = set()   # R1 orders already handed to the station
        self._boot_ts = time.time()  # wall clock; scopes R1's audit trail
        self._last_poll = -1e9
        self._last_state = None
        self._started_at = None

        if P is None:
            self.error = "pipeline import failed: %s" % (_IMPORT_ERROR,)
        else:
            try:
                self.pipe = P.Pipeline(db_path, actor="R2")
            except Exception as exc:
                self.error = "pipeline open failed: %s" % (exc,)
        if self.error and verbose:
            print("[R2/backend] %s" % self.error)
            print("[R2/backend] running WITHOUT the database; "
                  "autostart still applies so the station is not mute.")

    # ── the item ids R2 sorts ─────────────────────────────────────────
    @staticmethod
    def _items_for(order_id, n):
        return ["%s-%d" % (order_id, i) for i in range(n)]

    # ── called every tick ─────────────────────────────────────────────
    def poll(self, now):
        """Look for work and publish state. Returns the item ids just started,
        or None. Cheap to call every tick — it throttles itself."""
        if self._started_at is None:
            self._started_at = now

        self._publish(now)

        if now - self._last_poll < self.poll_every:
            return None
        self._last_poll = now

        started = self._take_r1_order(now)
        if started is None:
            started = self._take_order(now)
        if started is None:
            started = self._maybe_autostart(now)
        self._advance_stage()
        return started

    # ── R1 -> station ─────────────────────────────────────────────────
    #
    # The real coupling, and the one that makes the item ids mean something.
    #
    # R1 marks an order READY_FOR_R2 once every line item is DONE, and it logs
    # one PICKED event per strip with the strip's DEF name in `detail`. Those
    # DEF names are exactly what the supervisor funnel watcher reports when a
    # strip lands, so R2's outstanding-item list and the objects falling into
    # its hopper are the same identifiers rather than two parallel fictions.
    #
    # Waiting for READY_FOR_R2 rather than reacting to each PICKED matters: R2
    # leaves RECEIVING the moment its list empties, so starting on a partial
    # list would stage the order while R1 was still picking the rest of it.

    def _r1_ready_orders(self):
        try:
            rows = self.pipe.db.execute(
                "SELECT order_id FROM orders WHERE status='READY_FOR_R2' "
                "ORDER BY order_id").fetchall()
        except Exception:
            return []                       # R1's tables are not there yet
        return [r[0] for r in rows]

    def _ward_of(self, order_id):
        try:
            row = self.pipe.db.execute(
                "SELECT ward FROM orders WHERE order_id=?",
                (order_id,)).fetchone()
            return row[0] if row else "WARD-?"
        except Exception:
            return "WARD-?"

    def _r1_outstanding(self):
        """How many line items R1 still owes. Non-zero means strips are still
        on their way down the chute, so the station must not go and invent a
        demo order in the meantime."""
        try:
            return self.pipe.db.execute(
                "SELECT COUNT(*) FROM order_items WHERE status IN "
                "('PENDING','IN_PROGRESS')").fetchone()[0]
        except Exception:
            return 0

    def _r1_strips_for(self, order_id):
        # `events` is an audit trail and survives across runs by design —
        # clear_orders() deliberately does not touch it. Without the timestamp
        # guard, R2 would be handed every strip ORD-1001 has ever been picked
        # for, including the ones from yesterday's run that are not in the
        # world any more, and would wait for them forever.
        rows = self.pipe.db.execute(
            "SELECT detail FROM events WHERE order_id=? AND action='PICKED' "
            "AND ts >= ? ORDER BY event_id",
            (order_id, self._boot_ts)).fetchall()
        # detail is "STRIP_T3B4_1 from T3B4 -> chute"
        return [str(r[0]).split()[0] for r in rows if r[0]]

    def _take_r1_order(self, now):
        if not self.follow_r1 or self.pipe is None:
            return None
        if self.active_order is not None or self.station.state != "IDLE":
            return None
        for oid in self._r1_ready_orders():
            if oid in self._done_orders:
                continue
            ids = self._r1_strips_for(oid)
            if not ids:
                continue
            if not self.station.start_order(ids):
                return None
            self.active_order = oid
            self.from_r1 = True
            self._done_orders.add(oid)
            try:
                # R1 owns the `orders` table; the pipeline table may not have
                # heard of this order yet, so register it before staging it.
                if not self.pipe.orders_at(P.SORTING):
                    self.pipe.start_order(oid, self._ward_of(oid), P.PICKING)
                self.pipe.set_stage(oid, P.SORTING, "R2 accepted from R1")
            except Exception:
                pass
            self._say("R1 finished %s — sorting %d strip(s): %s"
                      % (oid, len(ids), ", ".join(ids)))
            return ids
        return None

    # ── database -> station ───────────────────────────────────────────
    def _take_order(self, now):
        if self.pipe is None or self.active_order is not None:
            return None
        if self.station.state != "IDLE":
            return None
        waiting = self.pipe.orders_at(P.PICKING) + self.pipe.orders_at(P.SORTING)
        if not waiting:
            return None
        order = waiting[0]
        ids = self._items_for(order["order_id"], self.demo_items)
        if not self.station.start_order(ids):
            return None
        self.active_order = order["order_id"]
        try:
            self.pipe.set_stage(self.active_order, P.SORTING, "R2 accepted")
        except KeyError:
            pass
        self._say("order %s accepted (%d items)" % (self.active_order, len(ids)))
        return ids

    def _maybe_autostart(self, now):
        """Start a demo order if nothing has arrived.

        Present so that opening the world shows a working station without also
        having to run an orchestrator. The orchestrator supersedes it; set
        autostart_after=None to switch it off.
        """
        if self.autostart_after is None or self.active_order is not None:
            return None
        if self.station.state != "IDLE":
            return None
        if now - self._started_at < self.autostart_after:
            return None
        if self.follow_r1 and self.pipe is not None:
            if self._r1_outstanding():
                # R1 is mid-pick. Its strips are the order; fabricating one now
                # would consume the containers they are about to need, and R2
                # would then sit in RECEIVING waiting for demo items nobody is
                # going to drop.
                return None
            if self._done_orders:
                # A real order has already been through. The demo order exists
                # to prove the station is alive when nothing else is driving
                # it; something else has now driven it.
                return None
        self.demo_n += 1
        oid = "DEMO-%d" % self.demo_n
        ids = self._items_for(oid, self.demo_items)
        if not self.station.start_order(ids):
            return None
        self.active_order = oid
        if self.pipe is not None:
            try:
                self.pipe.start_order(oid, "WARD-DEMO", P.SORTING)
            except Exception:
                pass
        self._say("no backend order after %.0f s — starting %s so the station "
                  "is visibly alive" % (self.autostart_after, oid))
        return ids

    # ── station -> database ───────────────────────────────────────────
    def _advance_stage(self):
        if self.pipe is None or self.active_order is None:
            return
        st = self.station.state
        if st == "STAGED":
            self._set(P.STAGED, "container ready for R3")
            self.active_order = None
            self.from_r1 = False
        elif st == "FAULT":
            self._set(P.FAILED, self.station.fault_reason or "station fault")
            self.active_order = None
            self.from_r1 = False

    def _set(self, stage, detail):
        try:
            self.pipe.set_stage(self.active_order, stage, detail)
            self._say("%s -> %s" % (self.active_order, stage))
        except KeyError:
            pass

    def _publish(self, now):
        if self.pipe is None:
            return
        if self.station.state == self._last_state:
            return
        self._last_state = self.station.state
        self.pipe.publish_robot("R2", mode=self.station.state,
                                detail=self.station.fault_reason or "")

    def _say(self, msg):
        if self.verbose:
            print("[R2/backend] %s" % msg)
