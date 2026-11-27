"""
Backend + DBMS for R1.

This is the "Database answers *where should I go*" half of the architecture.
Everything R1 knows before it opens its eyes comes from here: which bin holds a
medicine, what that bin's coordinates are, what the strip should measure, and
which order it belongs to.  Everything R1 learns after opening its eyes goes
back in here as an audit event.

SQLite, because it is in the Python standard library and needs no server - swap
the connection string for PostgreSQL later and the queries are unchanged.

Schema
    medicines    catalogue: id, name, nominal dimensions
    bins         bin_id -> x, y, assigned medicine  (the shelf coordinate map)
    stock        one row per physical strip in the world, with its status
    orders       one prescription
    order_items  medicine + quantity within an order
    events       append-only audit trail: every pick, verify, fail, drop
"""

import os
import sqlite3
import time

import r1_config as cfg

DEFAULT_DB = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "data", "pharmacy.db")

SCHEMA = """
CREATE TABLE IF NOT EXISTS medicines (
    medicine_id TEXT PRIMARY KEY,
    name        TEXT NOT NULL,
    length_m    REAL NOT NULL,
    width_m     REAL NOT NULL,
    thickness_m REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS bins (
    bin_id      TEXT PRIMARY KEY,
    x           REAL NOT NULL,
    y           REAL NOT NULL,
    tier        INTEGER NOT NULL,
    col_idx     INTEGER NOT NULL,
    medicine_id TEXT NOT NULL REFERENCES medicines(medicine_id)
);
CREATE TABLE IF NOT EXISTS stock (
    strip_def   TEXT PRIMARY KEY,
    bin_id      TEXT NOT NULL REFERENCES bins(bin_id),
    medicine_id TEXT NOT NULL REFERENCES medicines(medicine_id),
    status      TEXT NOT NULL DEFAULT 'IN_BIN'
);
CREATE TABLE IF NOT EXISTS orders (
    order_id    TEXT PRIMARY KEY,
    patient_id  TEXT NOT NULL,
    ward        TEXT NOT NULL,
    status      TEXT NOT NULL DEFAULT 'PENDING',
    created_at  REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS order_items (
    item_id     INTEGER PRIMARY KEY AUTOINCREMENT,
    order_id    TEXT NOT NULL REFERENCES orders(order_id),
    medicine_id TEXT NOT NULL REFERENCES medicines(medicine_id),
    quantity    INTEGER NOT NULL DEFAULT 1,
    picked      INTEGER NOT NULL DEFAULT 0,
    status      TEXT NOT NULL DEFAULT 'PENDING',
    claimed_by  TEXT
);
CREATE TABLE IF NOT EXISTS events (
    event_id    INTEGER PRIMARY KEY AUTOINCREMENT,
    ts          REAL NOT NULL,
    order_id    TEXT,
    item_id     INTEGER,
    action      TEXT NOT NULL,
    detail      TEXT,
    arm         TEXT
);
CREATE TABLE IF NOT EXISTS runtime (
    key         TEXT PRIMARY KEY,
    value       TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_stock_bin ON stock(bin_id, status);
CREATE INDEX IF NOT EXISTS idx_items_order ON order_items(order_id, status);
"""


class Inventory:
    def __init__(self, path=DEFAULT_DB, reset=False):
        self.path = path
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        if reset and os.path.exists(path):
            os.remove(path)
        # Four arms run as four separate controller processes, all opening this
        # one file within milliseconds of each other.
        #
        # Order matters here.  Switching to WAL needs a brief exclusive lock, so
        # if `busy_timeout` is set AFTER it, the pragma itself has no timeout to
        # obey and whichever process loses the race dies with "database is
        # locked" before it has started.  The timeout goes first, and the whole
        # open is retried, because two arms can still collide inside sqlite's
        # own retry window.
        last = None
        for attempt in range(12):
            try:
                self.db = sqlite3.connect(path, timeout=20.0)
                self.db.row_factory = sqlite3.Row
                self.db.execute("PRAGMA busy_timeout=20000")
                self.db.execute("PRAGMA journal_mode=WAL")
                self.db.execute("PRAGMA synchronous=NORMAL")
                self.db.executescript(SCHEMA)
                self.db.commit()
                return
            except sqlite3.Error as exc:
                last = exc
                try:
                    self.db.close()
                except Exception:
                    pass
                time.sleep(0.25 + 0.1 * attempt)
        raise RuntimeError("could not open %s after 12 attempts: %s" % (path, last))

    def close(self):
        self.db.close()

    # -- seeding -----------------------------------------------------------
    def seed(self, strip_records):
        """strip_records: list of dicts with strip_def, bin_id, medicine_id."""
        cur = self.db.cursor()
        for mid, meta in cfg.MEDICINES.items():
            L, W, T = meta["size"]
            cur.execute("INSERT OR REPLACE INTO medicines VALUES (?,?,?,?,?)",
                        (mid, meta["name"], L, W, T))
        for bin_id, b in cfg.BINS.items():
            cur.execute("INSERT OR REPLACE INTO bins VALUES (?,?,?,?,?,?)",
                        (bin_id, b["x"], b["y"], b["tier"], b["col"], b["medicine_id"]))
        for s in strip_records:
            cur.execute("INSERT OR REPLACE INTO stock VALUES (?,?,?,'IN_BIN')",
                        (s["strip_def"], s["bin_id"], s["medicine_id"]))
        self.db.commit()

    # -- lookups -----------------------------------------------------------
    def bin_for(self, medicine_id, tier=None):
        """Which bin should this arm go to for this medicine?

        Scoped to one tier when `tier` is given, because an arm physically
        cannot reach another shelf.  Prefers the fullest bin.
        """
        sql = ("SELECT b.bin_id, b.x, b.y, b.tier, COUNT(s.strip_def) AS n "
               "FROM bins b JOIN stock s ON s.bin_id = b.bin_id "
               "WHERE b.medicine_id = ? AND s.status = 'IN_BIN' ")
        args = [medicine_id]
        if tier is not None:
            sql += "AND b.tier = ? "
            args.append(tier)
        sql += "GROUP BY b.bin_id ORDER BY n DESC LIMIT 1"
        row = self.db.execute(sql, args).fetchone()
        return dict(row) if row else None

    def medicine(self, medicine_id):
        row = self.db.execute("SELECT * FROM medicines WHERE medicine_id = ?",
                              (medicine_id,)).fetchone()
        return dict(row) if row else None

    def strips_in_bin(self, bin_id):
        return [dict(r) for r in self.db.execute(
            "SELECT * FROM stock WHERE bin_id = ? AND status = 'IN_BIN'", (bin_id,))]

    def stock_count(self, medicine_id):
        return self.db.execute(
            "SELECT COUNT(*) FROM stock WHERE medicine_id = ? AND status = 'IN_BIN'",
            (medicine_id,)).fetchone()[0]

    # -- orders ------------------------------------------------------------
    def create_order(self, order_id, patient_id, ward, items):
        """items: list of (medicine_id, quantity)."""
        self.db.execute("INSERT OR REPLACE INTO orders VALUES (?,?,?,'PENDING',?)",
                        (order_id, patient_id, ward, time.time()))
        for mid, qty in items:
            self.db.execute(
                "INSERT INTO order_items (order_id, medicine_id, quantity) VALUES (?,?,?)",
                (order_id, mid, qty))
        self.db.commit()
        self.log(order_id, None, "ORDER_CREATED", "ward=%s patient=%s" % (ward, patient_id))

    def claim_item(self, arm, tier):
        """Atomically take the next line item this arm can actually serve.

        Four arms poll this concurrently, so selecting an item and marking it
        taken has to be one indivisible step - otherwise two arms read the same
        PENDING row, both set it to IN_PROGRESS, and the same prescription line
        gets picked twice.

        The guard is the UPDATE's own WHERE clause: only the arm whose update
        actually changes a row has the claim.  BEGIN IMMEDIATE takes the write
        lock up front so the read and the write cannot be interleaved.

        An arm can only serve medicines stocked on its own shelf, which is what
        makes this allocation rather than a plain queue.
        """
        cur = self.db.cursor()
        try:
            cur.execute("BEGIN IMMEDIATE")
            row = cur.execute(
                "SELECT i.*, o.ward, o.patient_id FROM order_items i "
                "JOIN orders o ON o.order_id = i.order_id "
                "WHERE i.status = 'PENDING' "
                "  AND EXISTS (SELECT 1 FROM bins b JOIN stock s ON s.bin_id = b.bin_id "
                "              WHERE b.medicine_id = i.medicine_id "
                "                AND b.tier = ? AND s.status = 'IN_BIN') "
                "ORDER BY o.created_at, i.item_id LIMIT 1", (tier,)).fetchone()
            if row is None:
                self.db.rollback()
                return None
            cur.execute(
                "UPDATE order_items SET status = 'IN_PROGRESS', claimed_by = ? "
                "WHERE item_id = ? AND status = 'PENDING'", (arm, row["item_id"]))
            won = cur.rowcount == 1
            self.db.commit()
        except sqlite3.Error:
            self.db.rollback()
            return None
        return dict(row) if won else None

    def resume_item(self, arm, tier):
        """Re-take an item this arm had already started, after a partial pick."""
        row = self.db.execute(
            "SELECT i.*, o.ward, o.patient_id FROM order_items i "
            "JOIN orders o ON o.order_id = i.order_id "
            "WHERE i.status = 'IN_PROGRESS' AND i.claimed_by = ? "
            "ORDER BY i.item_id LIMIT 1", (arm,)).fetchone()
        return dict(row) if row else None

    def work_remains(self, tier):
        """Is there anything left that this tier could still serve?"""
        return self.db.execute(
            "SELECT COUNT(*) FROM order_items i WHERE i.status = 'PENDING' "
            "  AND EXISTS (SELECT 1 FROM bins b JOIN stock s ON s.bin_id = b.bin_id "
            "              WHERE b.medicine_id = i.medicine_id "
            "                AND b.tier = ? AND s.status = 'IN_BIN')",
            (tier,)).fetchone()[0] > 0

    def release_item(self, item_id, status="PENDING"):
        """Hand an item back so another arm can try it."""
        self.db.execute(
            "UPDATE order_items SET status = ?, claimed_by = NULL WHERE item_id = ?",
            (status, item_id))
        self.db.commit()

    def set_item_status(self, item_id, status):
        self.db.execute("UPDATE order_items SET status = ? WHERE item_id = ?",
                        (status, item_id))
        self.db.commit()

    def record_pick(self, item_id, strip_def):
        """One strip successfully moved from bin to staging tray."""
        cur = self.db.cursor()
        cur.execute("UPDATE stock SET status = 'IN_TRAY', bin_id = 'TRAY' "
                    "WHERE strip_def = ?", (strip_def,))
        cur.execute("UPDATE order_items SET picked = picked + 1 WHERE item_id = ?",
                    (item_id,))
        row = cur.execute("SELECT picked, quantity, order_id FROM order_items "
                          "WHERE item_id = ?", (item_id,)).fetchone()
        done = row["picked"] >= row["quantity"]
        cur.execute("UPDATE order_items SET status = ? WHERE item_id = ?",
                    ("DONE" if done else "IN_PROGRESS", item_id))
        if done:
            remaining = cur.execute(
                "SELECT COUNT(*) FROM order_items WHERE order_id = ? AND status != 'DONE'",
                (row["order_id"],)).fetchone()[0]
            if remaining == 0:
                cur.execute("UPDATE orders SET status = 'READY_FOR_R2' WHERE order_id = ?",
                            (row["order_id"],))
        self.db.commit()
        return done

    def mark_strip(self, strip_def, status):
        self.db.execute("UPDATE stock SET status = ? WHERE strip_def = ?",
                        (status, strip_def))
        self.db.commit()

    # -- audit -------------------------------------------------------------
    def log(self, order_id, item_id, action, detail="", arm=None):
        self.db.execute(
            "INSERT INTO events (ts, order_id, item_id, action, detail, arm) "
            "VALUES (?,?,?,?,?,?)",
            (time.time(), order_id, item_id, action, detail, arm))
        self.db.commit()

    def recent_events(self, n=20):
        return [dict(r) for r in self.db.execute(
            "SELECT * FROM events ORDER BY event_id DESC LIMIT ?", (n,))]

    def summary(self):
        rows = self.db.execute(
            "SELECT medicine_id, COUNT(*) AS n FROM stock "
            "WHERE status = 'IN_BIN' GROUP BY medicine_id").fetchall()
        return {r["medicine_id"]: r["n"] for r in rows}

    # -- run lifecycle -----------------------------------------------------
    def clear_orders(self):
        """Webots reloads the world from scratch every run, so the physical
        state resets.  The order queue has to reset with it or R1 would start
        the second run believing half its shelf is already in the tray."""
        self.db.execute("DELETE FROM order_items")
        self.db.execute("DELETE FROM orders")
        self.db.commit()

    def set_runtime(self, key, value):
        self.db.execute("INSERT OR REPLACE INTO runtime VALUES (?,?)",
                        (key, str(value)))
        self.db.commit()

    def get_runtime(self, key):
        row = self.db.execute("SELECT value FROM runtime WHERE key = ?",
                              (key,)).fetchone()
        return row["value"] if row else None

    def clear_runtime(self, key):
        self.db.execute("DELETE FROM runtime WHERE key = ?", (key,))
        self.db.commit()

    def pending_count(self):
        return self.db.execute(
            "SELECT COUNT(*) FROM order_items WHERE status IN ('PENDING','IN_PROGRESS')"
        ).fetchone()[0]


DEMO_ORDERS = [
    dict(order_id="ORD-1001", patient_id="P-4471", ward="Ward 3",
         items=[("MED-104", 1), ("MED-101", 1)]),
    dict(order_id="ORD-1002", patient_id="P-4472", ward="Ward 5",
         items=[("MED-103", 1), ("MED-106", 1)]),
    dict(order_id="ORD-1003", patient_id="P-4473", ward="Ward 3",
         items=[("MED-102", 1), ("MED-105", 1)]),
]


def load_orders(path):
    """Read data/orders.json if the team has written their own prescriptions,
    otherwise fall back to the built-in demo set."""
    if path and os.path.exists(path):
        import json
        with open(path) as fh:
            return json.load(fh)
    return DEMO_ORDERS
