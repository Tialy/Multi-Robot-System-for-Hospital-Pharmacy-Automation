"""
telemetry.py — the visualiser link.
====================================

Same behaviour as GridBroadcaster + CmdReceiver in the original, just packaged
as one object with two methods (`publish`, `pop_goal`) so Navigator depends on a
small interface instead of two globals.

MEASURED PROBLEM (audit section 2.4), NOT fixed in Phase 1:

  - one frame is the whole 1 200 000-cell grid = 1.21 MB
  - at SEND_IV = 0.20 s that is 6.0 MB/s = 48 Mbit/s, sustained, over Wi-Fi
  - serialising it costs 25.6 ms measured (~90 ms on a Pi)
  - sendall() is BLOCKING and holds the lock, inside the control loop

So when Wi-Fi hiccups, the robot's control loop hiccups with it. Phase 2 sets
SEND_IV to 1.0 s and moves this onto a drop-oldest queue; Phase 3 sends only the
local window. `NullTelemetry` exists so the headless tests never touch a socket.
"""

from __future__ import annotations

import json
import queue
import socket
import struct
import threading
import zlib

import numpy as np

import config as C


class NullTelemetry:
    """No sockets, no threads. Used by tests and by headless hardware runs."""

    def __init__(self):
        self._goal = None

    def publish(self, *args, **kwargs):
        pass

    def pop_goal(self):
        g, self._goal = self._goal, None
        return g

    def inject_goal(self, row, col):
        """Test hook: pretend the operator clicked the map."""
        self._goal = (int(row), int(col))


class SocketTelemetry:
    """TCP link to visualizer.py."""

    def __init__(self, host=C.VIS_HOST, map_port=C.MAP_PORT,
                 cmd_port=C.CMD_PORT):
        self.host = host
        self.map_port = map_port
        self.cmd_port = cmd_port

        self._conn = None
        self._conn_lock = threading.Lock()
        self._goal = None
        self._goal_lock = threading.Lock()

        # Depth 1, drop-oldest. Telemetry must never backpressure the robot.
        self._q = queue.Queue(maxsize=1)
        self.sent = 0
        self.dropped = 0

        threading.Thread(target=self._serve_map, daemon=True).start()
        threading.Thread(target=self._serve_cmd, daemon=True).start()
        threading.Thread(target=self._send_loop, daemon=True).start()

    # ── map out ───────────────────────────────────────────────────────
    def _serve_map(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.map_port))
        srv.listen(1)
        print(f"[Telemetry] waiting for visualiser on {self.map_port}")
        while True:
            conn, addr = srv.accept()
            print(f"[Telemetry] visualiser connected: {addr}")
            with self._conn_lock:
                if self._conn:
                    try:
                        self._conn.close()
                    except OSError:
                        pass
                self._conn = conn

    def publish(self, grid, rr, rc, yaw, path_world, goal_cell, mode):
        """
        Called from the control loop. Must NEVER block.

        The original called sendall() right here, holding a lock. sendall on a
        congested Wi-Fi link blocks until the kernel buffer drains -- so a
        network hiccup became a control-loop stall on a robot moving at
        0.6 m/s. Telemetry must never be able to stop the robot.

        Now: serialise onto a 1-deep queue and return. The sender thread does
        the blocking part. If it falls behind, the OLD frame is dropped -- for
        a live map, the newest frame is the only one that matters.
        """
        if self._conn is None:
            return
        frame = self._encode(grid, rr, rc, yaw, path_world, goal_cell, mode)
        try:
            self._q.put_nowait(frame)
        except queue.Full:
            try:
                self._q.get_nowait()          # drop the stale frame
                self._q.put_nowait(frame)
                self.dropped += 1
            except queue.Empty:
                pass

    def _encode(self, grid, rr, rc, yaw, path_world, goal_cell, mode):
        path_cells = [[int(grid.ori_row - wy / grid.res),
                       int(grid.ori_col + wx / grid.res)]
                      for wx, wy in path_world]
        data = grid.occ_int8().tobytes()
        compressed = bool(C.SEND_COMPRESS)
        if compressed:
            data = zlib.compress(data, 1)
        meta = json.dumps({
            'rows': grid.rows, 'cols': grid.cols, 'res': grid.res,
            'robot_row': int(rr), 'robot_col': int(rc),
            'robot_yaw': float(yaw),
            'path': path_cells,
            'goal': list(goal_cell) if goal_cell else None,
            'mode': mode,
            'zlib': compressed,
        }).encode()
        body = struct.pack('>I', len(meta)) + meta + data
        return struct.pack('>I', len(body)) + body

    def _send_loop(self):
        while True:
            frame = self._q.get()
            conn = self._conn
            if conn is None:
                continue
            try:
                conn.sendall(frame)
                self.sent += 1
            except Exception as e:
                print(f"[Telemetry] send failed: {e}")
                self._conn = None

    def _publish_legacy(self, grid, rr, rc, yaw, path_world, goal_cell, mode):
        """The original blocking version, kept for A/B comparison."""
        with self._conn_lock:
            if self._conn is None:
                return
            try:
                path_cells = [[int(grid.ori_row - wy / grid.res),
                               int(grid.ori_col + wx / grid.res)]
                              for wx, wy in path_world]
                binary = grid.occ_int8()
                meta = json.dumps({
                    'rows': grid.rows, 'cols': grid.cols, 'res': grid.res,
                    'robot_row': int(rr), 'robot_col': int(rc),
                    'robot_yaw': float(yaw),
                    'path': path_cells,
                    'goal': list(goal_cell) if goal_cell else None,
                    'mode': mode,
                }).encode()
                data = binary.tobytes()
                frame = struct.pack('>I', len(meta)) + meta + data
                self._conn.sendall(struct.pack('>I', len(frame)) + frame)
            except Exception as e:
                print(f"[Telemetry] broadcast error: {e}")
                self._conn = None

    # ── goals in ──────────────────────────────────────────────────────
    def _serve_cmd(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.cmd_port))
        srv.listen(5)
        while True:
            conn, _ = srv.accept()
            try:
                cmd = json.loads(conn.recv(512).decode())
                if cmd.get('type') == 'goal':
                    with self._goal_lock:
                        self._goal = (int(cmd['row']), int(cmd['col']))
                    print(f"[Telemetry] goal {self._goal}")
            except Exception:
                pass
            finally:
                conn.close()

    def pop_goal(self):
        with self._goal_lock:
            g, self._goal = self._goal, None
            return g
