"""
navigator.py -- the mode machine. Produces body velocity, nothing else.
========================================================================

    IDLE      no goal
    DRIVE     following the plan (RL policy, or pure pursuit near the goal)
    AVOID     something close ahead; turning away, with hysteresis
    ESCAPE    reverse clear of the robot's own length, then turn
    ARRIVED   within PATH_TOL of the goal

Rules that are not negotiable, each one a bug this project shipped:

  * exactly one actuator write per tick, always, even when idle;
  * the safety gate vetoes the ACTION, never the state, and never blocks the
    manoeuvre that resolves the situation;
  * avoidance uses hysteresis and is time-bounded;
  * the stuck watchdog runs in every mode, not only while driving.
"""

from __future__ import annotations

import math

import config as C
import drive as D
import frames
import nav

IDLE, DRIVE, AVOID, ESCAPE, ARRIVED = "IDLE", "DRIVE", "AVOID", "ESCAPE", "ARRIVED"


class Navigator:
    def __init__(self, io, drv, policy, grid=None, planner=None,
                 verbose=True):
        self.io = io
        self.drive = drv
        self.policy = policy
        self.grid = grid or nav.OccupancyGrid()
        self.planner = planner or nav.Planner()
        self.verbose = verbose

        self.mode = IDLE
        self.goal = None
        self.goal_request = None
        self.path = []
        self.prev_action = 0
        self.vel_norm = self.omega_norm = 0.0

        self._avoid_since = None
        self._clear_since = None
        self._escape_until = None
        self._escape_back_until = None
        self._escape_turn = 1.0
        self._last_check = io.now()
        self._last_pos = (0.0, 0.0)
        self.ticks = 0
        self.vetoes = 0
        self.events = []

    # ── helpers ───────────────────────────────────────────────────────
    def _say(self, msg):
        line = f"[nav t={self.io.now():7.2f} {self.mode:<7}] {msg}"
        self.events.append(line)
        if self.verbose:
            print(line)

    def set_goal_world(self, x, y):
        """Goal in NAV-frame metres (x, -z of the Webots world)."""
        self.goal_request = (x, y)
        self.goal = self.grid.world_to_cell(x, y)
        self._replan()

    def set_goal_cell(self, r, c):
        self.goal = (r, c)
        self.goal_request = self.grid.cell_to_world(r, c)
        self._replan()

    def set_goal_webots(self, wx, wz):
        """Goal in WEBOTS WORLD coordinates (x, z) — what everything else in
        the pipeline speaks.

        This exists because `set_goal_world` is a misleading name inherited from
        when there was only one robot: its "world" is the nav frame, which
        before the anchoring fix was relative to wherever R3 spawned. An
        orchestrator holding R2's dock coordinate must not have to know that.
        """
        return self.set_goal_world(*C.world_to_nav(wx, wz))

    # ── how anything else learns what R3 is doing ─────────────────────
    @property
    def arrived(self) -> bool:
        """True once the goal is reached. Poll this, not tick()'s return —
        tick() returns simulator liveness, which is easy to mistake for
        success."""
        return self.mode == ARRIVED

    @property
    def busy(self) -> bool:
        return self.mode in (DRIVE, AVOID, ESCAPE)

    def goal_error(self):
        """Metres from the pose to the goal that was REQUESTED.

        Arrival is judged against `path[-1]`, and A* may relocate a blocked goal
        by up to GOAL_SEARCH_R (1.5 m). So `arrived` can be True while the robot
        is over a metre from where it was sent. Anything with a real tolerance
        — docking, for one — must check this instead.
        """
        if self.goal_request is None:
            return None
        p = self.io.get_pose()
        return math.hypot(self.goal_request[0] - p.x,
                          self.goal_request[1] - p.y)

    def _replan(self):
        if self.goal is None:
            self.path = []
            return
        p = self.io.get_pose()
        start = self.grid.world_to_cell(p.x, p.y)
        cells = self.planner.plan(self.grid.occ_int8(), start, self.goal)
        self.path = self.grid.cells_to_world(cells)
        s = self.planner.stats
        if cells:
            self._say(f"path {len(cells)} cells, {s['expanded']} expanded, "
                      f"{s['seconds']*1000:.0f} ms")
            self.mode = DRIVE
        else:
            self._say(f"no path ({s.get('reason', '?')})")
            self.mode = IDLE

    def _begin_escape(self, now, turn=1.0):
        self.mode = ESCAPE
        self._escape_turn = turn
        self._escape_back_until = now + C.ESCAPE_BACK_TIME
        self._escape_until = self._escape_back_until + C.ESCAPE_TURN_TIME
        self._avoid_since = None
        self._say(f"escaping: reversing {C.ESCAPE_BACK_TIME*C.ESCAPE_SPEED:.2f} m")

    # ── the tick ──────────────────────────────────────────────────────
    def tick(self) -> bool:
        self.ticks += 1
        now = self.io.now()
        pose = self.io.get_pose()
        scan = self.io.get_scan()
        if scan is not None:
            self.grid.update(pose, scan)

        v = omega = 0.0

        # ── stuck watchdog, in EVERY mode ─────────────────────────────
        if now - self._last_check > C.STUCK_TIME:
            moved = math.hypot(pose.x - self._last_pos[0],
                               pose.y - self._last_pos[1])
            if moved < C.STUCK_DIST and self.mode in (DRIVE, AVOID):
                self._say(f"stuck ({moved*100:.1f} cm in "
                          f"{C.STUCK_TIME:.1f} s)")
                self._begin_escape(now, turn=0.8)
            self._last_check = now
            self._last_pos = (pose.x, pose.y)

        # ── ESCAPE ────────────────────────────────────────────────────
        if self.mode == ESCAPE:
            if now < self._escape_until:
                if now < self._escape_back_until:
                    v, omega = -C.ESCAPE_SPEED, 0.0     # straight back first
                else:
                    v, omega = 0.0, C.TURN_OMEGA * self._escape_turn
                return self._finish(v, omega, scan, gate=False)
            self._say("escape done, replanning")
            self._replan()

        # ── arrival ───────────────────────────────────────────────────
        if self.mode in (DRIVE, AVOID) and self.path:
            self.path = nav.trim_path(self.path, pose.x, pose.y)
            gx, gy = self.path[-1]
            if math.hypot(gx - pose.x, gy - pose.y) < C.PATH_TOL:
                self._say("goal reached")
                self.path, self.goal, self.mode = [], None, ARRIVED
                return self._finish(0.0, 0.0, scan)

        # ── AVOID, with hysteresis and a time bound ───────────────────
        engaged = (self.mode == AVOID)
        hit, turn_away = nav.reactive_hit(scan, engaged=engaged)

        if hit and not engaged and self.mode == DRIVE:
            self.mode = AVOID
            self._avoid_since = now
            self._clear_since = None
            self._say("obstacle close, avoiding")

        if self.mode == AVOID:
            if self._avoid_since and now - self._avoid_since > C.AVOID_MAX_TIME:
                self._say(f"avoiding for {C.AVOID_MAX_TIME:.0f} s without "
                          f"resolving")
                self._begin_escape(now, turn=0.9)
                return self._finish(-C.ESCAPE_SPEED, 0.0, scan, gate=False)
            if hit:
                self._clear_since = None
                return self._finish(0.0, turn_away, scan)
            if self._clear_since is None:
                self._clear_since = now
            if now - self._clear_since >= C.AVOID_CLEAR_TIME:
                self._say("clear, replanning")
                self.mode = DRIVE
                self._avoid_since = None
                self._replan()
            else:
                return self._finish(0.0, turn_away * 0.3, scan)

        # ── DRIVE ─────────────────────────────────────────────────────
        if self.mode == DRIVE and self.path:
            gx, gy = self.path[-1]
            d_goal = math.hypot(gx - pose.x, gy - pose.y)

            if d_goal < C.FINAL_APPROACH or self.policy is None:
                v, omega = nav.pure_pursuit(pose.x, pose.y, pose.yaw,
                                            (gx, gy), C.CRUISE_SPEED)
            else:
                wp_cells = max(1, int(round(C.RL_WP_DIST / C.GRID_RES)))
                lk_cells = max(2, int(round(C.RL_LOOK_DIST / C.GRID_RES)))
                nxt, look, desired = nav.waypoints(self.path, pose.x, pose.y,
                                                   wp_cells, lk_cells)
                state = D.build_state(pose.x, pose.y, pose.yaw, nxt, look,
                                      desired, self.prev_action,
                                      self.vel_norm, self.omega_norm)
                action = self.policy.select_action(state)
                vk, ok_ = C.ACTION_KINEMATICS[action]
                a = C.VEL_SMOOTHING
                self.vel_norm = a * self.vel_norm + (1 - a) * vk
                self.omega_norm = a * self.omega_norm + (1 - a) * ok_
                self.prev_action = action
                rl_wheels = D.action_to_canonical_wheels(
                    action, speed_scale=C.CRUISE_SPEED / max(1e-6, C.MAX_SPEED))
                return self._finish(0.0, 0.0, scan, wheels=rl_wheels)

        return self._finish(v, omega, scan)

    def _finish(self, v, omega, scan, gate=True, wheels=None):
        """
        The single exit. Gates, writes exactly once, steps the world.

        `wheels` is the RL path: canonical wheel velocities that must reach the
        motors with their gain untouched, because the policy learned the
        platform's skid scrub as part of its dynamics. The safety gate still
        applies -- it is evaluated on the body-equivalent motion, and if it
        intervenes the command falls back to the body-velocity route, because
        at that point safety outranks fidelity to training.
        """
        if wheels is not None:
            vv, ww = self.drive.model.wheels_to_body(*wheels)
            g = nav.SafetyGate(scan)
            vg, wg = g.filter(vv, ww)
            if g.vetoed:
                self.vetoes += 1
                self.drive.request(vg, wg)
            elif abs(vv) > 1e-9 and abs(vg - vv) > 1e-6:
                f = vg / vv                      # slowed, not stopped: scale
                self.drive.request_canonical_wheels(wheels[0] * f,
                                                    wheels[1] * f)
            else:
                self.drive.request_canonical_wheels(*wheels)
            self.drive.flush()
            return self.io.step()

        if gate:
            g = nav.SafetyGate(scan)
            v, omega = g.filter(v, omega)
            if g.vetoed:
                self.vetoes += 1
        self.drive.request(v, omega)
        self.drive.flush()
        return self.io.step()

    def report(self):
        return {"mode": self.mode, "ticks": self.ticks,
                "vetoes": self.vetoes, "path": len(self.path),
                "goal": self.goal}
