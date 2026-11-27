"""
env.py — WebotsNavEnv for SkidBot (Staged Curriculum)
======================================================
Curriculum training — reward and state complexity increases automatically
as the agent improves. No manual intervention needed.

Stages (auto-advance based on success rate)
--------------------------------------------
  Stage 1 — Pure goal reaching
             Simple progress reward, goal = next_wp directly.
             Identical signal to original TurtleBot3 env.
             Advances when: success_rate >= 85% over 50 episodes

  Stage 2 — Intermediate waypoints + jerk penalty
             next_wp = intermediate point, lookahead = goal.
             Jerk penalty introduced.
             Advances when: success_rate >= 80% over 50 episodes

  Stage 3 — Full enhancement layer
             All reward components active.
             Speed compliance + curvature preparation added.
             This is the final pre-integration stage.

Integration point
-----------------
  At fusion time, call set_planner_input() each step before env.step().
  Everything else stays identical.

State vector (11-dim) — same across all stages
----------------------------------------------
  [0]   dist_to_wp
  [1]   cos(heading_wp)
  [2]   sin(heading_wp)
  [3]   dist_to_wp2
  [4]   cos(heading_wp2)
  [5]   sin(heading_wp2)
  [6]   desired_speed
  [7]   prev_v_norm
  [8]   prev_omega_norm
  [9]   velocity_norm
  [10]  angular_vel_norm
"""

from controller import Supervisor
import numpy as np
import math
import random
import collections

# ─────────────────────────────────────────────────────────────────────────────
# Constants
# ─────────────────────────────────────────────────────────────────────────────

MAX_SPEED       = 15.0
ARENA_HALF      = 1.0
WAYPOINT_RADIUS = 0.12
MAX_STEPS       = 300
NORM_DIST       = 2.0

ACTION_TABLE = [
    ( 1.0,  1.0),   # 0: forward fast
    ( 0.5,  0.5),   # 1: forward slow
    (-0.5, -0.5),   # 2: reverse
    (-1.0,  1.0),   # 3: spin left
    ( 1.0, -1.0),   # 4: spin right
    ( 0.0,  0.5),   # 5: gentle curve left
    ( 0.5,  0.0),   # 6: gentle curve right
]

ACTION_KINEMATICS = [
    ( 1.0,  0.0),
    ( 0.5,  0.0),
    (-0.5,  0.0),
    ( 0.0, -1.0),
    ( 0.0,  1.0),
    ( 0.25, -0.5),
    ( 0.25,  0.5),
]

STATE_DIM  = 11
ACTION_DIM = 7

# Curriculum thresholds
STAGE_WINDOW    = 50     # episodes to measure success rate over
STAGE1_THRESH   = 0.85   # advance stage 1 → 2
STAGE2_THRESH   = 0.80   # advance stage 2 → 3


# ─────────────────────────────────────────────────────────────────────────────
# Environment
# ─────────────────────────────────────────────────────────────────────────────

class WebotsNavEnv:

    def __init__(self):
        self.robot      = Supervisor()
        self.timestep   = int(self.robot.getBasicTimeStep())
        self.robot_node = self.robot.getSelf()

        # ── Motors ────────────────────────────────────────────────────────
        self.motors = [self.robot.getDevice(n)
                       for n in ["fl_motor", "fr_motor", "rl_motor", "rr_motor"]]
        for m in self.motors:
            m.setPosition(float('inf'))
            m.setVelocity(0.0)

        # ── Goal node ─────────────────────────────────────────────────────
        self.goal = self.robot.getFromDef("GOAL")
        assert self.goal is not None, "DEF GOAL not found in world file."
        self.goal_translation = self.goal.getField("translation")

        # ── Curriculum state ──────────────────────────────────────────────
        self.stage           = 1
        self.stage_history   = collections.deque(maxlen=STAGE_WINDOW)

        # ── Episode state ─────────────────────────────────────────────────
        self.current_step  = 0
        self.prev_action   = 0
        self.prev_distance = None
        self.vel_norm      = 0.0
        self.omega_norm    = 0.0

        # Planner inputs
        self.next_wp       = np.zeros(2, dtype=np.float32)
        self.lookahead_wp  = np.zeros(2, dtype=np.float32)
        self.desired_speed = 1.0

    # ──────────────────────────────────────────────────────────────────────
    # Curriculum management
    # ──────────────────────────────────────────────────────────────────────

    def record_episode_result(self, success: bool):
        """
        Call at end of each episode with whether goal was reached.
        Automatically advances curriculum stage when ready.
        """
        self.stage_history.append(int(success))

        if len(self.stage_history) < STAGE_WINDOW:
            return   # not enough data yet

        rate = sum(self.stage_history) / len(self.stage_history)

        if self.stage == 1 and rate >= STAGE1_THRESH:
            self.stage = 2
            self.stage_history.clear()
            print(f"\n{'='*60}")
            print(f"  CURRICULUM: Advancing to Stage 2")
            print(f"  Intermediate waypoints + jerk penalty now active")
            print(f"{'='*60}\n")

        elif self.stage == 2 and rate >= STAGE2_THRESH:
            self.stage = 3
            self.stage_history.clear()
            print(f"\n{'='*60}")
            print(f"  CURRICULUM: Advancing to Stage 3")
            print(f"  Full enhancement layer active — ready for integration")
            print(f"{'='*60}\n")

    def get_stage(self) -> int:
        return self.stage

    def set_stage(self, stage: int):
        """Manually set stage — use when loading a checkpoint mid-curriculum."""
        self.stage = max(1, min(3, stage))
        print(f"[INFO] Curriculum stage set to {self.stage}")

    # ──────────────────────────────────────────────────────────────────────
    # Public API
    # ──────────────────────────────────────────────────────────────────────

    def reset(self):
        self.robot.simulationResetPhysics()
        self.robot_node.getField("translation").setSFVec3f([0.0, 0.0, 0.0])
        self.robot_node.getField("rotation").setSFRotation([0, 0, 1, 0])
        self._set_motors(0.0, 0.0)

        self.current_step = 0
        self.prev_action  = 0
        self.vel_norm     = 0.0
        self.omega_norm   = 0.0

        goal_pos = self._randomize_goal()
        self._setup_waypoints(goal_pos)

        self.robot.step(self.timestep)

        state = self._get_state()
        self.prev_distance = self._dist_to_wp()
        return state

    def step(self, action: int):
        self.current_step += 1

        lf, rf = ACTION_TABLE[action]
        self._set_motors(lf * MAX_SPEED, rf * MAX_SPEED)
        self.robot.step(self.timestep)

        v_k, o_k        = ACTION_KINEMATICS[action]
        self.vel_norm   = 0.7 * self.vel_norm   + 0.3 * v_k
        self.omega_norm = 0.7 * self.omega_norm + 0.3 * o_k

        state            = self._get_state()
        distance         = self._dist_to_wp()
        reward, done     = self._compute_reward(distance, action)

        if distance < WAYPOINT_RADIUS and not done:
            self.next_wp = self.lookahead_wp.copy()

        self.prev_distance = distance
        self.prev_action   = action
        return state, reward, done

    def stop(self):
        self._set_motors(0.0, 0.0)
        self.robot.step(self.timestep)

    def set_planner_input(self, next_wp, lookahead_wp, desired_speed: float):
        """
        ── INTEGRATION POINT ──────────────────────────────────────────────
        Call each step with teammate's planner output at fusion time.
        """
        self.next_wp       = np.array(next_wp,      dtype=np.float32)
        self.lookahead_wp  = np.array(lookahead_wp, dtype=np.float32)
        self.desired_speed = float(np.clip(desired_speed, 0.0, 1.0))

    # ──────────────────────────────────────────────────────────────────────
    # Waypoint setup (stage-aware)
    # ──────────────────────────────────────────────────────────────────────

    def _setup_waypoints(self, goal_pos: np.ndarray):
        """Configure waypoints based on current curriculum stage."""
        if self.stage == 1:
            # Direct goal — clean, simple signal
            self.next_wp       = goal_pos.copy()
            self.lookahead_wp  = goal_pos.copy()
            self.desired_speed = 1.0

        elif self.stage == 2:
            # Intermediate waypoint introduced
            t = random.uniform(0.4, 0.7)
            self.next_wp       = goal_pos * t
            self.lookahead_wp  = goal_pos.copy()
            self.desired_speed = 1.0

        else:  # stage 3
            # Full planner simulation
            t = random.uniform(0.3, 0.6)
            self.next_wp       = goal_pos * t
            self.lookahead_wp  = goal_pos.copy()
            self.desired_speed = random.uniform(0.4, 1.0)

    # ──────────────────────────────────────────────────────────────────────
    # Reward (stage-aware)
    # ──────────────────────────────────────────────────────────────────────

    def _compute_reward(self, distance: float, action: int):
        done = False

        rx, ry, yaw = self._get_robot_pose()

        # ── Stage 1: pure goal reaching ───────────────────────────────────
        if self.stage == 1:
            progress     = (self.prev_distance - distance) * 10.0
            time_penalty = -0.01
            reward       = progress + time_penalty

            if distance < WAYPOINT_RADIUS:
                time_bonus = (MAX_STEPS - self.current_step) * 0.1
                reward    += 100.0 + time_bonus
                done       = True
            elif self.current_step >= MAX_STEPS:
                reward -= 10.0
                done    = True

            return reward, done

        # ── Stage 2: waypoints + jerk ─────────────────────────────────────
        if self.stage == 2:
            progress     = (self.prev_distance - distance) * 10.0
            time_penalty = -0.01
            jerk         = -0.1 if action != self.prev_action else 0.0

            h1        = self._heading_error(rx, ry, yaw, self.next_wp)
            alignment = math.cos(h1) * 0.2

            reward = progress + time_penalty + jerk + alignment

            if distance < WAYPOINT_RADIUS:
                time_bonus = (MAX_STEPS - self.current_step) * 0.08
                reward    += 80.0 + time_bonus
                rx2, ry2, _ = self._get_robot_pose()
                if math.hypot(self.lookahead_wp[0] - rx2,
                              self.lookahead_wp[1] - ry2) < WAYPOINT_RADIUS:
                    reward += 30.0
                    done    = True
            elif self.current_step >= MAX_STEPS:
                reward -= 10.0
                done    = True

            return reward, done

        # ── Stage 3: full enhancement ─────────────────────────────────────
        progress     = (self.prev_distance - distance) * 10.0
        time_penalty = -0.01
        jerk         = -0.1 if action != self.prev_action else 0.0

        h1        = self._heading_error(rx, ry, yaw, self.next_wp)
        alignment = math.cos(h1) * 0.3

        v_norm       = ACTION_KINEMATICS[action][0]
        speed_reward = (1.0 - abs(v_norm - self.desired_speed)) * 0.2

        curve_reward = 0.0
        if distance < 0.3:
            h2           = self._heading_error(rx, ry, yaw, self.lookahead_wp)
            curve_reward = math.cos(h2) * 0.2

        reward = progress + time_penalty + jerk + alignment + speed_reward + curve_reward

        if distance < WAYPOINT_RADIUS:
            time_bonus = (MAX_STEPS - self.current_step) * 0.05
            reward    += 50.0 + time_bonus
            rx2, ry2, _ = self._get_robot_pose()
            if math.hypot(self.lookahead_wp[0] - rx2,
                          self.lookahead_wp[1] - ry2) < WAYPOINT_RADIUS:
                reward += 50.0
                done    = True
        elif self.current_step >= MAX_STEPS:
            reward -= 10.0
            done    = True

        return reward, done

    # ──────────────────────────────────────────────────────────────────────
    # Internal helpers
    # ──────────────────────────────────────────────────────────────────────

    def _set_motors(self, lv: float, rv: float):
        lv = max(-MAX_SPEED, min(MAX_SPEED, lv))
        rv = max(-MAX_SPEED, min(MAX_SPEED, rv))
        self.motors[0].setVelocity(lv)
        self.motors[1].setVelocity(rv)
        self.motors[2].setVelocity(lv)
        self.motors[3].setVelocity(rv)

    def _randomize_goal(self) -> np.ndarray:
        margin = 0.25
        lo, hi = -ARENA_HALF + margin, ARENA_HALF - margin
        while True:
            gx, gy = random.uniform(lo, hi), random.uniform(lo, hi)
            if math.hypot(gx, gy) > 0.4:
                break
        self.goal_translation.setSFVec3f([gx, gy, 0.05])
        return np.array([gx, gy], dtype=np.float32)

    def _get_robot_pose(self):
        pos = self.robot_node.getField("translation").getSFVec3f()
        rot = self.robot_node.getField("rotation").getSFRotation()
        yaw = rot[3] if rot[2] > 0 else -rot[3]
        return pos[0], pos[1], yaw

    def _heading_error(self, rx, ry, yaw, target: np.ndarray) -> float:
        dx  = target[0] - rx
        dy  = target[1] - ry
        ang = math.atan2(dy, dx)
        return math.atan2(math.sin(ang - yaw), math.cos(ang - yaw))

    def _dist_to_wp(self) -> float:
        rx, ry, _ = self._get_robot_pose()
        return math.hypot(self.next_wp[0] - rx, self.next_wp[1] - ry)

    def _get_state(self) -> np.ndarray:
        rx, ry, yaw = self._get_robot_pose()

        d1 = math.hypot(self.next_wp[0] - rx,
                        self.next_wp[1] - ry) / NORM_DIST
        h1 = self._heading_error(rx, ry, yaw, self.next_wp)

        d2 = math.hypot(self.lookahead_wp[0] - rx,
                        self.lookahead_wp[1] - ry) / NORM_DIST
        h2 = self._heading_error(rx, ry, yaw, self.lookahead_wp)

        pv, po = ACTION_KINEMATICS[self.prev_action]

        return np.array([
            d1,
            math.cos(h1), math.sin(h1),
            d2,
            math.cos(h2), math.sin(h2),
            self.desired_speed,
            pv, po,
            np.clip(self.vel_norm,   -1.0, 1.0),
            np.clip(self.omega_norm, -1.0, 1.0),
        ], dtype=np.float32)
