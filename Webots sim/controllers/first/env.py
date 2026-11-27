from controller import Supervisor
import numpy as np
import math
import random


class WebotsNavEnv:
    """
    Navigation environment for TurtleBot3 Burger in Webots.
    Goal: reach a randomized target position as fast and accurately as possible.

    State  : [distance_norm, cos(angle), sin(angle)]  (3-dim)
    Actions: 0=forward, 1=turn_left, 2=turn_right      (3 discrete)
    """

    MAX_SPEED   = 6.28   # rad/s  (TurtleBot3 Burger hardware limit)
    GOAL_RADIUS = 0.07   # metres — "goal reached" threshold
    MAX_STEPS   = 300

    def __init__(self):
        self.robot    = Supervisor()
        self.timestep = int(self.robot.getBasicTimeStep())

        self.robot_node = self.robot.getSelf()

        # ── Motors ────────────────────────────────────────────────────────
        self.left_motor  = self.robot.getDevice("left wheel motor")
        self.right_motor = self.robot.getDevice("right wheel motor")

        self.left_motor.setPosition(float('inf'))
        self.right_motor.setPosition(float('inf'))

        self.left_motor.setVelocity(0.0)
        self.right_motor.setVelocity(0.0)

        # ── Goal node ─────────────────────────────────────────────────────
        self.goal = self.robot.getFromDef("GOAL")
        assert self.goal is not None, "DEF GOAL not found in the world file"
        self.goal_translation = self.goal.getField("translation")

        # ── Episode state ─────────────────────────────────────────────────
        self.current_step = 0
        self.prev_distance = None

    # ──────────────────────────────────────────────────────────────────────
    # Public API
    # ──────────────────────────────────────────────────────────────────────

    def reset(self):
        """Reset simulation and return the initial observation."""
        self.robot.simulationResetPhysics()

        # Place robot at origin facing +X
        self.robot_node.getField("translation").setSFVec3f([0.0, 0.0, 0.0])
        self.robot_node.getField("rotation").setSFRotation([0, 0, 1, 0])

        self._set_motors(0.0, 0.0)

        self.current_step = 0
        self._randomize_goal()

        # Step once so Webots physics is consistent before we read state
        self.robot.step(self.timestep)

        state = self._get_state()
        self.prev_distance = state[0] * 1.5   # un-normalise for reward calc
        return state

    def step(self, action):
        """
        Apply action, advance simulation, return (state, reward, done).

        Actions
        -------
        0 – forward          lv = MAX,   rv = MAX
        1 – turn left        lv = -MAX,  rv = +MAX   (spin in place)
        2 – turn right       lv = +MAX,  rv = -MAX
        """
        self.current_step += 1

        lv, rv = self._action_to_speeds(action)
        self._set_motors(lv, rv)
        self.robot.step(self.timestep)

        state    = self._get_state()
        distance = state[0] * 1.5   # un-normalise

        reward, done = self._compute_reward(distance, action)

        self.prev_distance = distance
        return state, reward, done

    def stop(self):
        """Bring motors to zero (call at episode end or on exit)."""
        self._set_motors(0.0, 0.0)
        self.robot.step(self.timestep)

    # ──────────────────────────────────────────────────────────────────────
    # Internal helpers
    # ──────────────────────────────────────────────────────────────────────

    def _action_to_speeds(self, action):
        MAX = self.MAX_SPEED
        if action == 0:                     # go forward
            return MAX, MAX
        elif action == 1:                   # turn left (counter-clockwise)
            return -MAX * 0.5, MAX * 0.5
        else:                               # turn right (clockwise)
            return MAX * 0.5, -MAX * 0.5

    def _set_motors(self, lv, rv):
        """Clamp and apply wheel velocities (no smoothing — cleaner for RL)."""
        lv = max(-self.MAX_SPEED, min(self.MAX_SPEED, lv))
        rv = max(-self.MAX_SPEED, min(self.MAX_SPEED, rv))
        self.left_motor.setVelocity(lv)
        self.right_motor.setVelocity(rv)

    def _randomize_goal(self):
        """
        Place goal uniformly inside the arena, at least 0.3 m from the robot.
        Arena: RectangleArena 2×2 m → X,Y in [-1, 1].
        """
        half   = 1.0
        margin = 0.25   # keep goal away from walls

        lo, hi = -half + margin, half - margin

        while True:
            gx = random.uniform(lo, hi)
            gy = random.uniform(lo, hi)
            if math.hypot(gx, gy) > 0.3:
                break

        self.goal_translation.setSFVec3f([gx, gy, 0.05])

    def _get_state(self):
        """
        Return 3-element state vector:
            [distance_norm, cos(heading_error), sin(heading_error)]

        Using cos/sin instead of raw angle avoids the -π/+π discontinuity
        that confuses neural networks.

        Heading error = angle to goal  minus  current robot yaw.
        Robot rotation is stored as axis-angle [ax, ay, az, θ]; we use the
        signed angle only when the rotation axis is (approximately) +Z.
        A negative Z-axis means the angle is negated (Webots convention).
        """
        pos = self.robot_node.getField("translation").getSFVec3f()
        rot = self.robot_node.getField("rotation").getSFRotation()
        gx, gy, _ = self.goal_translation.getSFVec3f()

        dx = gx - pos[0]
        dy = gy - pos[1]

        distance = math.hypot(dx, dy)

        # Correct yaw from axis-angle
        yaw = rot[3] if rot[2] > 0 else -rot[3]

        angle_to_goal  = math.atan2(dy, dx)
        heading_error  = angle_to_goal - yaw
        heading_error  = math.atan2(math.sin(heading_error),
                                    math.cos(heading_error))   # wrap to [-π, π]

        # Normalise
        distance_norm = distance / 1.5    # arena diagonal ~1.41 m

        return np.array([distance_norm,
                         math.cos(heading_error),
                         math.sin(heading_error)],
                        dtype=np.float32)

    def _compute_reward(self, distance, action):
        """
        Dense reward designed for fast, accurate goal-reaching.

        Components
        ----------
        progress   : reward approaching the goal (dominant signal)
        time_penalty: tiny per-step cost to encourage speed
        goal_bonus : large bonus for reaching goal
        timeout    : small penalty if time runs out
        """
        done = False

        # Progress reward (un-normalised metres)
        progress = (self.prev_distance - distance) * 10.0

        # Small time penalty to incentivise speed
        time_penalty = -0.01

        reward = progress + time_penalty

        # Goal reached
        if distance < self.GOAL_RADIUS:
            # Bonus scales with remaining steps → faster = better
            time_bonus = (self.MAX_STEPS - self.current_step) * 0.1
            reward += 100.0 + time_bonus
            done = True

        # Episode timeout
        elif self.current_step >= self.MAX_STEPS:
            reward -= 10.0   # mild penalty for not finishing
            done = True

        return reward, done
