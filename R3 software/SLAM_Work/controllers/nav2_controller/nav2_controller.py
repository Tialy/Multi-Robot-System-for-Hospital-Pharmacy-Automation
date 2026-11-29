"""nav2_controller controller."""

from controller import Robot, Motor, Lidar
import numpy as np
import math
import heapq

# -----------------------------
# INIT ROBOT
# -----------------------------
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# -----------------------------
# DEVICES
# -----------------------------
lidar = robot.getDevice("LDS-01")  # TurtleBot3 LiDAR
lidar.enable(timestep)
lidar.enablePointCloud()

left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# -----------------------------
# MAP SETTINGS
# -----------------------------
MAP_SIZE = 200
slam_map = -1 * np.ones((MAP_SIZE, MAP_SIZE))

# Robot pose (approx)
x, y, theta = 100.0, 100.0, 0.0

goal = (150, 150)

# -----------------------------
# HELPER FUNCTIONS
# -----------------------------

def lidar_to_points():
    ranges = lidar.getRangeImage()
    fov = lidar.getFov()
    num = len(ranges)

    points = []
    free = []

    for i, r in enumerate(ranges):
        angle = -fov/2 + (i/num)*fov + theta

        for dist in np.linspace(0, min(r, 5.0), 10):
            xi = int(x + dist * math.cos(angle))
            yi = int(y + dist * math.sin(angle))

            if 0 <= xi < MAP_SIZE and 0 <= yi < MAP_SIZE:
                free.append((xi, yi))

        if r < 5.0:
            xi = int(x + r * math.cos(angle))
            yi = int(y + r * math.sin(angle))

            if 0 <= xi < MAP_SIZE and 0 <= yi < MAP_SIZE:
                points.append((xi, yi))

    return points, free


def update_map(hits, free):
    for fx, fy in free:
        if slam_map[fx, fy] == -1:
            slam_map[fx, fy] = 0

    for hx, hy in hits:
        slam_map[hx, hy] = 1


def heuristic(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])


def astar(start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))
    came_from = {}
    cost = {start: 0}

    directions = [(1,0),(-1,0),(0,1),(0,-1)]

    while open_list:
        _, current = heapq.heappop(open_list)

        if current == goal:
            break

        for dx, dy in directions:
            nxt = (current[0]+dx, current[1]+dy)

            if 0 <= nxt[0] < MAP_SIZE and 0 <= nxt[1] < MAP_SIZE:
                if slam_map[nxt] == 1:
                    continue

                new_cost = cost[current] + 1
                if nxt not in cost or new_cost < cost[nxt]:
                    cost[nxt] = new_cost
                    priority = new_cost + heuristic(goal, nxt)
                    heapq.heappush(open_list, (priority, nxt))
                    came_from[nxt] = current

    path = []
    cur = goal
    while cur in came_from:
        path.append(cur)
        cur = came_from[cur]

    path.reverse()
    return path


def compute_cmd_vel(target):
    global x, y, theta

    tx, ty = target
    angle_to_target = math.atan2(ty - y, tx - x)

    angle_error = angle_to_target - theta
    angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

    linear = 2.0
    angular = 5.0 * angle_error

    return linear, angular


def avoid_obstacles(hits, linear, angular):
    for hx, hy in hits:
        dist = math.hypot(hx - x, hy - y)
        if dist < 5:
            return 0.0, 2.0
    return linear, angular


def cmd_to_wheels(linear, angular):
    # Differential drive
    wheel_base = 0.16

    left = linear - angular * wheel_base / 2
    right = linear + angular * wheel_base / 2

    return left, right


def update_pose(linear, angular):
    global x, y, theta
    dt = timestep / 1000.0

    theta += angular * dt
    x += linear * math.cos(theta) * dt
    y += linear * math.sin(theta) * dt


# -----------------------------
# MAIN LOOP
# -----------------------------
path = []

while robot.step(timestep) != -1:

    # 1. LIDAR
    hits, free = lidar_to_points()

    # 2. SLAM
    update_map(hits, free)

    # 3. PLAN
    if len(path) == 0:
        start = (int(x), int(y))
        path = astar(start, goal)

    if not path:
        print("No path found")
        continue

    target = path[0]

    if math.hypot(target[0]-x, target[1]-y) < 2:
        path.pop(0)
        continue

    # 4. CONTROL
    linear, angular = compute_cmd_vel(target)

    # 5. AVOIDANCE
    linear, angular = avoid_obstacles(hits, linear, angular)

    # 6. CONVERT TO MOTORS
    left_speed, right_speed = cmd_to_wheels(linear, angular)

    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    # 7. UPDATE POSE (approx)
    update_pose(linear, angular)