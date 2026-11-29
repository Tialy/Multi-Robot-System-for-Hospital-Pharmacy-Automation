"""turtlebot3_stable_obstacle_avoidance controller."""

from controller import Robot

# Create robot
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# === Devices ===

# Motors
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')

left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# LiDAR
lidar = robot.getDevice('LDS-01')
lidar.enable(timestep)

# === Parameters ===
FORWARD_SPEED = 5.0
TURN_SPEED = 4.5

TURN_THRESHOLD = 0.8     # start turning
CLEAR_THRESHOLD = 1.0    # stop turning

# === State Memory ===
turning = False
turn_direction = 1   # 1 = left, -1 = right

# === Helper Function ===
def clean(vals):
    # Replace inf with large number (stable behavior)
    return [x if x != float('inf') else 3.5 for x in vals]

# === Main Loop ===
while robot.step(timestep) != -1:

    # Read LiDAR
    ranges = lidar.getRangeImage()
    n = len(ranges)

    # Multi-ray sensing
    front_vals = ranges[n//2 - 20 : n//2 + 20]
    left_vals  = ranges[3*n//4 - 20 : 3*n//4 + 20]
    right_vals = ranges[n//4 - 20 : n//4 + 20]

    # Clean values (handle inf)
    front_vals = clean(front_vals)
    left_vals  = clean(left_vals)
    right_vals = clean(right_vals)

    # Get closest obstacle
    front = min(front_vals)
    left  = min(left_vals)
    right = min(right_vals)

    print(f"Front: {front:.2f}, Left: {left:.2f}, Right: {right:.2f}")

    # === DECISION LOGIC ===

    # Start turning if obstacle detected
    if not turning and front < TURN_THRESHOLD:
        turning = True
        turn_direction = 1 if left > right else -1

    # Stop turning only when clearly safe
    if turning and front > CLEAR_THRESHOLD:
        turning = False

    # === EXECUTE MOTION ===

    if turning:
        if turn_direction == 1:
            # turn left
            left_motor.setVelocity(-TURN_SPEED)
            right_motor.setVelocity(TURN_SPEED)
        else:
            # turn right
            left_motor.setVelocity(TURN_SPEED)
            right_motor.setVelocity(-TURN_SPEED)
    else:
        # move forward
        left_motor.setVelocity(FORWARD_SPEED)
        right_motor.setVelocity(FORWARD_SPEED)