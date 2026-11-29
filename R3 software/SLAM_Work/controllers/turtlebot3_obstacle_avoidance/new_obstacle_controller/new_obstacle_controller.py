"""turtlebot3_obstacle_avoidance — simple+robust controller."""
from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

left_motor  = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

lidar = robot.getDevice('LDS-01')
lidar.enable(timestep)

# === Parameters ===
FORWARD_SPEED    = 2.5
TURN_SPEED       = 2.5
TURN_THRESHOLD   = 0.80   # start turning
CLEAR_THRESHOLD  = 1.10   # stop turning (hysteresis gap)
DIAG_THRESHOLD   = 0.60   # diagonal early warning
DANGER_DIST      = 0.30   # emergency reverse
REVERSE_STEPS    = 30     # how long to reverse
MAX_STUCK        = 50     # steps spinning before forced escape
LIDAR_MAX        = 3.5

# === State ===
turning         = False
turn_direction  = 1       # 1 = left, -1 = right
stuck_counter   = 0
reversing       = False
reverse_counter = 0
recovery_count  = 0       # tracks escapes to alternate strategy

def clean(vals):
    return [x if not math.isinf(x) and not math.isnan(x) else LIDAR_MAX for x in vals]

def zone_min(ranges, center_frac, half_width=20):
    n   = len(ranges)
    c   = int(n * center_frac)
    sl  = clean(ranges[max(0, c - half_width): c + half_width])
    return min(sl)

def zone_avg(ranges, center_frac, half_width=20):
    n   = len(ranges)
    c   = int(n * center_frac)
    sl  = clean(ranges[max(0, c - half_width): c + half_width])
    return sum(sl) / len(sl)

def find_best_gap_dir(ranges):
    """Scan full 360 in sectors, return direction of widest open gap."""
    n       = len(ranges)
    cleaned = clean(ranges)
    win     = 20
    best    = -1.0
    best_i  = n // 2
    for i in range(0, n - win, win // 2):
        avg = sum(cleaned[i: i + win]) / win
        if avg > best:
            best   = avg
            best_i = i + win // 2
    # Convert index to turn direction relative to front (n//2)
    offset = best_i - n // 2
    # Wrap: if offset > n//2, it's closer going the other way
    if offset > n // 2:
        offset -= n
    elif offset < -n // 2:
        offset += n
    return 1 if offset >= 0 else -1   # 1=left, -1=right

# === Main Loop ===
while robot.step(timestep) != -1:
    ranges = lidar.getRangeImage()

    front      = zone_min(ranges, 0.500)
    front_left = zone_min(ranges, 0.625)
    front_right= zone_min(ranges, 0.375)
    left       = zone_avg(ranges, 0.750)
    right      = zone_avg(ranges, 0.250)

    print(f"[{'REV' if reversing else 'TURN' if turning else 'FWD'}] "
          f"F:{front:.2f} FL:{front_left:.2f} FR:{front_right:.2f} "
          f"L:{left:.2f} R:{right:.2f} SC:{stuck_counter}")

    # =========================================================
    # REVERSING phase — just count down, no decisions
    # =========================================================
    if reversing:
        reverse_counter -= 1
        # Steer toward open side while reversing
        open_side = 1 if left > right else -1
        base  = -FORWARD_SPEED * 0.6
        steer = 0.35
        if open_side == 1:
            left_motor.setVelocity(base * (1 - steer))
            right_motor.setVelocity(base * (1 + steer))
        else:
            left_motor.setVelocity(base * (1 + steer))
            right_motor.setVelocity(base * (1 - steer))

        if reverse_counter <= 0:
            reversing      = False
            turning        = True
            turn_direction = find_best_gap_dir(ranges)
            stuck_counter  = 0
        continue

    # =========================================================
    # DECISION LOGIC  (your original structure, extended)
    # =========================================================

    # --- Emergency reverse ---
    if front < DANGER_DIST:
        reversing       = True
        reverse_counter = REVERSE_STEPS
        turning         = False
        stuck_counter   = 0
        recovery_count += 1

    # --- Start turning ---
    elif not turning and (
        front < TURN_THRESHOLD or
        front_left < DIAG_THRESHOLD or
        front_right < DIAG_THRESHOLD
    ):
        turning = True
        stuck_counter = 0
        # Pick direction: away from the closer diagonal obstacle first
        if front_left < DIAG_THRESHOLD and front_right >= DIAG_THRESHOLD:
            turn_direction = -1   # obstacle on left → turn right
        elif front_right < DIAG_THRESHOLD and front_left >= DIAG_THRESHOLD:
            turn_direction = 1    # obstacle on right → turn left
        else:
            turn_direction = 1 if left > right else -1

    # --- Stop turning when clear ---
    elif turning and front > CLEAR_THRESHOLD and \
         front_left > DIAG_THRESHOLD and front_right > DIAG_THRESHOLD:
        turning       = False
        stuck_counter = 0
        recovery_count = 0

    # --- Stuck detection ---
    if turning:
        stuck_counter += 1
        if stuck_counter > MAX_STUCK:
            stuck_counter  = 0
            recovery_count += 1
            if recovery_count % 3 == 0:
                # Every 3rd stuck: full gap scan to break resonance
                turn_direction = find_best_gap_dir(ranges)
            else:
                # Alternate direction + reverse
                turn_direction  = -turn_direction
                reversing       = True
                reverse_counter = REVERSE_STEPS + (recovery_count % 2) * 10
                turning         = False

    # =========================================================
    # EXECUTE MOTION
    # =========================================================
    if turning:
        left_motor.setVelocity( TURN_SPEED * (-turn_direction))
        right_motor.setVelocity(TURN_SPEED *   turn_direction)
    else:
        # Proportional slow-down as we approach obstacle
        speed = FORWARD_SPEED * min(1.0, max(0.4, front / 1.2))
        left_motor.setVelocity(speed)
        right_motor.setVelocity(speed)