"""
UR5e Rail Medicine Picker - Stable Version
- Smooth rail movement (uses sensor feedback)
- Smooth arm transitions
- No blind delays
"""

from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# =========================
# DEVICE SETUP
# =========================

rail_motor = robot.getDevice('rail_motor')
rail_sensor = robot.getDevice('rail_position')
rail_sensor.enable(timestep)

rail_motor.setVelocity(0.6)

motor_names = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

motors = []
for name in motor_names:
    m = robot.getDevice(name)
    m.setVelocity(1.0)
    motors.append(m)

print("✓ All devices initialized\n")

# =========================
# POSES
# =========================

HOME = [0, -1.57, 1.57, -1.57, -1.57, 0]
REACH = [0, -1.0, 1.3, -1.9, -1.57, 0]
PICK = [0, -0.8, 1.1, -1.9, -1.57, 0]
RETRACT = [0, -1.2, 1.5, -1.9, -1.57, 0]

POSITIONS = [-1.17, -0.6, 0.0, 0.6, 1.17]

# =========================
# CORE FUNCTIONS
# =========================

def wait_until(condition_fn):
    while robot.step(timestep) != -1:
        if condition_fn():
            break


def move_rail(target):
    print(f"→ Moving rail to {target:.2f}")
    rail_motor.setPosition(target)

    def reached():
        return abs(rail_sensor.getValue() - target) < 0.01

    wait_until(reached)


def move_arm(target_pose):
    for i in range(6):
        motors[i].setPosition(target_pose[i])

    def reached():
        ok = True
        for i in range(6):
            if abs(motors[i].getTargetPosition() - motors[i].getPositionSensor().getValue()) > 0.02:
                ok = False
        return ok

    wait_until(reached)


def pick_sequence(index):
    print(f"  [Position {index}] Picking...")

    move_arm(REACH)
    move_arm(PICK)

    print("  → Gripper close (placeholder)")
    for _ in range(20):
        robot.step(timestep)

    move_arm(RETRACT)
    move_arm(HOME)

    print(f"  ✓ Done picking at {index}\n")


# =========================
# INITIALIZATION
# =========================

print("Initializing system...\n")
move_arm(HOME)
move_rail(0)

print("🚀 System Ready\n")

# =========================
# MAIN LOOP
# =========================

cycle = 0

while robot.step(timestep) != -1:
    cycle += 1
    print(f"\n{'='*50}")
    print(f"CYCLE {cycle}")
    print(f"{'='*50}\n")

    for i, pos in enumerate(POSITIONS, 1):
        move_rail(pos)
        pick_sequence(i)

    print("Returning to start...\n")
    move_rail(POSITIONS[0])
