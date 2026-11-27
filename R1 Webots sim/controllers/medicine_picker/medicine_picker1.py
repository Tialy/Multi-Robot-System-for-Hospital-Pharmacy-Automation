"""
Simple Medicine Picker - Sequential Loop
Just moves along rail and picks medicines in order
"""

from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get rail motor
rail_motor = robot.getDevice('rail_motor')
rail_position = robot.getDevice('rail_position')

if rail_position:
    rail_position.enable(timestep)
if rail_motor:
    rail_motor.setVelocity(0.5)

# Get arm motors
arm_motors = []
motor_names = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

for name in motor_names:
    motor = robot.getDevice(name)
    if motor:
        arm_motors.append(motor)
        motor.setVelocity(0.8)

print("Simple Medicine Picker Started")
print(f"Found {len(arm_motors)} arm motors\n")

# HARDCODED POSITIONS (Y coordinates along rail)
POSITIONS = [
    -1.17,   # Position 1 (far left)
    -0.6,    # Position 2
    0.0,     # Position 3 (center)
    0.6,     # Position 4
    1.17,    # Position 5 (far right)
]

# SIMPLE ARM POSES (no weird rotations)
# [base, shoulder, elbow, wrist1, wrist2, wrist3]

HOME = [0, -1.57, 1.57, -1.57, -1.57, 0]       # Safe home position
REACH_FORWARD = [0, -1.0, 1.3, -1.9, -1.57, 0]  # Reach toward rack
PICK = [0, -0.8, 1.1, -1.9, -1.57, 0]          # Into bin to pick
RETRACT = [0, -1.2, 1.5, -1.9, -1.57, 0]       # Pull back


def set_pose(pose, wait=60):
    """Set arm to pose and wait"""
    for i, motor in enumerate(arm_motors):
        if i < len(pose):
            motor.setPosition(pose[i])
    for _ in range(wait):
        robot.step(timestep)


def move_rail(target_y, wait=100):
    """Move rail to position"""
    if rail_motor:
        rail_motor.setPosition(target_y)
    for _ in range(wait):
        robot.step(timestep)


def pick_at_current_position(pos_num):
    """Simple pick sequence"""
    print(f"  → Reaching forward...")
    set_pose(REACH_FORWARD, wait=50)
    
    print(f"  → Moving to pick position...")
    set_pose(PICK, wait=40)
    
    print(f"  → Picking (gripper close)...")
    for _ in range(20):
        robot.step(timestep)
    
    print(f"  → Retracting...")
    set_pose(RETRACT, wait=40)
    
    print(f"  → Returning to home...")
    set_pose(HOME, wait=50)
    
    print(f"  ✓ Picked from position {pos_num}\n")


# ===== INITIALIZE =====
print("Initializing...")
set_pose(HOME, wait=80)
move_rail(0, wait=50)
print("Ready!\n")

# ===== MAIN LOOP =====
loop_count = 0

while robot.step(timestep) != -1:
    loop_count += 1
    print(f"{'='*50}")
    print(f"CYCLE {loop_count}")
    print(f"{'='*50}\n")
    
    # Go through all positions sequentially
    for i, y_pos in enumerate(POSITIONS, 1):
        print(f"Position {i}/5: Moving to Y={y_pos:.2f}m")
        move_rail(y_pos, wait=120)
        
        print(f"Picking medicine at position {i}...")
        pick_at_current_position(i)
        
        # Short pause
        for _ in range(30):
            robot.step(timestep)
    
    print(f"{'='*50}")
    print(f"Cycle {loop_count} complete!")
    print(f"Returning to start...\n")
    
    # Return to first position for next cycle
    move_rail(POSITIONS[0], wait=120)
    
    # Longer pause between cycles
    for _ in range(100):
        robot.step(timestep)
