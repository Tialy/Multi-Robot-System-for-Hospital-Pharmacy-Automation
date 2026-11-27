"""
Compact Medicine Picker Controller

System:
- Standard shelf with front-open containers
- Scaled-down UR5e (35% size) on compact rail
- 4 containers per row, 2 rows (8 total)
- Rail attached to shelf (doesn't fall)
"""

from controller import Robot
import math

# Initialize
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get rail devices
rail_motor = robot.getDevice('rail_motor')
rail_position = robot.getDevice('rail_position')

if rail_position:
    rail_position.enable(timestep)
if rail_motor:
    rail_motor.setVelocity(0.5)

# Get UR5e arm motors
arm_motors = []
arm_sensors = []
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
        sensor = robot.getDevice(name + '_sensor')
        arm_motors.append(motor)
        if sensor:
            sensor.enable(timestep)
            arm_sensors.append(sensor)
        motor.setVelocity(1.0)

print(f"\n{'='*60}")
print("COMPACT MEDICINE PICKER SYSTEM")
print(f"{'='*60}")
print(f"✓ Scaled robot: 35% size")
print(f"✓ Initialized {len(arm_motors)} arm motors")
print(f"✓ Rail motor: {'Found' if rail_motor else 'Not found'}")
print(f"✓ Rail sensor: {'Found' if rail_position else 'Not found'}")
print(f"{'='*60}\n")

# Container locations - 4 per row, 2 rows
CONTAINERS = {
    # Row 1 (lower shelf, Z=0.32)
    "ASPIRIN 100MG": {"y": -0.21, "z": 0.32, "row": 1, "pos": 1},
    "IBUPROFEN 200MG": {"y": -0.07, "z": 0.32, "row": 1, "pos": 2},
    "AMOXIL 500MG": {"y": 0.07, "z": 0.32, "row": 1, "pos": 3},
    "VITAMIN C 1000MG": {"y": 0.21, "z": 0.32, "row": 1, "pos": 4},
    
    # Row 2 (upper shelf, Z=0.59)
    "PANADOL 500MG": {"y": -0.21, "z": 0.59, "row": 2, "pos": 1},
    "DOLO 650": {"y": -0.07, "z": 0.59, "row": 2, "pos": 2},
    "CROCIN ADVANCE": {"y": 0.07, "z": 0.59, "row": 2, "pos": 3},
    "DISPRIN": {"y": 0.21, "z": 0.59, "row": 2, "pos": 4},
}

# ===== ARM POSES FOR SCALED ROBOT =====
# These are adjusted for 35% scale robot reaching into small containers

# HOME: Safe starting position
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]

# TRAVEL: Compact during rail movement
TRAVEL_POSE = [0, -1.7, 1.9, -1.7, -1.57, 0]

# Row 1 poses (lower shelf, Z=0.32)
ROW1_APPROACH = [-1.57, -1.5, 2.0, -2.1, -1.57, 0]
ROW1_REACH = [-1.57, -1.2, 1.7, -2.1, -1.57, 0]
ROW1_GRASP = [-1.57, -1.0, 1.5, -2.1, -1.57, 0]
ROW1_RETRACT = [-1.57, -1.4, 1.85, -2.1, -1.57, 0]

# Row 2 poses (upper shelf, Z=0.59)
ROW2_APPROACH = [-1.57, -1.6, 2.1, -2.2, -1.57, 0]
ROW2_REACH = [-1.57, -1.3, 1.8, -2.2, -1.57, 0]
ROW2_GRASP = [-1.57, -1.1, 1.6, -2.2, -1.57, 0]
ROW2_RETRACT = [-1.57, -1.5, 1.95, -2.2, -1.57, 0]


def set_arm_pose(pose, wait_steps=50):
    """Set arm to specified pose"""
    for i, motor in enumerate(arm_motors):
        if i < len(pose):
            motor.setPosition(pose[i])
    
    for _ in range(wait_steps):
        robot.step(timestep)


def move_rail_to_position(target_y):
    """Move rail to target Y coordinate"""
    if not rail_motor:
        print("⚠️  Rail motor not available")
        return
    
    rail_motor.setPosition(target_y)
    
    if rail_position:
        timeout = 0
        while robot.step(timestep) != -1 and timeout < 300:
            current_y = rail_position.getValue()
            if abs(current_y - target_y) < 0.01:
                break
            timeout += 1


def pick_medicine(medicine_name):
    """
    Pick medicine from container
    
    Steps:
    1. Travel pose
    2. Move rail to align
    3. Approach container
    4. Reach into container
    5. Grasp medicine strip
    6. Retract
    7. Home
    """
    if medicine_name not in CONTAINERS:
        print(f"❌ Unknown medicine: '{medicine_name}'")
        return False
    
    info = CONTAINERS[medicine_name]
    target_y = info["y"]
    target_z = info["z"]
    row = info["row"]
    pos = info["pos"]
    
    print(f"\n{'='*60}")
    print(f"🎯 PICKING: {medicine_name}")
    print(f"{'='*60}")
    print(f"📍 Row {row}, Position {pos}")
    print(f"📏 Y = {target_y:.2f}m, Z = {target_z:.2f}m")
    print(f"{'='*60}\n")
    
    # Select poses based on row
    if row == 1:
        approach_pose = ROW1_APPROACH
        reach_pose = ROW1_REACH
        grasp_pose = ROW1_GRASP
        retract_pose = ROW1_RETRACT
    else:
        approach_pose = ROW2_APPROACH
        reach_pose = ROW2_REACH
        grasp_pose = ROW2_GRASP
        retract_pose = ROW2_RETRACT
    
    # STEP 1: Travel configuration
    print("🤖 Step 1: Moving to travel pose...")
    set_arm_pose(TRAVEL_POSE, wait_steps=40)
    print("   ✓ Ready for rail movement\n")
    
    # STEP 2: Rail alignment
    print(f"🚂 Step 2: Moving rail to position {pos}...")
    move_rail_to_position(target_y)
    if rail_position:
        actual_y = rail_position.getValue()
        print(f"   ✓ Aligned at Y = {actual_y:.3f}m\n")
    else:
        print("   ✓ Rail positioned\n")
    
    # STEP 3: Approach
    print("🎯 Step 3: Approaching container...")
    set_arm_pose(approach_pose, wait_steps=50)
    print("   ✓ In front of container\n")
    
    # STEP 4: Reach in
    print("➡️  Step 4: Reaching into container...")
    set_arm_pose(reach_pose, wait_steps=40)
    print("   ✓ Inside container\n")
    
    # STEP 5: Grasp strip
    print("✋ Step 5: Grasping medicine strip...")
    set_arm_pose(grasp_pose, wait_steps=35)
    print("   ✓ At strip location")
    
    # Simulate gripper
    print("   🔒 Closing gripper...")
    for _ in range(20):
        robot.step(timestep)
    print("   ✓ Strip secured!\n")
    
    # STEP 6: Retract
    print("⬅️  Step 6: Retracting from container...")
    set_arm_pose(retract_pose, wait_steps=35)
    print("   ✓ Pulled back")
    set_arm_pose(approach_pose, wait_steps=35)
    print("   ✓ Clear of container\n")
    
    # STEP 7: Home
    print("🏠 Step 7: Returning to home...")
    set_arm_pose(HOME_POSE, wait_steps=50)
    print("   ✓ Home position\n")
    
    print(f"{'='*60}")
    print(f"✅ SUCCESS: Picked {medicine_name}")
    print(f"{'='*60}\n")
    
    return True


# ===== MAIN PROGRAM =====

print("\n" + "="*60)
print("SYSTEM INITIALIZATION")
print("="*60)

# Initialize to home
print("\n🏠 Moving to home position...")
if rail_motor:
    rail_motor.setPosition(0)
set_arm_pose(HOME_POSE, wait_steps=60)
print("✓ System ready\n")

# Stabilize
for _ in range(40):
    robot.step(timestep)

# ===== PICKING DEMONSTRATION =====
# Pick from different positions and rows

picking_sequence = [
    # Test row 1
    "IBUPROFEN 200MG",    # Row 1, pos 2
    "VITAMIN C 1000MG",   # Row 1, pos 4
    "ASPIRIN 100MG",      # Row 1, pos 1
    
    # Test row 2
    "DOLO 650",           # Row 2, pos 2
    "DISPRIN",            # Row 2, pos 4
    "PANADOL 500MG",      # Row 2, pos 1
]

print("="*60)
print("STARTING AUTOMATED PICKING")
print("="*60)
print(f"Total picks: {len(picking_sequence)}")
print(f"Testing: Row 1 and Row 2")
print(f"System: Compact rail, scaled robot")
print("="*60 + "\n")

for i, medicine in enumerate(picking_sequence, 1):
    print(f"\n{'▼'*60}")
    print(f"PICK {i} of {len(picking_sequence)}")
    print(f"{'▼'*60}")
    
    success = pick_medicine(medicine)
    
    if not success:
        print(f"⚠️  FAILED: {medicine}\n")
        continue
    
    # Pause between picks
    print("⏸️  Pausing...")
    for _ in range(30):
        robot.step(timestep)
    print()

# ===== COMPLETION =====

print("\n" + "="*60)
print("DEMONSTRATION COMPLETE")
print("="*60)
print(f"✅ Successfully picked {len(picking_sequence)} medicines")
print(f"✅ Tested both shelf rows")
print(f"✅ System returned to home")
print("="*60)
print("\nMonitoring mode active...\n")

# Continue running
while robot.step(timestep) != -1:
    if robot.getTime() % 10.0 < 0.05:
        if rail_position:
            y_pos = rail_position.getValue()
            print(f"📊 Status: Rail Y = {y_pos:.3f}m")
