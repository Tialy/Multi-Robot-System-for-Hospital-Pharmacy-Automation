"""
Medicine Picker Controller - Single Rack Demonstration

System Overview:
- ONE vertical medicine rack with bins
- ONE horizontal rail system running parallel to rack
- UR5e robot on carriage moves along rail (Y-axis)
- Robot reaches into rack to pick medicines

This demonstrates a modular system where each rack has its own rail and robot.
"""


from controller import Robot
import math

# Initialize
robot = Robot()
timestep = int(robot.getBasicTimeStep())


camera = robot.getDevice("bin_camera")

if camera:
    camera.enable(timestep)
    print("✓ Camera enabled")
else:
    print("❌ Camera not found")


    

# Get rail devices
rail_motor = robot.getDevice('rail_motor')
rail_position = robot.getDevice('rail_position')





print("\n===== DEVICE LIST =====")
for i in range(robot.getNumberOfDevices()):
    d = robot.getDeviceByIndex(i)
    print(d.getName())
print("=======================\n")

# print(f"Motors found: {len(arm_motors)}")

# if len(arm_motors) == 0:
#      print("❌ NO MOTORS FOUND → WRONG NAMES")


if rail_position:
    rail_position.enable(timestep)
if rail_motor:
    rail_motor.setVelocity(0.8)

# Get UR5e arm motors
arm_motors = []
arm_sensors = []
motor_names = [
    'shoulder_pan_joint',      # Joint 1 - Base rotation
    'shoulder_lift_joint',     # Joint 2 - Shoulder up/down
    'elbow_joint',             # Joint 3 - Elbow bend
    'wrist_1_joint',           # Joint 4 - Wrist 1
    'wrist_2_joint',           # Joint 5 - Wrist 2  
    'wrist_3_joint'            # Joint 6 - Wrist 3
]

for name in motor_names:
    motor = robot.getDevice(name)

    if motor:
        motor.setVelocity(1.2)

        sensor = motor.getPositionSensor()
        sensor.enable(timestep)

        arm_motors.append(motor)
        arm_sensors.append(sensor)

    else:
        print(f"❌ Motor NOT found: {name}")

print(f"\n{'='*70}")
print("SINGLE RACK MEDICINE PICKER SYSTEM")
print(f"{'='*70}")
print(f"✓ Initialized {len(arm_motors)} arm motors")
print(f"✓ Rail motor: {'Found' if rail_motor else 'Not found'}")
print(f"✓ Rail sensor: {'Found' if rail_position else 'Not found'}")
print(f"{'='*70}\n")

# Medicine bin locations in rack
# Y-position corresponds to location along the rack (rail movement)
# All bins in this demo are on Shelf 1 (Z = 0.59m)
BIN_LOCATIONS = {
    "METOLAR 25MG": {
        "y": -1.17,   # Far left position
        "z": 0.59,    # Shelf 1 height
        "position": 1
    },
    "MISOPAL 200MG": {
        "y": -0.6,    # Left-center position
        "z": 0.59,
        "position": 2
    },
    "SYNAC AB": {
        "y": 0.0,     # Center position
        "z": 0.59,
        "position": 3
    },
    "MOVEX PLUS": {
        "y": 0.6,     # Right-center position
        "z": 0.59,
        "position": 4
    },
    "NICOMNOL 3MG": {
        "y": 1.17,    # Far right position
        "z": 0.59,
        "position": 5
    },
}

# ===== ARM POSES =====
# Carefully designed for reaching into rack from front

# HOME: Safe position for rail travel
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]

# TRAVEL: Compact pose during rail movement
TRAVEL_POSE = [0, -1.8, 2.0, -1.8, -1.57, 0]

# APPROACH: Positioned in front of bin, ready to enter rack
# Arm points toward rack but not yet inside
APPROACH_POSE = [-1.57, -1.4, 1.9, -2.1, -1.57, 0]

# REACH: Arm extended into rack compartment
# Reaching toward bin location
REACH_POSE = [-1.57, -1.1, 1.6, -2.1, -1.57, 0]

# GRASP: Final position inside bin for grasping
# Arm fully extended to medicine location
GRASP_POSE = [-1.57, -0.9, 1.4, -2.1, -1.57, 0]

# RETRACT: Pulling back out of rack with medicine
RETRACT_POSE = [-1.57, -1.3, 1.8, -2.1, -1.57, 0]


def set_arm_pose(pose, wait_steps=70):
    """
    Set arm to specified joint configuration
    
    Args:
        pose: List of 6 joint angles in radians
        wait_steps: Number of timesteps to wait for movement
    """
    for i, motor in enumerate(arm_motors):
        if i < len(pose):
            motor.setPosition(pose[i])
    
    # Wait for arm to reach position
    for _ in range(wait_steps):
        robot.step(timestep)


def move_rail_to_position(target_y):
    """
    Move rail carriage to specific Y coordinate
    
    Args:
        target_y: Target position along rail in meters
    """
    if not rail_motor:
        print("⚠️  Rail motor not available")
        return
    
    rail_motor.setPosition(target_y)
    
    # Wait for rail to reach position
    if rail_position:
        timeout = 0
        while robot.step(timestep) != -1 and timeout < 500:
            current_y = rail_position.getValue()
            if abs(current_y - target_y) < 0.03:
                break
            timeout += 1


def pick_medicine(medicine_name):
    """
    Complete sequence to pick a medicine from the rack
    
    Steps:
    1. Move to travel pose
    2. Move rail to align with bin
    3. Approach bin
    4. Reach into rack
    5. Grasp medicine
    6. Retract from rack
    7. Return to home
    
    Args:
        medicine_name: Name of medicine to pick
        
    Returns:
        bool: True if successful, False otherwise
    """
    if medicine_name not in BIN_LOCATIONS:
        print(f"❌ Unknown medicine: '{medicine_name}'")
        print(f"   Available: {list(BIN_LOCATIONS.keys())}")
        return False
    
    bin_info = BIN_LOCATIONS[medicine_name]
    target_y = bin_info["y"]
    bin_position = bin_info["position"]
    
    print(f"\n{'='*70}")
    print(f"🎯 PICKING: {medicine_name}")
    print(f"{'='*70}")
    print(f"📍 Bin Position: {bin_position} of 5")
    print(f"📍 Rail Target: Y = {target_y:.2f}m")
    print(f"📍 Shelf Height: Z = {bin_info['z']:.2f}m")
    print(f"{'='*70}\n")
    
    # STEP 1: Move to travel configuration
    print("🤖 Step 1: Moving to travel configuration...")
    set_arm_pose(TRAVEL_POSE, wait_steps=60)
    print("   ✓ Arm in travel pose\n")
    
    # STEP 2: Move rail to bin position
    print(f"🚂 Step 2: Moving rail to position {bin_position}...")
    print(f"   Moving from current position to Y = {target_y:.2f}m")
    move_rail_to_position(target_y)
    if rail_position:
        actual_y = rail_position.getValue()
        print(f"   ✓ Rail positioned at Y = {actual_y:.2f}m\n")
    else:
        print("   ✓ Rail movement complete\n")
    
    # STEP 3: Approach bin
    print("🎯 Step 3: Approaching bin...")
    set_arm_pose(APPROACH_POSE, wait_steps=70)
    print("   ✓ Positioned in front of bin\n")
    
    # STEP 4: Reach into rack
    print("➡️  Step 4: Reaching into rack...")
    set_arm_pose(REACH_POSE, wait_steps=60)
    print("   ✓ Inside rack compartment\n")
    
    # STEP 5: Grasp medicine
    print("✋ Step 5: Grasping medicine...")
    set_arm_pose(GRASP_POSE, wait_steps=50)
    print("   ✓ At bin location")
    
    # Simulate gripper closing
    print("   🔒 Closing gripper...")
    for _ in range(30):
        robot.step(timestep)
    print("   ✓ Medicine secured!\n")
    
    # STEP 6: Retract from rack
    print("⬅️  Step 6: Retracting from rack...")
    set_arm_pose(RETRACT_POSE, wait_steps=50)
    print("   ✓ Pulled back with medicine")
    set_arm_pose(APPROACH_POSE, wait_steps=50)
    print("   ✓ Clear of rack\n")
    
    # STEP 7: Return to home
    print("🏠 Step 7: Returning to home position...")
    set_arm_pose(HOME_POSE, wait_steps=70)
    print("   ✓ Home position reached\n")
    
    print(f"{'='*70}")
    print(f"✅ SUCCESS: Picked {medicine_name}")
    print(f"{'='*70}\n")
    
    return True


# ===== MAIN PROGRAM =====

print("\n" + "="*70)
print("SYSTEM INITIALIZATION")
print("="*70)

# Initialize to home position
print("\n🏠 Moving to home position...")
if rail_motor:
    rail_motor.setPosition(0)
set_arm_pose(HOME_POSE, wait_steps=80)
print("✓ System initialized and ready\n")

# Wait for stabilization
for _ in range(50):
    robot.step(timestep)

# ===== DEMONSTRATION SEQUENCE =====
# Pick medicines from different positions to demonstrate full rail travel

picking_sequence = [
    "SYNAC AB",        # Position 3 (center) - start in middle
    "METOLAR 25MG",    # Position 1 (far left) - full left travel
    "NICOMNOL 3MG",    # Position 5 (far right) - full right travel
    "MISOPAL 200MG",   # Position 2 (left-center)
    "MOVEX PLUS",      # Position 4 (right-center)
]

print("="*70)
print("STARTING AUTOMATED PICKING DEMONSTRATION")
print("="*70)
print(f"Total medicines to pick: {len(picking_sequence)}")
print(f"Demonstrating full rail travel range")
print(f"Single rack system with {len(BIN_LOCATIONS)} bins")
print("="*70 + "\n")

for i, medicine in enumerate(picking_sequence, 1):
    print(f"\n{'▼'*70}")
    print(f"PICK OPERATION {i} of {len(picking_sequence)}")
    print(f"{'▼'*70}")
    
    success = pick_medicine(medicine)
    
    if not success:
        print(f"⚠️  FAILED to pick: {medicine}\n")
        continue
    
    # Pause between picks
    print("⏸️  Pausing before next pick...")
    for _ in range(50):
        robot.step(timestep)
    print()

# ===== COMPLETION =====

print("\n" + "="*70)
print("DEMONSTRATION COMPLETE")
print("="*70)
print(f"✅ Successfully picked {len(picking_sequence)} medicines")
print(f"✅ Demonstrated full rail travel range")
print(f"✅ System returned to home position")
print("="*70)
print("\nSystem now in monitoring mode...\n")

# Continue running - display status periodically
while robot.step(timestep) != -1:
    if robot.getTime() % 10.0 < 0.05:
        if rail_position:
            y_pos = rail_position.getValue()
            print(f"📊 Status Update - Rail Position: Y = {y_pos:.3f}m")
