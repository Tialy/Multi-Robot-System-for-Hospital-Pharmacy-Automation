"""
Rack Medicine Picker Controller
- Robot moves horizontally on rail (Y-axis)
- Reaches INTO rack compartments (negative X direction)
- Picks from bins at different shelf heights
"""

from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get devices
rail_motor = robot.getDevice('rail_motor')
rail_sensor = robot.getDevice('rail_sensor')

if rail_sensor:
    rail_sensor.enable(timestep)
if rail_motor:
    rail_motor.setVelocity(0.6)

# Get arm motors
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

print(f"✓ Found {len(arm_motors)} arm motors")

# Bin locations on rack
BIN_LOCATIONS = {
    # Shelf 1 (Z = 0.44)
    "METOLAR 25MG":    {"y": -0.9, "z": 0.44, "shelf": 1},
    "MISOPAL 200MG":   {"y": -0.3, "z": 0.44, "shelf": 1},
    "SYNAC AB":        {"y":  0.3, "z": 0.44, "shelf": 1},
    "MOVEX PLUS":      {"y":  0.9, "z": 0.44, "shelf": 1},
    
    # Shelf 2 (Z = 0.74)
    "NICOMNOL 3MG":    {"y": -0.9, "z": 0.74, "shelf": 2},
    "XEODINE":         {"y": -0.3, "z": 0.74, "shelf": 2},
    "NEXPRO RD 40MG":  {"y":  0.3, "z": 0.74, "shelf": 2},
    "MONTAIR LC":      {"y":  0.9, "z": 0.74, "shelf": 2},
    
    # Shelf 3 (Z = 1.04)
    "MONTAIR 10MG":    {"y": -0.9, "z": 1.04, "shelf": 3},
    "MOVEXT SP":       {"y": -0.3, "z": 1.04, "shelf": 3},
    "NICARDIA XL 30":  {"y":  0.3, "z": 1.04, "shelf": 3},
    "NICARDIA RETARD": {"y":  0.9, "z": 1.04, "shelf": 3},
}

# Arm poses
# Home: Arm retracted, safe for rail movement
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]

# Approach poses: Position in front of shelf, ready to extend
APPROACH_POSES = {
    1: [-1.57, -1.3, 1.8, -2.1, -1.57, 0],   # Shelf 1 height
    2: [-1.57, -1.5, 2.0, -2.2, -1.57, 0],   # Shelf 2 height
    3: [-1.57, -1.7, 2.2, -2.3, -1.57, 0],   # Shelf 3 height
}

# Reach poses: Arm extended INTO rack to reach bin
REACH_POSES = {
    1: [-1.57, -1.0, 1.5, -2.1, -1.57, 0],
    2: [-1.57, -1.2, 1.7, -2.2, -1.57, 0],
    3: [-1.57, -1.4, 1.9, -2.3, -1.57, 0],
}

# Grasp poses: Deeper into bin for grasping
GRASP_POSES = {
    1: [-1.57, -0.8, 1.3, -2.1, -1.57, 0],
    2: [-1.57, -1.0, 1.5, -2.2, -1.57, 0],
    3: [-1.57, -1.2, 1.7, -2.3, -1.57, 0],
}

def set_arm_pose(pose, wait=60):
    """Set arm to pose and wait"""
    for i, motor in enumerate(arm_motors):
        if i < len(pose):
            motor.setPosition(pose[i])
    for _ in range(wait):
        robot.step(timestep)

def move_rail(target_y):
    """Move rail to Y position"""
    if rail_motor:
        rail_motor.setPosition(target_y)
        
        if rail_sensor:
            while robot.step(timestep) != -1:
                pos = rail_sensor.getValue()
                if abs(pos - target_y) < 0.05:
                    break

def pick_bin(medicine_name):
    """Pick a medicine bin from rack"""
    if medicine_name not in BIN_LOCATIONS:
        print(f"❌ Unknown medicine: {medicine_name}")
        return False
    
    loc = BIN_LOCATIONS[medicine_name]
    y_pos = loc["y"]
    shelf = loc["shelf"]
    
    print(f"\n{'='*65}")
    print(f"🎯 TARGET: {medicine_name}")
    print(f"📍 Shelf {shelf}, Position Y={y_pos:.2f}m")
    print(f"{'='*65}")
    
    # Step 1: Move rail to align with bin
    print(f"🚂 Moving rail to Y={y_pos:.2f}m...")
    move_rail(y_pos)
    print(f"✓ Rail aligned with bin")
    
    # Step 2: Approach position
    print(f"🤖 Moving to approach position (Shelf {shelf})...")
    set_arm_pose(APPROACH_POSES[shelf], wait=70)
    print(f"✓ At approach position")
    
    # Step 3: Reach into rack
    print(f"→  Reaching into rack...")
    set_arm_pose(REACH_POSES[shelf], wait=50)
    print(f"✓ Inside rack")
    
    # Step 4: Extend to grasp
    print(f"✋ Extending to bin...")
    set_arm_pose(GRASP_POSES[shelf], wait=40)
    print(f"✓ At bin")
    
    # Step 5: Grasp (simulated)
    print(f"🔒 Grasping medicine...")
    for _ in range(25):
        robot.step(timestep)
    print(f"✓ Grasped!")
    
    # Step 6: Retract from bin
    print(f"←  Retracting from rack...")
    set_arm_pose(REACH_POSES[shelf], wait=40)
    set_arm_pose(APPROACH_POSES[shelf], wait=50)
    print(f"✓ Clear of rack")
    
    # Step 7: Return home
    print(f"🏠 Returning to home...")
    set_arm_pose(HOME_POSE, wait=70)
    print(f"✓ Home position")
    
    print(f"{'='*65}")
    print(f"✅ SUCCESSFULLY PICKED: {medicine_name}")
    print(f"{'='*65}\n")
    
    return True

# ===== MAIN PROGRAM =====

print("\n" + "="*65)
print("RACK MEDICINE PICKER - UR5e ON HORIZONTAL RAIL")
print("="*65)
print("Configuration:")
print("  - Vertical storage rack with open compartments")
print("  - Horizontal rail running parallel to rack")
print("  - Robot reaches into rack from front")
print("="*65 + "\n")

# Initialize
print("🔧 Initializing system...")
if rail_motor:
    rail_motor.setPosition(0)
set_arm_pose(HOME_POSE, wait=60)
print("✓ System ready\n")

# Picking sequence
sequence = [
    "SYNAC AB",         # Shelf 1, middle
    "XEODINE",          # Shelf 2, left-middle
    "NICARDIA XL 30",   # Shelf 3, right-middle
    "METOLAR 25MG",     # Shelf 1, far left
    "MONTAIR LC",       # Shelf 2, far right
    "MOVEXT SP",        # Shelf 3, left-middle
]

print("="*65)
print(f"STARTING AUTOMATED PICKING")
print(f"Sequence: {len(sequence)} medicines across 3 shelves")
print("="*65 + "\n")

for i, med in enumerate(sequence, 1):
    print(f"\n>>> PICK {i}/{len(sequence)} <<<")
    success = pick_bin(med)
    
    if not success:
        print(f"⚠️  Failed: {med}")
    
    # Pause between picks
    for _ in range(40):
        robot.step(timestep)

print("\n" + "="*65)
print("✅ SEQUENCE COMPLETE")
print("="*65)
print(f"Picked: {len(sequence)} medicines")
print("System monitoring...")
print("="*65 + "\n")

# Monitor
while robot.step(timestep) != -1:
    if robot.getTime() % 8.0 < 0.05:
        if rail_sensor:
            pos = rail_sensor.getValue()
            print(f"📊 Rail: Y={pos:.2f}m")
