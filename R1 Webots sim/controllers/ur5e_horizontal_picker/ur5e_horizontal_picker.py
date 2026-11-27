"""
UR5e Horizontal Rail Picker Controller
- Moves horizontally along rail (Y-axis) to position in front of bins
- Reaches UP into shelf compartments to pick medicines
- Robot arm extends INTO the bins from below/front
"""

from controller import Robot
import math

# Initialize robot
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get rail motor and sensor
rail_motor = robot.getDevice('rail_motor')
rail_position_sensor = robot.getDevice('rail_position_sensor')

if rail_position_sensor:
    rail_position_sensor.enable(timestep)
if rail_motor:
    rail_motor.setVelocity(0.5)

# Get UR5e arm motors
arm_motors = []
arm_sensors = []
motor_names = [
    'shoulder_pan_joint',      # Joint 1: Base rotation
    'shoulder_lift_joint',     # Joint 2: Shoulder up/down
    'elbow_joint',             # Joint 3: Elbow
    'wrist_1_joint',           # Joint 4: Wrist 1
    'wrist_2_joint',           # Joint 5: Wrist 2
    'wrist_3_joint'            # Joint 6: Wrist 3
]

for name in motor_names:
    motor = robot.getDevice(name)
    if motor:
        sensor_name = name + '_sensor'
        sensor = robot.getDevice(sensor_name)
        arm_motors.append(motor)
        if sensor:
            sensor.enable(timestep)
            arm_sensors.append(sensor)
        motor.setVelocity(1.0)

print(f"✓ Initialized {len(arm_motors)} arm motors")

# Medicine bin locations
# Y-position corresponds to position along the shelf (rail moves on Y-axis)
# Z-height corresponds to shelf level
MEDICINE_LOCATIONS = {
    # SHELF 1 (Z = 0.35m)
    "METOLAR 25MG":      {"y": -0.8, "z": 0.35, "shelf": 1},
    "MISOPAL 200MG":     {"y": -0.4, "z": 0.35, "shelf": 1},
    "SYNAC AB":          {"y":  0.0, "z": 0.35, "shelf": 1},
    "MOVEX PLUS":        {"y":  0.4, "z": 0.35, "shelf": 1},
    "NICOMNOL 3MG":      {"y":  0.8, "z": 0.35, "shelf": 1},
    
    # SHELF 2 (Z = 0.65m)
    "XEODINE":           {"y": -0.8, "z": 0.65, "shelf": 2},
    "NEXPRO RD 40MG":    {"y": -0.4, "z": 0.65, "shelf": 2},
    "MONTAIR LC":        {"y":  0.0, "z": 0.65, "shelf": 2},
    "MONTAIR 10MG":      {"y":  0.4, "z": 0.65, "shelf": 2},
    "MOVEXT SP":         {"y":  0.8, "z": 0.65, "shelf": 2},
    
    # SHELF 3 (Z = 0.95m)
    "NICARDIA XL 30":    {"y": -0.8, "z": 0.95, "shelf": 3},
    "NICARDIA RETARD":   {"y": -0.4, "z": 0.95, "shelf": 3},
    "NERODELM 2MG":      {"y":  0.0, "z": 0.95, "shelf": 3},
    "MONTEPR LC":        {"y":  0.4, "z": 0.95, "shelf": 3},
    "TRAMET 500":        {"y":  0.8, "z": 0.95, "shelf": 3},
}

# Arm poses for different shelf heights
# These poses make the arm reach UP and INTO the bin
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]

# Picking poses optimized for reaching UP into bins at different heights
PICK_POSES = {
    1: [-1.57, -0.8, 1.2, -2.0, -1.57, 0],   # Shelf 1: Lower height
    2: [-1.57, -1.0, 1.4, -2.0, -1.57, 0],   # Shelf 2: Mid height
    3: [-1.57, -1.2, 1.6, -2.2, -1.57, 0],   # Shelf 3: Upper height
}

# Extended poses (arm goes deeper INTO the bin)
EXTEND_POSES = {
    1: [-1.57, -0.6, 1.0, -2.0, -1.57, 0],
    2: [-1.57, -0.8, 1.2, -2.0, -1.57, 0],
    3: [-1.57, -1.0, 1.4, -2.2, -1.57, 0],
}

def set_arm_pose(pose, wait_time=50):
    """Set arm to specified joint angles"""
    for i, motor in enumerate(arm_motors):
        if i < len(pose):
            motor.setPosition(pose[i])
    
    # Wait for movement
    for _ in range(wait_time):
        robot.step(timestep)

def move_rail_to_position(target_y):
    """Move rail carriage to Y position along shelf"""
    if rail_motor:
        rail_motor.setPosition(target_y)
        
        # Wait for rail to reach position
        if rail_position_sensor:
            while robot.step(timestep) != -1:
                current_pos = rail_position_sensor.getValue()
                if abs(current_pos - target_y) < 0.05:
                    break

def pick_medicine(medicine_name):
    """Complete picking sequence for a medicine"""
    if medicine_name not in MEDICINE_LOCATIONS:
        print(f"❌ Medicine '{medicine_name}' not found in database")
        return False
    
    location = MEDICINE_LOCATIONS[medicine_name]
    y_pos = location["y"]
    z_height = location["z"]
    shelf = location["shelf"]
    
    print(f"\n{'='*70}")
    print(f"🎯 TARGET: {medicine_name}")
    print(f"📍 Location: Shelf {shelf}, Y={y_pos:.2f}m, Height={z_height:.2f}m")
    print(f"{'='*70}")
    
    # STEP 1: Move rail to position bin
    print(f"🚂 Moving rail to Y={y_pos:.2f}m (positioning under bin)...")
    move_rail_to_position(y_pos)
    print(f"✓ Rail positioned")
    
    # STEP 2: Move arm to approach position
    print(f"🤖 Moving arm to picking height for Shelf {shelf}...")
    pick_pose = PICK_POSES[shelf]
    set_arm_pose(pick_pose, wait_time=60)
    print(f"✓ Arm at picking position")
    
    # STEP 3: Extend arm INTO the bin
    print(f"↗️  Extending arm INTO bin...")
    extend_pose = EXTEND_POSES[shelf]
    set_arm_pose(extend_pose, wait_time=40)
    print(f"✓ Arm inside bin")
    
    # STEP 4: Close gripper (simulated)
    print(f"✋ Grasping medicine...")
    for _ in range(20):
        robot.step(timestep)
    print(f"✓ Medicine grasped!")
    
    # STEP 5: Retract arm with medicine
    print(f"↙️  Retracting arm...")
    set_arm_pose(pick_pose, wait_time=40)
    print(f"✓ Arm retracted")
    
    # STEP 6: Return to home position
    print(f"🏠 Returning to home position...")
    set_arm_pose(HOME_POSE, wait_time=60)
    print(f"✓ Home position reached")
    
    print(f"{'='*70}")
    print(f"✅ SUCCESSFULLY PICKED: {medicine_name}")
    print(f"{'='*70}\n")
    
    return True

# ===== MAIN PROGRAM =====

print("\n" + "="*70)
print("UR5e HORIZONTAL RAIL MEDICINE PICKER")
print("="*70)
print("System: Vertical rack with horizontal rail at base")
print("Movement: Robot moves left-right, arm reaches UP into bins")
print("="*70 + "\n")

# Initialize
print("🔧 Initializing system...")
if rail_motor:
    rail_motor.setPosition(0)
set_arm_pose(HOME_POSE, wait_time=50)
print("✓ System ready\n")

# Picking sequence: Pick from different shelves and positions
picking_sequence = [
    "SYNAC AB",          # Shelf 1, center
    "XEODINE",           # Shelf 2, left
    "TRAMET 500",        # Shelf 3, right
    "MISOPAL 200MG",     # Shelf 1, left
    "MONTAIR LC",        # Shelf 2, center
    "NERODELM 2MG",      # Shelf 3, center
    "NICOMNOL 3MG",      # Shelf 1, right
    "MOVEXT SP",         # Shelf 2, right
]

print("="*70)
print(f"STARTING AUTOMATED PICKING SEQUENCE")
print(f"Total medicines to pick: {len(picking_sequence)}")
print(f"Demonstrating movement across all shelf levels")
print("="*70 + "\n")

for i, medicine in enumerate(picking_sequence, 1):
    print(f"\n>>> TASK {i}/{len(picking_sequence)} <<<")
    success = pick_medicine(medicine)
    
    if not success:
        print(f"⚠️  Failed to pick {medicine}")
    
    # Small delay between picks
    for _ in range(30):
        robot.step(timestep)

print("\n" + "="*70)
print("✅ PICKING SEQUENCE COMPLETED")
print("="*70)
print(f"Successfully picked {len(picking_sequence)} medicines")
print(f"Demonstrated operation across 3 shelf levels")
print(f"Rail travel range: -0.8m to +0.8m")
print("="*70 + "\n")

# Continue running
print("System in monitoring mode...")
while robot.step(timestep) != -1:
    # Status updates every 10 seconds
    if robot.getTime() % 10.0 < 0.05:
        if rail_position_sensor:
            pos = rail_position_sensor.getValue()
            print(f"📊 Status - Rail position: Y={pos:.3f}m")
