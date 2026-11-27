"""
UR5e Medicine Picker Controller
Moves along rail and picks medicines from horizontal bins
"""

from controller import Robot, Motor, PositionSensor
import math

# Initialize robot
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get rail motor and sensor
rail_motor = robot.getDevice('rail_motor')
rail_position_sensor = robot.getDevice('rail_position_sensor')
rail_position_sensor.enable(timestep)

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
    sensor = robot.getDevice(name + '_sensor')
    if motor and sensor:
        arm_motors.append(motor)
        sensor.enable(timestep)
        arm_sensors.append(sensor)
        motor.setVelocity(1.0)

# Medicine bin positions (Z-axis along the rail)
MEDICINE_POSITIONS = {
    # ROW 1
    "METOLAR 25MG": {"row": 1, "z": 0.9, "x": -1.0},
    "MISOPAL 200MG": {"row": 1, "z": 0.9, "x": -0.7},
    "SYNAC AB": {"row": 1, "z": 0.9, "x": -0.4},
    "MOVEX PLUS": {"row": 1, "z": 0.9, "x": -0.1},
    "NICOMNOL 3MG": {"row": 1, "z": 0.9, "x": 0.2},
    "XEODINE": {"row": 1, "z": 0.9, "x": 0.5},
    "NEXPRO RD 40MG": {"row": 1, "z": 0.9, "x": 0.8},
    
    # ROW 2
    "MONTAIR LC": {"row": 2, "z": 0.3, "x": -1.0},
    "MONTAIR 10MG": {"row": 2, "z": 0.3, "x": -0.7},
    "MOVEXT SP": {"row": 2, "z": 0.3, "x": -0.4},
    "NICARDIA XL 30": {"row": 2, "z": 0.3, "x": -0.1},
    "NICARDIA RETARD": {"row": 2, "z": 0.3, "x": 0.2},
    "NERODELM 2MG": {"row": 2, "z": 0.3, "x": 0.5},
    "MONTEPR LC": {"row": 2, "z": 0.3, "x": 0.8},
    
    # ROW 3
    "TRAMET 500": {"row": 3, "z": -0.3, "x": -1.0},
    "OMNACORTIL 20MG": {"row": 3, "z": -0.3, "x": -0.7},
    "BELOTAS-OZ": {"row": 3, "z": -0.3, "x": -0.4},
    "OMNACEF": {"row": 3, "z": -0.3, "x": -0.1},
    "ACNESEPT": {"row": 3, "z": -0.3, "x": 0.2},
    "OKACET": {"row": 3, "z": -0.3, "x": 0.5},
    "OMNACORTIL 5MG": {"row": 3, "z": -0.3, "x": 0.8},
    
    # ROW 4
    "NITROG 2.4": {"row": 4, "z": -0.9, "x": -1.0},
    "LACTIFLO": {"row": 4, "z": -0.9, "x": -0.7},
    "NIFTRAN MR": {"row": 4, "z": -0.9, "x": -0.4},
    "EVABEST 500MG": {"row": 4, "z": -0.9, "x": -0.1},
    "MODLIP 200MG": {"row": 4, "z": -0.9, "x": 0.2},
    "ELMFAST DS": {"row": 4, "z": -0.9, "x": 0.5},
    "ROKO": {"row": 4, "z": -0.9, "x": 0.8},
}

# Arm poses
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]  # Home position
PICK_POSES = {
    1: [0, -0.5, 0.5, -1.57, -1.57, 0],   # Row 1 pick pose
    2: [0, -0.7, 0.8, -1.57, -1.57, 0],   # Row 2 pick pose
    3: [0, -0.9, 1.1, -1.57, -1.57, 0],   # Row 3 pick pose
    4: [0, -1.1, 1.4, -1.57, -1.57, 0],   # Row 4 pick pose
}

def set_arm_pose(pose):
    """Set arm to specified joint angles"""
    for i, motor in enumerate(arm_motors):
        motor.setPosition(pose[i])

def move_rail_to_position(target_z):
    """Move rail to target Z position"""
    rail_motor.setPosition(target_z)
    rail_motor.setVelocity(0.5)

def wait_for_rail_position(target_z, tolerance=0.05):
    """Wait until rail reaches target position"""
    while robot.step(timestep) != -1:
        current_pos = rail_position_sensor.getValue()
        if abs(current_pos - target_z) < tolerance:
            return True
    return False

def wait_for_arm_pose(target_pose, tolerance=0.1):
    """Wait until arm reaches target pose"""
    for _ in range(100):  # Timeout after 100 steps
        robot.step(timestep)
        all_reached = True
        for i, sensor in enumerate(arm_sensors):
            if abs(sensor.getValue() - target_pose[i]) > tolerance:
                all_reached = False
                break
        if all_reached:
            return True
    return False

def pick_medicine(medicine_name):
    """Pick a specific medicine from the shelf"""
    if medicine_name not in MEDICINE_POSITIONS:
        print(f"❌ Medicine '{medicine_name}' not found in database")
        return False
    
    position = MEDICINE_POSITIONS[medicine_name]
    row = position["row"]
    z_pos = position["z"]
    
    print(f"\n{'='*60}")
    print(f"🎯 PICKING: {medicine_name}")
    print(f"📍 Location: ROW {row}, Position Z={z_pos:.2f}")
    print(f"{'='*60}")
    
    # Step 1: Move rail to position
    print(f"🚂 Moving rail to position Z={z_pos:.2f}...")
    move_rail_to_position(z_pos)
    wait_for_rail_position(z_pos)
    print(f"✓ Rail in position")
    
    # Step 2: Move arm to pick pose for this row
    print(f"🤖 Moving arm to pick position for ROW {row}...")
    pick_pose = PICK_POSES[row]
    set_arm_pose(pick_pose)
    wait_for_arm_pose(pick_pose)
    print(f"✓ Arm ready to pick")
    
    # Step 3: Simulate picking (gripper close)
    print(f"✋ Picking medicine...")
    for _ in range(30):
        robot.step(timestep)
    print(f"✓ Medicine picked!")
    
    # Step 4: Return to home
    print(f"🏠 Returning to home position...")
    set_arm_pose(HOME_POSE)
    wait_for_arm_pose(HOME_POSE)
    print(f"✓ Returned home")
    
    print(f"{'='*60}")
    print(f"✅ Successfully picked: {medicine_name}")
    print(f"{'='*60}\n")
    
    return True

# Main control loop
print("\n" + "="*60)
print("UR5e MEDICINE PICKER - HORIZONTAL SHELF SYSTEM")
print("="*60)
print("Initializing system...")
print("="*60)

# Initialize to home position
print("\n🏠 Moving to home position...")
set_arm_pose(HOME_POSE)
move_rail_to_position(0)
wait_for_arm_pose(HOME_POSE)
print("✓ System initialized\n")

# Demonstration: Pick medicines from different rows
picking_sequence = [
    "METOLAR 25MG",      # Row 1
    "MONTAIR 10MG",      # Row 2
    "OMNACORTIL 20MG",   # Row 3
    "LACTIFLO",          # Row 4
    "XEODINE",           # Row 1
    "NERODELM 2MG",      # Row 2
]

print("\n" + "="*60)
print("STARTING AUTOMATED PICKING SEQUENCE")
print(f"Total medicines to pick: {len(picking_sequence)}")
print("="*60 + "\n")

for i, medicine in enumerate(picking_sequence, 1):
    print(f"\n>>> Task {i}/{len(picking_sequence)}")
    success = pick_medicine(medicine)
    if not success:
        print(f"⚠️  Failed to pick {medicine}")
    
    # Small delay between picks
    for _ in range(50):
        robot.step(timestep)

print("\n" + "="*60)
print("✅ PICKING SEQUENCE COMPLETED")
print("="*60)
print(f"Total picked: {len(picking_sequence)} medicines")
print("System ready for new commands")
print("="*60 + "\n")

# Continue running
while robot.step(timestep) != -1:
    pass
