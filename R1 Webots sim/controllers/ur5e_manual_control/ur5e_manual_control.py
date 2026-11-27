"""
UR5e Medicine Picker - Manual Keyboard Control
Control the robot arm and rail manually to pick medicines
"""

from controller import Robot, Keyboard
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get devices
rail_motor = robot.getDevice('rail_motor')
rail_position_sensor = robot.getDevice('rail_position_sensor')
if rail_position_sensor:
    rail_position_sensor.enable(timestep)

keyboard = Keyboard()
keyboard.enable(timestep)

# Get UR5e arm motors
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
        motor.setVelocity(1.0)

# Control state
rail_velocity = 0.0
rail_speed = 0.3
current_joint = 0
joint_increment = 0.1

print("\n" + "="*70)
print("UR5e MEDICINE PICKER - MANUAL CONTROL")
print("="*70)
print("RAIL CONTROLS:")
print("  ↑ / W      - Move rail forward (positive Z)")
print("  ↓ / S      - Move rail backward (negative Z)")
print("  SPACE      - Stop rail")
print()
print("ARM CONTROLS:")
print("  1-6        - Select joint (1=base, 2=shoulder, 3=elbow, etc.)")
print("  + / =      - Rotate selected joint positive")
print("  - / _      - Rotate selected joint negative")
print("  H          - Move to HOME position")
print("  P          - Move to PICK position")
print()
print("SPEED CONTROLS:")
print("  [ / ]      - Decrease/Increase rail speed")
print("="*70)
print(f"Selected joint: {current_joint + 1}")
print(f"Rail speed: {rail_speed:.2f} m/s")
print("="*70 + "\n")

# Preset poses
HOME_POSE = [0, -1.57, 1.57, -1.57, -1.57, 0]
PICK_POSE_ROW1 = [0, -0.5, 0.5, -1.57, -1.57, 0]
PICK_POSE_ROW2 = [0, -0.7, 0.8, -1.57, -1.57, 0]

current_arm_pose = HOME_POSE.copy()

# Set initial home position
for i, motor in enumerate(arm_motors):
    motor.setPosition(HOME_POSE[i])

# Main loop
while robot.step(timestep) != -1:
    key = keyboard.getKey()
    
    # Rail controls
    if key == Keyboard.UP or key == ord('W'):
        rail_velocity = rail_speed
        print(f"🚂 Moving rail forward (speed: {rail_speed:.2f})")
        
    elif key == Keyboard.DOWN or key == ord('S'):
        rail_velocity = -rail_speed
        print(f"🚂 Moving rail backward (speed: {rail_speed:.2f})")
        
    elif key == ord(' '):
        rail_velocity = 0.0
        if rail_position_sensor:
            pos = rail_position_sensor.getValue()
            print(f"⏸️  Rail stopped at position Z={pos:.3f}")
    
    # Speed adjustment
    elif key == ord('['):
        rail_speed = max(0.1, rail_speed - 0.1)
        print(f"Rail speed: {rail_speed:.2f} m/s")
        
    elif key == ord(']'):
        rail_speed = min(1.0, rail_speed + 0.1)
        print(f"Rail speed: {rail_speed:.2f} m/s")
    
    # Joint selection
    elif key >= ord('1') and key <= ord('6'):
        current_joint = key - ord('1')
        joint_names = ["Base", "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Wrist 3"]
        print(f"🎯 Selected joint: {current_joint + 1} ({joint_names[current_joint]})")
    
    # Joint movement
    elif key == ord('+') or key == ord('='):
        if current_joint < len(arm_motors):
            current_arm_pose[current_joint] += joint_increment
            arm_motors[current_joint].setPosition(current_arm_pose[current_joint])
            print(f"🔧 Joint {current_joint + 1}: {math.degrees(current_arm_pose[current_joint]):.1f}°")
    
    elif key == ord('-') or key == ord('_'):
        if current_joint < len(arm_motors):
            current_arm_pose[current_joint] -= joint_increment
            arm_motors[current_joint].setPosition(current_arm_pose[current_joint])
            print(f"🔧 Joint {current_joint + 1}: {math.degrees(current_arm_pose[current_joint]):.1f}°")
    
    # Preset poses
    elif key == ord('H'):
        print("🏠 Moving to HOME position")
        current_arm_pose = HOME_POSE.copy()
        for i, motor in enumerate(arm_motors):
            motor.setPosition(HOME_POSE[i])
    
    elif key == ord('P'):
        print("🎯 Moving to PICK position (Row 1)")
        current_arm_pose = PICK_POSE_ROW1.copy()
        for i, motor in enumerate(arm_motors):
            motor.setPosition(PICK_POSE_ROW1[i])
    
    elif key == ord('1') + 16:  # Shift+1 = Row 1 pick
        print("🎯 Moving to PICK position (Row 1)")
        for i, motor in enumerate(arm_motors):
            motor.setPosition(PICK_POSE_ROW1[i])
    
    elif key == ord('2') + 16:  # Shift+2 = Row 2 pick
        print("🎯 Moving to PICK position (Row 2)")
        for i, motor in enumerate(arm_motors):
            motor.setPosition(PICK_POSE_ROW2[i])
    
    # Apply rail velocity
    if rail_motor:
        rail_motor.setPosition(float('inf'))
        rail_motor.setVelocity(rail_velocity)
    
    # Status display every 2 seconds
    if robot.getTime() % 2.0 < 0.02:
        if rail_position_sensor:
            pos = rail_position_sensor.getValue()
            print(f"📊 Status - Rail: Z={pos:.3f}m, Velocity: {rail_velocity:.2f}m/s")
