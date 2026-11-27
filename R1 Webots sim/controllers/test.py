from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

print("DEVICES:")
for i in range(robot.getNumberOfDevices()):
    d = robot.getDeviceByIndex(i)
    print(d.getName())

# Try moving one joint
motor = robot.getDevice("elbow_joint")  # adjust after print
motor.setVelocity(1.0)
motor.setPosition(1.5)

while robot.step(timestep) != -1:
    pass
