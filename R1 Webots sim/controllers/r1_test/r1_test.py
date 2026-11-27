from controller import Robot

robot = Robot()
timestep = int(robot.getBasicTimeStep())

rail = robot.getDevice("rail_motor")
rail.setVelocity(0.3)

direction = 1
position = 0.0

while robot.step(timestep) != -1:
    position += 0.002 * direction
    if position > 0.7:
        direction = -1
    if position < -0.7:
        direction = 1
    rail.setPosition(position)