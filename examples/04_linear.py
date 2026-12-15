from elbot import Robot

with Robot.simulated() as robot:
    x, y, z = robot.get_position()[:3]
    for target in [(x + 5, y, z), (x + 5, y, z + 3)]:
        result = robot.move_linear(
            target, speed=10, acceleration=50, jerk=500
        )
        print("XYZ:", result.pose[:3])
