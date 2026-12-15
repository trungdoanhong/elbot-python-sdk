from elbot import Robot

with Robot.simulated() as robot:
    print("DI0:", robot.read_input(0))
    print("Tool DI1:", robot.read_input(1, tool=True))
    print("AI1:", robot.read_analog(0))
    print("Drive issues:", robot.get_motors().issues)
    print("Limits:", robot.get_joint_limits())
