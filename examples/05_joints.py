from elbot import Robot

with Robot.simulated() as robot:
    target = list(robot.get_joint_angles())
    target[5] += 2
    result = robot.move_joints(
        target, speed=5, acceleration=20, jerk=100
    )
    print("J6:", result.joints[5])
