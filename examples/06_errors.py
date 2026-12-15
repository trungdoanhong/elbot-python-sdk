from elbot import Robot, ElbotError

try:
    with Robot.simulated() as robot:
        robot.move_joints(
            [999, 0, 0, 0, 0, 0],
            speed=5, acceleration=20, jerk=100
        )
except ElbotError as error:
    print("ABORT:", error)
