from elbot import Robot

with Robot.simulated() as robot:
    print("Board D3:", robot.write_output(3, True))
    print("Tool TD0:", robot.write_output(0, True, tool=True))
    print("P0:", robot.write_analog(0, 128))
    print("P1:", robot.write_analog(1, 32768, bits=16))
    print("Board:", robot.get_outputs())
    print("Tool:", robot.get_outputs(tool=True))
    robot.write_output(3, False)
    robot.write_output(0, False, tool=True)
    robot.write_analog(0, 0)
    robot.write_analog(1, 0, bits=16)
