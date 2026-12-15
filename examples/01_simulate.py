from elbot import Robot

with Robot.simulated() as robot:
    print(robot.model, robot.firmware)
    state = robot.get_state()
    print("J1…J6:", state.joints)
    print("XYZ:", state.pose[:3], "WUV:", state.pose[3:])
    print("DI0:", robot.read_input(0))
