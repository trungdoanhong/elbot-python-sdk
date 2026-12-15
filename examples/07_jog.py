from concurrent.futures import ThreadPoolExecutor
from time import sleep
from elbot import Robot, JogHold

with Robot.simulated() as robot, ThreadPoolExecutor(max_workers=1) as worker:
    state = robot.jog_joint(6, -2, duration=0.2)
    print("J6 (deg):", state.joints[5])
    state = robot.jog_cartesian("X", 5, duration=0.2, frame="base")
    print("X (mm):", state.pose[0])

    # Simulated button. In a real UI, refresh only on focused, held ticks.
    hold = JogHold()
    hold.refresh()  # button down
    job = worker.submit(robot.jog_cartesian, "Z", -3, frame="tool",
                        duration=1, hold=hold)
    try:
        for _ in range(4):  # mock four UI ticks, simulation only
            sleep(0.05)
            hold.refresh()
    finally:
        hold.release()  # button up, focus lost or window closed
    print("Stopped:", job.result().pose)
