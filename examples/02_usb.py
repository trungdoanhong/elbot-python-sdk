import argparse
from elbot import Robot, ElbotError

parser = argparse.ArgumentParser()
parser.add_argument("--port", help="USB serial device")
args = parser.parse_args()
if not args.port:
    print("USB:", Robot.ports())
else:
    try:
        with Robot(args.port) as robot:
            print(robot.model, robot.firmware)
            status = robot.get_motors()
            print("Drive issues:", status.issues)
            if not status.issues:
                print(robot.get_state())
    except ElbotError as error:
        raise SystemExit(f"USB: {error}")
