import argparse
from elbot import Robot, ElbotError

parser = argparse.ArgumentParser(description="Read-only ELBOT TCP inspection")
parser.add_argument("--host", help="Controller IP address on the local network")
parser.add_argument("--port", type=int, default=23)
args = parser.parse_args()

if not args.host:
    parser.print_help()
else:
    try:
        with Robot.ethernet(args.host, args.port) as robot:
            print(robot.model, robot.firmware)
            print("Drive issues:", robot.get_motors().issues)
            print("State:", robot.get_state())
            print("Board:", robot.get_outputs())
    except (ElbotError, ValueError) as error:
        raise SystemExit(f"Ethernet: {error}")
