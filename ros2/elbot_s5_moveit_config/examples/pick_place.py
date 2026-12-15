"""Virtual pick, lift, transfer, release and retract. Units are metres."""
import argparse
from math import dist
from elbot_moveit import Elbot


def run(backend='offline'):
    with Elbot(backend=backend) as arm:
        (x, y, z), _ = arm.pose
        target = (x + .025, y - .060, z - .022)
        arm.add_box('part', (x, y, z - .022), (.035, .035, .040))
        arm.pick('part')
        arm.move_to(x, y, z + .045)
        arm.move_to(target[0], target[1], z + .045)
        arm.place(target)
        arm.move_to(target[0], target[1], z + .045)
        actual, _ = arm.box_pose('part')
        error = dist(actual, target)
        if arm.holding or error > .002:
            raise RuntimeError(f'Unexpected release, error {error} m')
        print(f'{backend} | placed at {actual} | error {error*1000:.4f} mm')
        arm.remove_box('part')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=['offline', 'moveit'], default='offline')
    run(parser.parse_args().backend)
