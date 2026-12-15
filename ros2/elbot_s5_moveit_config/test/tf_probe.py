"""Feed synthetic states only to a private robot_state_publisher and verify tool0."""
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.time import Time
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
import model as m
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from elbot_moveit.trajectory import validate


def error(tf, expected):
    p, q = tf.translation, tf.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    matrix = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w), p.x],
              [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w), p.y],
              [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y), p.z]]
    return max(abs(a-b) for row, ref in zip(matrix, expected) for a,b in zip(row, ref))


def sample(node, publisher, buffer, data):
    until = time.monotonic() + 3
    msg = JointState(name=m.JOINTS, position=data['position'])
    while time.monotonic() < until:
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        tick = time.monotonic() + .08
        while time.monotonic() < tick:
            rclpy.spin_once(node, timeout_sec=.01)
            try:
                tf = buffer.lookup_transform('base_link', 'tool0', Time.from_msg(msg.header.stamp))
            except TransformException:
                continue
            return error(tf.transform, data['tool'])
    raise RuntimeError('Timed out waiting for the matching TF sample')


def check_path(cfg, reference):
    path = JointTrajectory(joint_names=m.JOINTS)
    for i, d in enumerate(reference):
        u = i / 120
        dt = Duration(sec=i//40, nanosec=(i%40)*25_000_000)
        end = reference[-1]['position']
        path.points.append(JointTrajectoryPoint(
            positions=d['position'], time_from_start=dt,
            velocities=[x*(30*u*u*(1-u)**2)/3 for x in end],
            accelerations=[x*(60*u-180*u*u+120*u**3)/9 for x in end]))

    path = deserialize_message(serialize_message(path), JointTrajectory)

    def verify():
        return validate(path, cfg['robot_description'], [0.]*6, reference[-1]['position'])

    assert len(verify()) == len(reference)
    msg = path.points[60]
    invalid = [(path, 'joint_names', ['joint_1']*6), (msg, 'positions', [7.]*6),
               (msg, 'time_from_start', path.points[59].time_from_start),
               (msg, 'velocities', [1.]*6), (msg, 'accelerations', [3.]*6),
               (msg, 'positions', [0.]*5), (msg, 'positions', [.5]*6)]
    for owner, attr, change in invalid:
        old = getattr(owner, attr)
        setattr(owner, attr, change)
        try:
            verify()
        except ValueError:
            pass
        else:
            raise RuntimeError(f'Expected rejection: {attr}')
        setattr(owner, attr, old)
    print(f'JointTrajectory: one valid message accepted, {len(invalid)} invalid messages rejected')


def main():
    m.isolation()
    source = Path(os.environ['ELBOT_DESCRIPTION']) / 'urdf/elbot_s5.urdf'
    reference = json.loads(Path(sys.argv[1]).read_text())
    assert len(reference) == 121
    # Instantiate all launch actions without executing the absent plugins.
    launch = runpy.run_path(str(ROOT / 'launch/mock.launch.py'))
    assert len(launch['graph'](source)) == 5
    cfg = m.build(source)
    check_path(cfg, reference)
    params = {'robot_description': cfg['robot_description'], 'publish_frequency': 100.0}
    rclpy.init(args=[])
    node = rclpy.create_node('elbot_fk_probe')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    pub = node.create_publisher(JointState, '/elbot_offline/test_joints', 1)
    try:
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / 'params.yaml'
            config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
            from ament_index_python.packages import get_package_prefix
            exe = Path(get_package_prefix('robot_state_publisher'))/'lib/robot_state_publisher/robot_state_publisher'
            proc = subprocess.Popen([str(exe), '--ros-args', '--params-file', str(config),
                                     '-r', 'joint_states:=/elbot_offline/test_joints'])
            try:
                errors = [sample(node, pub, buffer, d) for d in reference]
                if not all(e < 1e-7 for e in errors):
                    raise ValueError(f'FK mismatch: {max(errors)}')
                print(f'{len(errors)} matched base_link to tool0 transforms, max matrix error {max(errors):.3g}')
            finally:
                proc.terminate()
                proc.wait(timeout=5)
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
