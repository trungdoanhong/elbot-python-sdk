"""Run inside a dedicated Linux container without network or devices, after sourcing ROS."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import threading

from ament_index_python.packages import get_packages_with_prefixes
import rclpy

ROOT = Path(__file__).resolve().parents[1]


def preflight(rviz):
    required = {'elbot_s5_description', 'elbot_s5_moveit_config', 'robot_state_publisher',
                'controller_manager', 'hardware_interface', 'joint_state_broadcaster',
                'joint_trajectory_controller', 'moveit_ros_move_group', 'moveit_kinematics',
                'moveit_planners_ompl', 'moveit_simple_controller_manager',
                'moveit_msgs', 'controller_manager_msgs', 'control_msgs'}
    if rviz:
        required.update(['rviz2', 'moveit_ros_visualization'])
    missing = required.difference(get_packages_with_prefixes())
    if missing:
        raise SystemExit('Missing ROS packages: ' + ', '.join(sorted(missing)))
    if rviz and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise SystemExit('RViz requested without display')
    from elbot_moveit.ros import isolated
    isolated()


def wait_for_graph(process=None, rviz=False):
    rclpy.init(args=[])
    node = rclpy.create_node('simulation_test_preflight')
    try:
        deadline = time.monotonic() + (60 if process else 3)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            others = [n for n in node.get_node_names() if n != node.get_name()]
            if process is None:
                if others:
                    raise RuntimeError('Run in an empty ROS graph ' + repr(others))
                continue
            if process.poll() is not None:
                raise RuntimeError('Launch exited unexpectedly')
            services = {name for name,_ in node.get_service_names_and_types()}
            if (node.count_publishers('/joint_states') == 1
                    and {'/plan_kinematic_path', '/check_state_validity', '/get_planning_scene',
                         '/apply_planning_scene', '/controller_manager/list_controllers'} <= services
                    and (not rviz or any('rviz' in name for name in others))):
                return
        if process:
            raise TimeoutError('Required simulation graph not ready')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run(case, command, rviz):
    wait_for_graph()
    print('Starting fresh simulation', case, flush=True)
    launch = subprocess.Popen(['ros2', 'launch', 'elbot_s5_moveit_config', 'mock.launch.py',
                               'rviz:=' + str(rviz).lower()], start_new_session=True,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    faults = []
    ready = threading.Event()

    def monitor():
        for line in launch.stdout:
            print(line, end='', flush=True)
            if any(marker in line for marker in ('process has died', 'Segmentation fault',
                                                 'Caught exception in launch', '[FATAL]')):
                faults.append(line.strip())
            if 'Ready to take commands for planning group arm' in line:
                ready.set()

    reader = threading.Thread(target=monitor, daemon=True)
    reader.start()
    try:
        wait_for_graph(launch, rviz)
        if rviz and not ready.wait(timeout=30):
            raise RuntimeError('RViz MotionPlanning did not connect to the arm group')
        subprocess.run([sys.executable, '-B', *command], cwd=ROOT, timeout=180, check=True)
        if launch.poll() is not None:
            raise RuntimeError('Launch exited during test')
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
                raise
        reader.join(timeout=5)
        if reader.is_alive():
            raise RuntimeError('Launch output stream still open')
        launch.stdout.close()
    if faults or launch.returncode not in (0, -signal.SIGINT, 130):
        raise RuntimeError(f'Launch failed, status {launch.returncode}: {faults}')
    print('Passed', case, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rviz', action='store_true', help='Require RViz node, not a visual inspection')
    cases = {
        'demo': ['test/verify_moveit.py', '--execute-mock'],
        'detour': ['test/verify_moveit.py', '--obstacle', '--execute-mock'],
        'pick-place': ['examples/pick_place.py', '--backend', 'moveit'],
    }
    parser.add_argument('--case', choices=cases, help='Run one scenario in a fresh graph')
    args = parser.parse_args()
    preflight(args.rviz)
    for case in ([args.case] if args.case else cases):
        run(case, cases[case], args.rviz)
