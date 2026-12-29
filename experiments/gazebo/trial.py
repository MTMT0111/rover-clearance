"""Start a fresh, isolated Gazebo server and capture one two-rover route."""

from contextlib import contextmanager
import csv
import json
from math import atan2, hypot
import os
from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic
from uuid import uuid4

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict

from experiments.gazebo.control import Controller, INSPECTION, MARGIN, ROUTES, ZERO
from experiments.gazebo.scene import SPAWNS, world
from rover_clearance.geometry import Pose, signed_gap
from rover_clearance.replay import FIELDS, NS, Settings, replay


@contextmanager
def simulation(folder, namespace):
    scene = folder / 'pair.world'
    scene.write_text(world(namespace), encoding='utf-8')
    with (folder / 'server.log').open('xb') as log:
        process = subprocess.Popen(
            ['gzserver', '--verbose', '--seed', '42', '-s', 'libgazebo_ros_init.so', str(scene)],
            start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield process
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


def collect(node, process, folder, namespace, route):
    """Keep full odometry and use only exactly paired messages to drive and score."""
    pending = {}
    latest = {}
    last_pair = None
    first_pair = None
    controller = Controller(route)
    publishers = {r: node.create_publisher(Twist, f'/{namespace}/{r}/cmd_vel', 1) for r in SPAWNS}
    path = folder.parent / f'{route}.csv'

    with (folder / 'odometry.jsonl').open('x') as messages, \
            (folder / 'raw.csv').open('x', newline='') as raw, \
            (folder / 'commands.csv').open('x', newline='') as commands, \
            path.open('x', newline='') as pairs:
        raw_csv, pair_csv, cmd_csv = map(csv.writer, (raw, pairs, commands))
        for writer in (raw_csv, pair_csv):
            writer.writerow(FIELDS)
        cmd_csv.writerow(['stamp_ns', 'phase', 'gap_m', 'a_m_s', 'a_rad_s', 'b_m_s', 'b_rad_s'])

        def send(robot, command):
            msg = Twist()
            msg.linear.x, msg.angular.z = command
            publishers[robot].publish(msg)

        def receive(robot, msg):
            nonlocal first_pair, last_pair
            if msg.header.frame_id != 'world' or msg.child_frame_id != f'rover_{robot}_body':
                raise ValueError(f'Unexpected frames from {robot}: {msg.header}')
            t = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
            if t <= latest.get(robot, -1):
                raise ValueError(f'Non-increasing stamp on {robot} at {t}')
            latest[robot] = t
            print(json.dumps(message_to_ordereddict(msg), separators=(',', ':'),
                             allow_nan=False), file=messages)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = Pose(p.x, p.y, atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))
            timestamp = f'{t // NS}.{t % NS:09d}'
            raw_csv.writerow([timestamp, robot, pose.x, pose.y, pose.yaw])
            pending.setdefault(t, {})[robot] = pose
            if len(pending[t]) != 2:
                return
            match = pending.pop(t)
            for old in [key for key in pending if key < t]:
                del pending[old]
            a, b = match['A'], match['B']
            if first_pair is None:
                if t < NS or node.get_clock().now().nanoseconds <= 0:
                    return
                if any(pub.get_subscription_count() != 1 for pub in publishers.values()):
                    return
                for r, spawn in SPAWNS.items():
                    observed = match[r]
                    if (hypot(observed.x-spawn.x, observed.y-spawn.y) > .02
                            or abs(observed.yaw) > .05):
                        raise RuntimeError(f'Check world frame for {r}: {observed}')
                first_pair = t
                controller.change('approach', t, a, b)
            if last_pair is not None and t - last_pair > NS // 5:
                raise RuntimeError('Gap over 200 ms in synchronized odometry')
            last_pair = t
            for r in SPAWNS:
                obs = match[r]
                pair_csv.writerow([timestamp, r, obs.x, obs.y, obs.yaw])
            phase = controller.phase
            ca, cb = controller.step(t, a, b)
            if phase != controller.phase or t == first_pair:
                print(route, controller.events[-1])
            send('A', ca)
            send('B', cb)
            cmd_csv.writerow([t, controller.phase, signed_gap(a, b), *ca, *cb])
            if t - first_pair > 65 * NS:
                raise TimeoutError(f'Failed to finish {controller.phase}: {a}, {b}')

        for robot in SPAWNS:
            node.create_subscription(Odometry, f'/{namespace}/{robot}/odom',
                                     lambda msg, r=robot: receive(r, msg), qos_profile_sensor_data)
        deadline = monotonic() + 125
        try:
            while controller.stop_ns is None or last_pair - controller.stop_ns < NS:
                if process.poll() is not None:
                    raise RuntimeError(f'gzserver exited with status {process.returncode}')
                if monotonic() >= deadline:
                    raise TimeoutError(f'{controller.phase}: latest {latest}, pair {last_pair}')
                rclpy.spin_once(node, timeout_sec=.3)
        finally:
            for robot in SPAWNS:
                send(robot, ZERO)

    run = replay(path, Settings(margin_m=MARGIN))
    end = run.frames[-1].b
    request = controller.events[-1]
    result = dict(route=route, events=controller.events, stop=controller.phase,
                  brake_trigger_m=controller.brake_trigger,
                  stop_request_s=(controller.stop_ns - first_pair) / NS,
                  gap_at_stop_request_m=signed_gap(Pose(**request['a']), Pose(**request['b'])),
                  arrived=controller.phase == 'arrived',
                  distance_to_goal_m=hypot(end.x - INSPECTION.x, end.y - INSPECTION.y),
                  final_a=vars(run.frames[-1].a), final_b=vars(end),
                  summary=run.summary())
    print(json.dumps(result, allow_nan=False))
    (folder / 'trial.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')


def main(output, route):
    if (os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('ROS_DOMAIN_ID') not in ('81', '82', '83')
            or route not in ROUTES):
        raise SystemExit('Use experiments/gazebo/run.sh in a dedicated simulation environment')
    folder = output / route
    folder.mkdir()
    namespace = f'pair_{uuid4().hex}'
    rclpy.init(args=[])
    node = rclpy.create_node(namespace, parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        with simulation(folder, namespace) as process:
            collect(node, process, folder, namespace, route)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve(), sys.argv[2])
