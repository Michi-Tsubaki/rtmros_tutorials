#!/usr/bin/env python3
"""Move via fullbody FollowJointTrajectory, then request static FT captures.

Offsets are relative to the initial measured fullbody configuration. Joint
limits and feedback are checked; this is NOT a collision-aware path planner.
Run in a cleared workspace without other nodes sending robot commands.
"""

from collections import deque
import fcntl
import os
from pathlib import Path
import time
import signal
import sys
from datetime import datetime, timezone
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import WrenchStamped
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
import yaml

from nextage_tutorials.ft_admittance_validation import (
    FORCE_LIMIT_N, TORQUE_LIMIT_NM, assess_wrench_window, static_window_passes,
    within_transport_envelope, wrist_speed_metrics,
)
from nextage_tutorials.ft_payload import load_calibration, write_yaml_atomically


JOINTS = ['CHEST_JOINT0', 'HEAD_JOINT0', 'HEAD_JOINT1'] + [
    f'{arm}_JOINT{i}' for arm in ('LARM', 'RARM') for i in range(6)]


def build_targets(initial, arm, plan, urdf, minimum_poses=6):
    allowed = {'CHEST_JOINT0'} | {f'{arm.upper()}_JOINT{i}' for i in range(6)}
    names = [name.replace('{ARM}', arm.upper()) for name in plan['offset_joints']]
    if len(names) != len(set(names)) or not set(names) <= allowed:
        raise ValueError('Offsets may change only the waist and selected arm')
    offsets = np.asarray(plan['offsets'], dtype=float)
    if offsets.ndim != 2 or offsets.shape[1] != len(names) or len(offsets) < minimum_poses:
        raise ValueError(f'Provide at least {minimum_poses} pose offsets, matching offset_joints')
    if not np.isfinite(offsets).all() or np.max(np.abs(offsets)) > 0.6:
        raise ValueError('Offsets must be finite and within +/-0.6 rad of the start')
    initial = np.asarray(initial, dtype=float)
    if initial.shape != (15,) or not np.isfinite(initial).all():
        raise ValueError('Initial fullbody configuration must contain 15 finite positions')
    targets = np.tile(initial, (len(offsets), 1))
    targets[:, [JOINTS.index(name) for name in names]] += offsets
    limits = {joint.attrib['name']: joint.find('limit') for joint in ET.parse(urdf).findall('joint')}
    velocities = []
    for index, name in enumerate(JOINTS):
        limit = limits[name]
        low, high = float(limit.attrib['lower']), float(limit.attrib['upper'])
        values = np.r_[initial[index], targets[:, index]]
        if np.any(values < low) or np.any(values > high):
            raise ValueError(f'Pose plan exceeds URDF limits for {name}; reposition before retrying')
        velocities.append(float(limit.attrib['velocity']))
    return targets, np.asarray(velocities)


class CalibrationMotion(Node):
    def __init__(self):
        super().__init__('ft_calibration_motion')
        defaults = {
            'arm': 'rarm', 'action_name': '/fullbody_controller/follow_joint_trajectory_action',
            'joint_states_topic': '/joint_states', 'identification_node': '/rarm_ft_identification',
            'poses_file': '', 'urdf_file': '', 'move_duration': 5.0,
            'settle_time': 4.0, 'settle_timeout': 15.0, 'position_tolerance': 0.02,
            'stationary_tolerance': 0.003, 'freshness_timeout': 0.5,
            'startup_timeout': 30.0, 'capture_timeout': 20.0, 'max_joint_speed': 0.15,
            'verify_only': False, 'candidate_file': '',
            'install_file': '', 'sensor_frame': '', 'base_frame': 'WAIST',
            'compensated_topic': '', 'verify_mean_fx_limit': 0.30, 'verify_p95_fx_limit': 0.60,
            'known_payload_mass_kg': 0.0, 'known_mass_relative_tolerance': 0.1,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        if self.p['arm'] not in ('rarm', 'larm'):
            raise ValueError('arm must be rarm or larm')
        for key in ('move_duration', 'settle_time', 'settle_timeout', 'position_tolerance',
                    'stationary_tolerance', 'freshness_timeout', 'startup_timeout',
                    'capture_timeout', 'max_joint_speed'):
            if not np.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        self.states = {}
        self.goal_handle = None
        self.pending_goal = None
        self.ft_samples = deque(maxlen=50000)
        self.wrist_samples = deque(maxlen=20000)
        self.wrist_names = tuple(f'{self.p["arm"].upper()}_JOINT{i}' for i in (4, 5))
        self.validation_report = None
        self.monitor_wrench = False
        for key in ('verify_mean_fx_limit', 'verify_p95_fx_limit', 'known_mass_relative_tolerance'):
            if not np.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(f'{key} must be finite and positive')
        if not all(self.p[key] for key in ('candidate_file', 'compensated_topic', 'sensor_frame')):
            raise ValueError('Verification requires a candidate file, wrench topic and sensor frame')
        if not np.isfinite(self.p['known_payload_mass_kg']) or self.p['known_payload_mass_kg'] < 0:
            raise ValueError('known_payload_mass_kg must be finite and nonnegative')
        candidate_path = Path(self.p['candidate_file']).expanduser().resolve()
        if self.p['install_file'] and candidate_path == Path(self.p['install_file']).expanduser().resolve():
            raise ValueError('Candidate and installed calibration paths must be different')
        self.report_path = candidate_path.with_suffix('.validation.yaml')
        self.create_subscription(WrenchStamped, self.p['compensated_topic'], self.on_wrench,
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, self.p['joint_states_topic'], self.on_joints,
                                 qos_profile_sensor_data)
        self.action = ActionClient(self, FollowJointTrajectory, self.p['action_name'])
        prefix = self.p['identification_node'].rstrip('/')
        self.service_clients = {key: self.create_client(Trigger, f'{prefix}/{key}')
                         for key in ('capture', 'status', 'solve')}

    def on_joints(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds*1e-9
        if age < -0.1 or age > self.p['freshness_timeout']:
            return
        now = time.monotonic()
        for name, value in zip(msg.name, msg.position):
            if name in JOINTS and np.isfinite(value):
                self.states[name] = (value, now)
        if (all(name in self.states and self.states[name][1] == now for name in self.wrist_names)
                and (not self.wrist_samples or stamp.nanoseconds > self.wrist_samples[-1][1])):
            self.wrist_samples.append((now, stamp.nanoseconds, [self.states[name][0] for name in self.wrist_names]))

    def positions(self):
        if self.count_publishers('/fullbody_controller/command'):
            raise RuntimeError('Another fullbody command publisher is running; stop teleoperation/admittance first')
        now = time.monotonic()
        if any(name not in self.states or now-self.states[name][1] > self.p['freshness_timeout']
               for name in JOINTS):
            raise RuntimeError('Missing or stale fullbody joint feedback')
        if self.monitor_wrench:
            if not self.ft_samples or now - self.ft_samples[-1][0] >= 0.25:
                raise RuntimeError('Compensated wrench stream paused during verification')
            wrench = np.abs(self.ft_samples[-1][2])
            if max(wrench[:3]) >= FORCE_LIMIT_N or max(wrench[3:]) >= TORQUE_LIMIT_NM:
                raise RuntimeError('Compensated wrench exceeded the transport envelope')
        return np.array([self.states[name][0] for name in JOINTS])

    def on_wrench(self, msg):
        wrench = msg.wrench
        values = [wrench.force.x, wrench.force.y, wrench.force.z,
                  wrench.torque.x, wrench.torque.y, wrench.torque.z]
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if msg.header.frame_id == self.p['sensor_frame'] and -0.1 <= age < 0.25 and np.isfinite(values).all():
            if not self.ft_samples or stamp.nanoseconds > self.ft_samples[-1][1]:
                self.ft_samples.append((time.monotonic(), stamp.nanoseconds, values))

    def wait_future(self, future, timeout, monitor=False):
        deadline = time.monotonic()+timeout
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if monitor:
                self.positions()
            if time.monotonic() > deadline:
                raise RuntimeError('Timed out waiting for action/service response')
        if not rclpy.ok() or future.cancelled():
            raise RuntimeError('ROS shutdown or future cancelled')
        return future.result()

    def call(self, name, timeout=5.0):
        return self.wait_future(self.service_clients[name].call_async(Trigger.Request()), timeout)

    def settle(self, target):
        history = deque()
        deadline = time.monotonic()+self.p['settle_timeout']
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            now, positions = time.monotonic(), self.positions()
            if np.max(np.abs(positions-target)) > self.p['position_tolerance']:
                history.clear()
                continue
            history.append((now, positions))
            # Retain the endpoint preceding the requested window.
            while len(history) > 2 and history[1][0] < now-self.p['settle_time']:
                history.popleft()
            if now-history[0][0] >= self.p['settle_time']:
                if np.max(np.ptp([entry[1] for entry in history], axis=0)) <= self.p['stationary_tolerance']:
                    return
        raise RuntimeError('Robot did not reach a stationary target within settle_timeout')

    def move(self, target, velocities, requested_duration=None):
        current = self.positions()
        speed = np.minimum(velocities, self.p['max_joint_speed'])
        if np.any(speed <= 0):
            raise ValueError('URDF velocity limits must be positive')
        if requested_duration is None:
            requested_duration = self.p['move_duration']
        duration = max(requested_duration, float(np.max(2.0*np.abs(target-current)/speed)))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint()
        point.positions = target.tolist()
        point.velocities = [0.0]*len(JOINTS)
        point.time_from_start = Duration(seconds=duration).to_msg()
        goal.trajectory.points = [point]
        # Retain a late-accepted goal so a request timeout also cancels it.
        self.pending_goal = self.action.send_goal_async(goal)
        self.goal_handle = self.wait_future(self.pending_goal, 5.0, monitor=True)
        self.pending_goal = None
        if not self.goal_handle.accepted:
            self.goal_handle = None
            raise RuntimeError('Fullbody controller rejected the trajectory')
        result = self.wait_future(self.goal_handle.get_result_async(), duration+10.0, monitor=True)
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'Fullbody trajectory failed: {result.result.error_string}')
        self.goal_handle = None
        finished_at = time.monotonic()
        self.settle(target)
        return finished_at, duration

    def wrench_window(self, start, end):
        self.check_wrench_publisher()
        samples = [(t, values) for t, _, values in self.ft_samples if start <= t <= end]
        times = [start, *(t for t, _ in samples), end]
        if max(np.diff(times)) >= 0.25:
            raise RuntimeError('Compensated wrench stream paused during verification')
        return assess_wrench_window([values for _, values in samples])

    def check_wrench_publisher(self):
        topic = self.p['compensated_topic']
        endpoints = self.get_publishers_info_by_topic(topic)
        names = [endpoint.node_name for endpoint in endpoints]
        if names != [self.p['identification_node'].rsplit('/', 1)[-1]]:
            raise RuntimeError(f'Unexpected publishers on {topic}: {names}')

    def verify(self, initial):
        candidate = Path(self.p['candidate_file']).expanduser()
        calibration = load_calibration(candidate, self.p['sensor_frame'], self.p['base_frame'])
        self.settle(initial)
        self.check_wrench_publisher()
        end = time.monotonic()
        report = self.validation_report
        report['initial_stationary'] = self.wrench_window(end - min(1.0, self.p['settle_time'] / 2), end)
        self.monitor_wrench = True
        wrist = [JOINTS.index(f'{self.p["arm"].upper()}_JOINT{i}') for i in (4, 5)]
        targets = np.tile(initial, (3, 1))
        targets[:, wrist] += [[0.14, -0.17], [-0.16, 0.13], [0.0, 0.0]]
        plan = {'offset_joints': ['{ARM}_JOINT4', '{ARM}_JOINT5'],
                'offsets': (targets[:, wrist] - initial[wrist]).tolist()}
        targets, velocities = build_targets(initial, self.p['arm'], plan, self.p['urdf_file'], minimum_poses=3)
        report['mass_kg'] = float(calibration['mass'])
        if self.p['known_payload_mass_kg']:
            known_mass = self.p['known_payload_mass_kg']
            mass_error = abs(calibration['mass'] - known_mass) / known_mass
            report['mass_reference_check'] = {'known_mass_kg': known_mass, 'relative_error': float(mass_error),
                                              'limit': self.p['known_mass_relative_tolerance']}
            if mass_error > self.p['known_mass_relative_tolerance']:
                raise RuntimeError('Fitted payload mass disagrees with the measured reference mass')
        for target, requested_duration in zip(targets, (8.0, 5.0, 5.0)):
            start = time.monotonic()
            finished, duration = self.move(target, velocities, requested_duration)
            end = time.monotonic()
            motion = self.wrench_window(start, finished)
            speed = wrist_speed_metrics([(stamp, positions) for t, stamp, positions in self.wrist_samples
                                         if start <= t <= finished])
            # The position-based settle guard covered this entire window.
            stationary = self.wrench_window(end - min(1.0, self.p['settle_time'] / 2), end)
            last_crossing = max((t - finished for t, _, values in self.ft_samples
                                 if finished <= t <= end and abs(values[0]) > self.p['verify_p95_fx_limit']),
                                default=None)
            report['windows'].append({'wrist_target_rad': target[wrist].tolist(),
                                      'trajectory_duration_s': duration,
                                      'measured_wrist_speed': speed,
                                      'last_fx_threshold_crossing_after_goal_s': last_crossing,
                                      'during_motion': motion, 'after_settling': stationary})
        stationary_windows = [report['initial_stationary'], *(window['after_settling'] for window in report['windows'])]
        stationary_ok = all(static_window_passes(window, self.p['verify_mean_fx_limit'], self.p['verify_p95_fx_limit'])
                            for window in stationary_windows)
        motion_ok = all(within_transport_envelope(window['during_motion']) for window in report['windows'])
        if not stationary_ok or not motion_ok:
            raise RuntimeError('Compensated wrench exceeded acceptance limits')
        if self.p['install_file']:
            write_yaml_atomically(self.p['install_file'], calibration)
            report['installed_file'] = self.p['install_file']
        report['ready_for_stationary_engagement'] = True
        write_yaml_atomically(self.report_path, report)
        self.get_logger().info(f'Admittance calibration passed. Report: {self.report_path}')

    def run(self):
        self.validation_report = {
            'started_at_utc': datetime.now(timezone.utc).isoformat(),
            'arm': self.p['arm'], 'candidate': self.p['candidate_file'],
            'profile': 'stationary engagement after bounded wrist motion',
            'full_sensor_gain_and_cross_talk': 'not verified without independent reference wrenches',
            'inertia_tensor': 'not identified by this procedure',
            'mean_fx_limit_n': self.p['verify_mean_fx_limit'],
            'p95_fx_limit_n': self.p['verify_p95_fx_limit'],
            'joint_settle_time_s': self.p['settle_time'],
            'ready_for_stationary_engagement': False, 'windows': [],
        }
        write_yaml_atomically(self.report_path, self.validation_report)
        deadline = time.monotonic()+self.p['startup_timeout']
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if not self.action.server_is_ready() or not all(c.service_is_ready() for c in self.service_clients.values()):
                continue
            try:
                initial = self.positions()
            except RuntimeError:
                continue
            status = self.call('status')
            if status.success and status.message == 'idle':
                break
        else:
            raise RuntimeError('Startup requires fullbody action, joint states, FT data and timestamped TF')
        if self.p['verify_only']:
            self.verify(initial)
            return
        plan = yaml.safe_load(Path(self.p['poses_file']).read_text())
        targets, velocities = build_targets(initial, self.p['arm'], plan, self.p['urdf_file'])
        self.settle(initial)
        self.get_logger().info(f'Executing {len(targets)} poses via {self.p["action_name"]}; '
                               'head and opposite arm joint positions remain at their initial values')
        for index, target in enumerate(targets, 1):
            self.get_logger().info(f'Pose {index}/{len(targets)}: move, settle, capture')
            self.move(target, velocities)
            response = self.call('capture')
            if not response.success:
                raise RuntimeError(response.message)
            capture_deadline = time.monotonic()+self.p['capture_timeout']
            while time.monotonic() < capture_deadline:
                status = self.call('status')
                if np.max(np.abs(self.positions()-target)) > self.p['position_tolerance']:
                    raise RuntimeError('Robot left its target during capture')
                if status.success and status.message == 'done':
                    break
                if status.message != 'collecting':
                    raise RuntimeError(status.message)
                until = time.monotonic()+0.1
                while time.monotonic() < until:
                    rclpy.spin_once(self, timeout_sec=0.05)
            else:
                raise RuntimeError('Capture timed out')
        self.get_logger().info('Returning to starting configuration before fitting')
        self.move(initial, velocities)
        response = self.call('solve', timeout=10.0)
        if not response.success:
            raise RuntimeError(response.message)
        self.get_logger().info(response.message)
        self.verify(initial)

    def cancel(self):
        if self.pending_goal is not None and rclpy.ok():
            self.goal_handle = self.wait_future(self.pending_goal, 5.0)
            self.pending_goal = None
        if self.goal_handle is not None and self.goal_handle.accepted and rclpy.ok():
            response = self.wait_future(self.goal_handle.cancel_goal_async(), 5.0)
            if not response.goals_canceling:
                self.get_logger().error('Controller did not confirm cancellation; use the robot stop control')


def main(args=None):
    # Keep ROS alive long enough to request action cancellation on Ctrl-C/SIGTERM.
    def interrupted(signum, frame):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    lock = None
    result = 0
    try:
        ros_home = Path(os.environ.get('ROS_HOME') or Path.home() / '.ros').expanduser()
        directory = ros_home / 'nextage'
        directory.mkdir(parents=True, exist_ok=True)
        domain = rclpy.get_default_context().get_domain_id()
        lock = (directory / f'calibration-domain-{domain}.lock').open('a')
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f'Another local calibration is running in ROS domain {domain}') from exc
        node = CalibrationMotion()
        node.run()
    except (Exception, KeyboardInterrupt) as exc:
        result = 1
        if node is None:
            print(f'Calibration initialization failed: {exc}', file=sys.stderr)
        if node is not None:
            node.get_logger().error(f'Calibration stopped: {exc}. No further poses will be sent.')
            try:
                node.cancel()
            except Exception as cancel_error:
                node.get_logger().error(f'Cancellation failed: {cancel_error}')
            if node.validation_report is not None:
                node.validation_report['failure'] = str(exc) or type(exc).__name__
                try:
                    write_yaml_atomically(node.report_path, node.validation_report)
                except OSError as report_error:
                    node.get_logger().error(f'Could not write verification report: {report_error}')
    finally:
        if node is not None:
            node.destroy_node()
        if lock is not None:
            lock.close()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(result)


if __name__ == '__main__':
    main()
