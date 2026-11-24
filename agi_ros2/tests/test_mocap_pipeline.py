"""OptiTrack launch and ROS integration checks with synthetic sensors and a PTY."""

import math
import os
from pathlib import Path
import pty
import subprocess
import sys
import tempfile
import time
import unittest
import uuid

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from agi_ros2.msg import Authority, FusedState, Health, NavigationUpdate, OutputStatus

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / 'agi_ros2/config/hardware.yaml'
BIN = Path(os.environ.get('AGI_TEST_BIN', ROOT / 'install/agi_ros2/lib/agi_ros2'))
sys.path.insert(0, str(ROOT / 'agi_ros2/launch'))
import runtime_launch


class LaunchTest(unittest.TestCase):
    def nodes(self, mode, source, **overrides):
        context = LaunchContext()
        context.launch_configurations.update(runtime_launch.DEFAULTS, mode=mode, state_source=source, record_bag='false')
        context.launch_configurations.update(overrides)
        return {action.node_executable: evaluate_parameters(context, action._Node__parameters)[0]
                for action in runtime_launch.assemble(context) if isinstance(action, Node)}

    def test_source_selection(self):
        mocap = self.nodes('hardware', 'mocap', mocap_topic='/camera/pose')
        self.assertIn('state_fusion_node', mocap)
        self.assertNotIn('gnss_adapter.py', mocap)
        self.assertNotIn('static_transform_publisher', mocap)
        for name in ('state_fusion_node', 'control_node', 'command_output_node', 'mavlink_sensor_node'):
            action = mocap[name]
            key = 'state_source' if name == 'mavlink_sensor_node' else 'navigation_source'
            self.assertEqual(action[key], 'mocap')
        self.assertEqual(mocap['state_fusion_node']['mocap_topic'], '/camera/pose')
        self.assertGreater(mocap['state_fusion_node']['imu_initialization_duration'], 1000 / 300)
        self.assertIn('fc_state_adapter_node', self.nodes('hardware', ''))
        self.assertEqual(self.nodes('hardware', 'gnss').keys(), self.nodes('hardware', 'ros_ekf').keys())
        self.assertIn('gnss_adapter.py', self.nodes('hardware', 'gnss'))
        self.assertIn('fc_state_adapter_node', self.nodes('sitl', 'fc_fused'))
        self.assertIn('state_fusion_node', self.nodes('sitl', 'ros_ekf'))
        with self.assertRaises(ValueError):
            self.nodes('sitl', 'mocap')
        with self.assertRaises(ValueError):
            self.nodes('hardware', 'mocap', bench_fixed_gps='true')


class PipelineTest(unittest.TestCase):
    odometry = False

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.namespace = '/mocap_test_' + uuid.uuid4().hex
        self.node = rclpy.create_node('mocap_pipeline_test', namespace=self.namespace)
        self.addCleanup(self.node.destroy_node)
        self.master, slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, slave)
        os.set_blocking(self.master, False)
        self.clock_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.imu = self.node.create_publisher(Imu, 'sensors/imu', qos_profile_sensor_data)
        self.mocap = self.node.create_publisher(Odometry if self.odometry else PoseStamped, 'cm5/pose', qos_profile_sensor_data)
        self.authority = self.node.create_publisher(Authority, 'authority', 1)
        self.health = self.node.create_publisher(Health, 'health', 1)
        self.fused = self.update = self.output = self.last_pose = None
        self.node.create_subscription(FusedState, 'fused_state', self.on_state, 1)
        self.node.create_subscription(NavigationUpdate, 'fusion/navigation/update', self.on_update, qos_profile_sensor_data)
        self.node.create_subscription(OutputStatus, 'output_status', self.on_output, 1)
        self.armed = self.auto = False
        self.bytes_written = 0
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        format_params = dict(mocap_message_type='odometry', mocap_topic='cm5/pose') if self.odometry else {}
        self.start('state_fusion_node', navigation_diagnostics='true', imu_initialization_duration=0.4,
                   imu_initialization_samples=80, **format_params)
        self.start('control_node', shadow_only='false', geofence_min='[-10., -10., -10.]', geofence_max='[10., 10., 10.]')
        self.start('command_output_node', shadow_only='false', device=os.ttyname(slave))

    def start(self, name, **params):
        args = [str(BIN / name), '--ros-args', '-r', f'__ns:={self.namespace}']
        if name == 'state_fusion_node':
            args.extend(('-r', f'/cm5/pose:={self.namespace}/cm5/pose'))
        for key, value in dict(mode='hardware', navigation_source='mocap', runtime_config=PROFILE, **params).items():
            args.extend(('-p', f'{key}:={value}'))
        process = subprocess.Popen(args, stdout=self.log, stderr=self.log)
        self.addCleanup(self.stop, process)

    @staticmethod
    def stop(process):
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=5)

    def on_state(self, msg):
        self.fused = msg

    def on_update(self, msg):
        self.update = msg

    def on_output(self, msg):
        self.output = msg

    def drive(self, duration, motion=None, mocap='valid'):
        start = time.monotonic()
        next_observation = start
        next_imu = start
        while (steady := time.monotonic()) < start + duration:
            now = self.node.get_clock().now()
            x, y, z, vx, vy, vz, yaw, yaw_rate, ax, ay, az = motion(steady - start) if motion else (0.,) * 11
            c, s = math.cos(yaw), math.sin(yaw)
            if steady >= next_imu:
                next_imu = max(next_imu + 1 / 300, steady)
                imu = Imu()
                imu.header.frame_id, imu.header.stamp = 'base_link', now.to_msg()
                imu.linear_acceleration.x, imu.linear_acceleration.y = c * ax + s * ay, -s * ax + c * ay
                imu.linear_acceleration.z, imu.angular_velocity.z = az + 9.8066, yaw_rate
                self.imu.publish(imu)
            if steady >= next_observation:
                next_observation = max(next_observation + .01, steady)
                pose = Odometry() if self.odometry else PoseStamped()
                pose.header.frame_id, pose.header.stamp = ('odom' if self.odometry else 'world'), now.to_msg()
                coordinates = pose.pose.pose if self.odometry else pose.pose
                coordinates.position.x, coordinates.position.y, coordinates.position.z = x, y, z
                coordinates.orientation.w, coordinates.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
                if self.odometry:
                    pose.child_frame_id = 'base_link'
                    pose.twist.twist.linear.x, pose.twist.twist.linear.y = c * vx + s * vy, -s * vx + c * vy
                    pose.twist.twist.linear.z = vz
                    for index in (0, 7, 14, 35):
                        pose.pose.covariance[index] = .001
                    for index, variance in zip((0, 7, 14), (.002, .004, .006)):
                        pose.twist.covariance[index] = variance
                if mocap == 'valid':
                    self.last_pose = pose
                    self.mocap.publish(pose)
                elif mocap == 'bad':
                    coordinates.orientation.w = coordinates.orientation.z = 0.
                    self.mocap.publish(pose)
                elif mocap == 'repeat':
                    self.mocap.publish(self.last_pose)
                authority = Authority()
                authority.header.stamp = authority.rc_stamp = authority.status_stamp = now.to_msg()
                authority.rc_request_steady_time = authority.status_request_steady_time = steady
                authority.clock_id, authority.session_id = self.clock_id, 'test-receiver'
                authority.receiver_valid = authority.rc_link = True
                authority.armed = authority.arm_switch = self.armed
                authority.auto_switch = self.auto
                self.authority.publish(authority)
                health = Health()
                health.header.stamp = health.battery_stamp = now.to_msg()
                health.state_source = 'mocap'
                health.battery_voltage = 21.6
                health.fc_imu_ready = health.transport_healthy = health.thrust_mapping_ready = True
                if self.fused:
                    health.imu_ready = self.fused.imu_ready
                    health.estimator_ready = self.fused.estimator_ready
                    health.navigation_ready = self.fused.navigation_ready
                self.health.publish(health)
            try:
                self.bytes_written += len(os.read(self.master, 4096))
            except BlockingIOError:
                pass
            rclpy.spin_once(self.node, timeout_sec=.0005)

    def test_motion_and_timestamp_validation(self):
        if not self.odometry:
            self.drive(1.1, lambda t: (0., .5*t, 0., 0., .5, 0., 0., 0., 0., 0., 0.))
            self.assertIsNotNone(self.fused)
            self.assertFalse(self.fused.initialized)
        self.drive(1.6)
        self.assertIsNotNone(self.fused)
        self.assertTrue(self.fused.navigation_ready, self.fused.readiness_reason)
        self.assertEqual((self.fused.state_source, self.fused.navigation_source), ('mocap', 'mocap'))
        self.assertEqual(self.fused.fix_type, 0)
        self.assertFalse(self.fused.rtk_fixed)

        self.drive(1., lambda t: (0., 0., 0., 0., 0., 0., math.pi / 2 * t, math.pi / 2, 0., 0., 0.))
        self.drive(1., lambda t: (.2 * t*t, .3 * t*t, .1 * t*t, .4*t, .6*t, .2*t, math.pi / 2, 0., .4, .6, .2))
        self.assertTrue(self.fused.navigation_ready, self.fused.readiness_reason)
        for actual, expected in zip((self.fused.position.x, self.fused.position.y, self.fused.position.z), (.2, .3, .1)):
            self.assertAlmostEqual(actual, expected, delta=.025)
        self.assertAlmostEqual(self.fused.orientation.z, math.sqrt(.5), delta=.02)
        self.assertEqual(self.update.observation_type, 'mocap')
        self.assertAlmostEqual(self.update.observation_delay, .05)
        if self.odometry:
            self.assertAlmostEqual(self.update.measurement[4], .6, delta=.05)
            self.assertAlmostEqual(self.update.measurement_covariance[3 * 7 + 3], .004)
            self.assertAlmostEqual(self.update.measurement_covariance[4 * 7 + 4], .002)
        else:
            for actual, expected in zip((self.fused.velocity.x, self.fused.velocity.y, self.fused.velocity.z), (.4, .6, .2)):
                self.assertAlmostEqual(actual, expected, delta=.06)
            self.assertTrue(math.isnan(self.update.measurement[4]))
            self.assertEqual(self.fused.velocity_accepted_stamp, Time())
            self.assertEqual(self.update.rejected_groups, 0)

        self.drive(.08, mocap='off')
        last_sample = self.fused.navigation_sample_stamp
        last_accepted = self.fused.rtk_stamp
        future = self.node.get_clock().now().to_msg()
        future.sec += 1
        sec, nanosec = divmod(last_sample.sec * 10**9 + last_sample.nanosec + 1_000_000, 10**9)
        for stamp in (future, Time(sec=last_sample.sec - 1, nanosec=last_sample.nanosec), Time(sec=sec, nanosec=nanosec)):
            self.last_pose.header.stamp = stamp
            self.mocap.publish(self.last_pose)
        self.drive(.4, mocap='off')
        self.assertEqual(self.fused.navigation_sample_stamp, last_sample)
        self.assertEqual(self.fused.rtk_stamp, last_accepted)
        self.assertFalse(self.fused.navigation_ready)
        self.drive(.4, mocap='bad')
        self.assertFalse(self.fused.navigation_ready)
        self.assertIn('Invalid mocap', self.fused.readiness_reason)

    def test_stationary_mpc_override_revokes_and_requires_new_edge(self):
        self.drive(1.6)
        self.assertTrue(self.fused and self.fused.navigation_ready)
        self.armed = True
        self.drive(1.2)
        self.auto = True
        self.drive(.2)
        self.assertTrue(self.output.override_active, self.output.reason)
        self.assertGreater(self.bytes_written, 0)
        last_stamp = self.fused.navigation_sample_stamp
        self.drive(.45, mocap='repeat')
        self.assertEqual(self.fused.navigation_sample_stamp, last_stamp)
        self.assertFalse(self.fused.navigation_ready)
        self.assertFalse(self.output.override_active)
        self.drive(1.2)
        self.assertTrue(self.fused.navigation_ready, self.fused.readiness_reason)
        self.assertFalse(self.output.override_active)
        self.auto = False
        self.drive(.2)
        self.auto = True
        self.drive(.2)
        self.assertTrue(self.output.override_active, self.output.reason)
        self.drive(.15, mocap='bad')
        self.assertFalse(self.fused.navigation_ready)
        self.assertFalse(self.output.override_active)


class OdometryPipelineTest(PipelineTest):
    odometry = True


if __name__ == '__main__':
    unittest.main()
