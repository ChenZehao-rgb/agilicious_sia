#!/usr/bin/env python3
"""Explicit simulated receiver. Change parameters with ros2 param set /sim_rc ..."""
import time
import uuid
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from agi_ros2.msg import Authority


class SimRc(Node):
    def __init__(self):
        super().__init__('sim_rc')
        for name, value in dict(armed=False, auto_switch=False, kill=True, rc_link=True,
                                roll=1500, pitch=1500, throttle=1000, yaw=1500).items():
            self.declare_parameter(name, value)
        config = self.declare_parameter('runtime_config', '', ParameterDescriptor(read_only=True)).value
        topic = 'authority'
        if config:
            with Path(config).open() as stream:
                profile = yaml.safe_load(stream)
            if profile.get('mode') != 'sitl':
                raise ValueError('sim_rc requires a simulation profile')
            delay_test = profile['flight'].get('sitl_delay_test', False)
            self.set_parameters([Parameter('use_sim_time', value=delay_test)])
            if profile.get('state', {}).get('source', 'ros_ekf') != 'fc_fused' and not delay_test:
                topic = 'sitl/receiver_input'
        self.clock_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        self.session = 'sim_rc:' + uuid.uuid4().hex
        self.pub = self.create_publisher(Authority, topic, 1)
        # Parameter services use the default callback group. Keep the receiver
        # heartbeat runnable while a parameter request is being handled.
        self.heartbeat_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.02, self.tick, callback_group=self.heartbeat_group)

    def tick(self):
        aetr = [max(1000, min(2000, self.get_parameter(k).value)) for k in ('roll', 'pitch', 'throttle', 'yaw')]
        msg = Authority()
        msg.receiver_valid = True
        msg.session_id = self.session
        msg.clock_id = self.clock_id
        msg.rc_request_steady_time = msg.status_request_steady_time = time.monotonic()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.rc_stamp = msg.status_stamp = msg.header.stamp
        for name in ('armed', 'auto_switch', 'kill', 'rc_link'):
            setattr(msg, name, self.get_parameter(name).value)
        msg.arm_switch = msg.armed
        msg.manual_aetr = aetr
        self.pub.publish(msg)


if __name__ == '__main__':
    rclpy.init()
    node = SimRc()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
