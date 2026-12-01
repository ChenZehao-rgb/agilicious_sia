#!/usr/bin/env python3
"""SITL FC launch wiring; builds actions without starting devices."""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'test'))
import test_runtime_config as existing
runtime = existing.runtime


class SitlFcLaunchTests(unittest.TestCase):
    def test_fc_chain_uses_host_time(self):
        helper = existing.RuntimeProfiles()
        nodes = helper.actions(mode='sitl', state_source='fc_fused')
        self.assertEqual(set(nodes), {'mavlink_sensor_node', 'fc_state_adapter_node',
                                     'control_node', 'command_output_node'})
        self.assertTrue(all(not params['use_sim_time'] for params in nodes.values()))
        self.assertEqual(nodes['mavlink_sensor_node']['device'], 'tcp://127.0.0.1:5762')
        self.assertEqual(nodes['fc_state_adapter_node']['sitl_xy_velocity_delay_ms'], 200)
        self.assertEqual(nodes['control_node']['navigation_source'], 'fc_fused')
        self.assertEqual(nodes['command_output_node']['mode'], 'sitl')

    def test_profile_selects_horizontal_velocity_delay(self):
        _, profile = runtime.load_profile('sitl')
        profile['state']['source'] = 'fc_fused'
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'simulation.yaml'
            for delay_ms in (0, 125, -1):
                with self.subTest(delay_ms=delay_ms):
                    profile['state']['sitl_xy_velocity_delay_ms'] = delay_ms
                    path.write_text(yaml.safe_dump(profile))
                    args = dict(mode='sitl', state_source='', runtime_config=str(path))
                    if delay_ms < 0:
                        with self.assertRaisesRegex(ValueError, 'sitl_xy_velocity_delay_ms'):
                            existing.RuntimeProfiles().actions(**args)
                    else:
                        nodes = existing.RuntimeProfiles().actions(**args)
                        self.assertEqual(nodes['fc_state_adapter_node']['sitl_xy_velocity_delay_ms'], delay_ms)
                        self.assertNotIn('sitl_xy_velocity_delay_ms', nodes['control_node'])

    def test_ros_fusion_uses_mavlink_and_udp(self):
        for source, navigation in (('ros_ekf', 'rtk'), ('mocap', 'mocap')):
            with self.subTest(source=source):
                nodes = existing.RuntimeProfiles().actions(mode='sitl', state_source=source)
                self.assertEqual(set(nodes), {'state_fusion_node', 'control_node', 'command_output_node',
                                              'mavlink_sensor_node', 'msp_evidence.py'})
                self.assertTrue(all(not params['use_sim_time'] for params in nodes.values()))
                self.assertEqual(nodes['mavlink_sensor_node']['state_source'], source)
                self.assertEqual(nodes['mavlink_sensor_node']['imu_rate_hz'], 250)
                self.assertNotIn('device', nodes['command_output_node'])
                for name in ('state_fusion_node', 'control_node', 'command_output_node'):
                    self.assertEqual(nodes[name]['navigation_source'], navigation)
                    self.assertTrue(nodes[name]['sitl_mavlink_receiver'])
                if source == 'mocap':
                    fusion = nodes['state_fusion_node']
                    self.assertEqual(fusion['mocap_topic'], '/sensors/mocap/pose')
                    self.assertEqual(fusion['mocap_message_type'], 'pose')
                    self.assertNotIn('observation_delay', fusion)

    def test_explicit_delay_experiment_retains_simulation_clock(self):
        nodes = existing.RuntimeProfiles().actions(mode='sitl', state_source='ros_ekf', sitl_delay_test='true')
        self.assertEqual(set(nodes), {'state_fusion_node', 'control_node', 'command_output_node'})
        self.assertTrue(all(params['use_sim_time'] for params in nodes.values()))

    def test_invalid_combinations_fail_before_launch(self):
        for args in (dict(sitl_delay_test='true'), dict(mavlink_device='/dev/ttyUSB0'),
                     dict(mavlink_enabled='false')):
            with self.subTest(args=args), self.assertRaises(ValueError):
                existing.RuntimeProfiles().actions(mode='sitl', state_source='fc_fused', **args)
        for args in (dict(sitl_delay_test='true'), dict(mavlink_device='/dev/ttyUSB0')):
            with self.subTest(args=args), self.assertRaises(ValueError):
                existing.RuntimeProfiles().actions(mode='sitl', state_source='mocap', **args)


if __name__ == '__main__':
    unittest.main()
