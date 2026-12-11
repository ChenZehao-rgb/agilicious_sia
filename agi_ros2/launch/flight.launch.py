"""Shared launch assembly for the two complete runtime profiles."""
import math
import os
from datetime import datetime
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


DEFAULTS = dict(state_source='', mocap_topic='', mode='sitl', runtime_config='', controller='', trajectory='', thrust_model='', thrust_table='',
                shadow_only='', diagnostic_only='', sitl_delay_test='', record_bag='', bag_output='',
                device='', baud='', mavlink_device='', mavlink_baud='', mavlink_enabled='',
                mavlink_gps_mode='', mavlink_altitude_source='', mavlink_imu_rate_hz='',
                mavlink_gps_rate_hz='', mavlink_attitude_rate_hz='', mavlink_baro_rate_hz='', altitude_source='',
                heading_confirmed='', heading_correction_rad='', fc_declination_applied='',
                aux_low='', aux_high='', params_dir='', pilot_config='', bridge_config='',
                gps_mode='', imu_rate_hz='', gps_rate_hz='', attitude_rate_hz='', baro_rate_hz='',
                bench_fixed_gps='', bench_gps_latitude='', bench_gps_longitude='', bench_gps_altitude_msl='')


def boolean(value):
    if isinstance(value, bool):
        return value
    if str(value).lower() not in ('true', 'false'):
        raise ValueError('expected true or false, got ' + str(value))
    return str(value).lower() == 'true'


def load_profile(mode, filename=''):
    if mode not in ('sitl', 'hardware'):
        raise ValueError('mode must be sitl or hardware')
    path = Path(filename) if filename else Path(__file__).resolve().parent.parent / 'config' / (
        'simulation.yaml' if mode == 'sitl' else 'hardware.yaml')
    path = path.resolve()
    with path.open() as stream:
        profile = yaml.safe_load(stream)
    if not isinstance(profile, dict) or profile.get('mode') != mode:
        raise ValueError('runtime_config mode must match mode: ' + str(path))
    for section in ('flight', 'pilot', 'bridge', 'fusion', 'output'):
        if not isinstance(profile.get(section), dict):
            raise ValueError('runtime_config requires mapping ' + section)
    return path, profile


def resolve_data_path(path, filename):
    if not filename:
        return ''
    value = Path(filename).expanduser()
    return str((value if value.is_absolute() else path.parent / value).resolve())


def selected_controller(profile, override=''):
    configuration = profile['pilot'].get('pipeline', {}).get('controller', {})
    if not isinstance(configuration, dict):
        raise ValueError('pilot.pipeline.controller must be a mapping')
    configured = configuration.get('type', '')
    if configured not in ('MPC', 'GEO'):
        raise ValueError('pilot.pipeline.controller.type must be MPC or GEO')
    selected = str(override).upper() if override else configured
    if selected not in ('MPC', 'GEO'):
        raise ValueError('controller must be MPC or GEO')
    if 'parameter_sets' in configuration:
        if 'parameters' in configuration or 'file' in configuration:
            raise ValueError('controller parameter_sets cannot be combined with parameters or file')
        sets = configuration['parameter_sets']
        if not isinstance(sets, dict) or not isinstance(sets.get(selected), dict) or not sets[selected]:
            raise ValueError('Missing controller parameter set: ' + selected)
        parameters = sets[selected]
        source = 'pilot.pipeline.controller.parameter_sets.' + selected
    else:
        if selected != configured:
            raise ValueError('Changing controller requires parameter_sets for the selected controller')
        if 'parameters' in configuration and 'file' in configuration:
            raise ValueError('controller parameters cannot be combined with file')
        parameters = configuration.get('parameters')
        if parameters is not None and not isinstance(parameters, dict):
            raise ValueError('controller parameters must be a mapping')
        if parameters is None and not configuration.get('file'):
            raise ValueError('controller requires parameter_sets, parameters or file')
        source = 'pilot.pipeline.controller.' + ('parameters' if parameters is not None else 'file')
    if selected == 'GEO' and parameters is not None and boolean(parameters.get('drag_compensation', False)):
        raise ValueError('GEO drag_compensation requires rotor RPM feedback unavailable in this ROS 2 pipeline')
    pipeline = profile['pilot']['pipeline']
    if any(pipeline.get(module, {}).get('type') != 'External' for module in ('estimator', 'bridge')):
        raise ValueError('Rate/thrust runtime requires External estimator and bridge')
    if pipeline.get('inner_controller', {}).get('type', 'None') != 'None':
        raise ValueError('Rate/thrust runtime does not support an inner controller')
    if profile['pilot'].get('guard', {}).get('type', 'None') != 'None':
        raise ValueError('Rate/thrust runtime does not support a guard')
    return selected, source


def checked_devices(output, mavlink):
    device, sensor_device = output.get('device', ''), mavlink.get('device', '')
    if not device or not sensor_device:
        raise ValueError('device and mavlink_device must be specified in hardware.yaml or launch arguments')
    same = os.path.realpath(device) == os.path.realpath(sensor_device)
    if os.path.exists(device) and os.path.exists(sensor_device):
        same = same or os.path.samefile(device, sensor_device)
    if same:
        raise ValueError('MSP and MAVLink must use different serial devices')


def checked_model(profile, controller=''):
    controller, _ = selected_controller(profile, controller)
    model = profile['pilot'].get('quadrotor', {})
    if not isinstance(model, dict):
        raise ValueError('pilot.quadrotor must contain the measured model')
    def finite(value):
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
    required = ('mass', 'thrust_max')
    invalid = [key for key in required
               if not finite(model.get(key)) or model[key] <= 0]
    if finite(model.get('mass')) and model['mass'] >= 100:
        invalid.append('mass')
    if (not finite(model.get('thrust_min')) or model['thrust_min'] < 0 or
            (finite(model.get('thrust_max')) and model['thrust_min'] >= model['thrust_max'])):
        invalid.append('thrust_min/max')
    def vector(key, size):
        value = model.get(key)
        return isinstance(value, list) and len(value) == size and all(finite(x) for x in value)
    if not vector('omega_max', 3) or any(x <= 0 for x in model['omega_max']):
        invalid.append('omega_max')
    if controller == 'MPC':
        if not vector('inertia', 3) or any(x <= 0 for x in model['inertia']):
            invalid.append('inertia')
        if not finite(model.get('kappa')) or model['kappa'] <= 0:
            invalid.append('kappa')
        if 'arm_length' in model:
            if not finite(model['arm_length']) or model['arm_length'] <= 0 or model.get('rotors_config') == 'plus':
                invalid.append('arm_length')
        elif 't_BM' in model:
            geometry = model['t_BM']
            if not (vector('t_BM', 12) or
                    (isinstance(geometry, list) and len(geometry) == 3 and
                     all(isinstance(row, list) and len(row) == 4 and all(finite(x) for x in row) for row in geometry))):
                invalid.append('t_BM')
        else:
            for key in ('tbm_fr', 'tbm_bl', 'tbm_br', 'tbm_fl'):
                if not vector(key, 3):
                    invalid.append(key)
        for key in ('aero_coeff_1', 'aero_coeff_3'):
            value = model.get(key, 0.0)
            if not ((finite(value) and value >= 0) or (vector(key, 3) and all(x >= 0 for x in value))):
                invalid.append(key)
        value = model.get('aero_coeff_h', 0.0)
        if not finite(value) or value < 0:
            invalid.append('aero_coeff_h')
    if invalid:
        raise ValueError('Missing or invalid measured pilot.quadrotor fields: ' + ', '.join(invalid) +
                         '; use diagnostic_only:=true before configuring the model')


def checked_thrust_mapping(flight, mode, path, shadow):
    model = flight.get('thrust_model', 'table')
    if model not in ('table', 'quadratic'):
        raise ValueError('flight.thrust_model must be table or quadratic')
    if model == 'table':
        table = resolve_data_path(path, flight.get('thrust_table', ''))
        if mode == 'hardware' and not shadow and not table:
            raise ValueError('Hardware output requires a measured flight.thrust_table; '
                             'use diagnostic_only:=true for sensor checks')
        return {'thrust_model': model, 'thrust_table': table}
    if mode != 'hardware':
        raise ValueError('flight.thrust_model=quadratic requires mode=hardware')
    quadratic = flight.get('thrust_quadratic')
    if not isinstance(quadratic, dict):
        raise ValueError('flight.thrust_quadratic must be a mapping with the selected airframe parameters')
    airframe = quadratic.get('airframe', 'small')
    if airframe not in ('small', 'big'):
        raise ValueError('flight.thrust_quadratic.airframe must be small or big')
    values = {'airframe': airframe}
    keys = ('a1_n', 'a2_n', 'a3_n') if airframe == 'small' else ()
    for key in keys + ('reference_voltage_v', 'voltage_exponent_p'):
        value = quadratic.get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
            raise ValueError('flight.thrust_quadratic.' + key + ' must be finite')
        values[key] = float(value)
    if values['reference_voltage_v'] <= 0:
        raise ValueError('flight.thrust_quadratic.reference_voltage_v must be positive')
    return {'thrust_model': model, 'thrust_table': '',
            **{'thrust_quadratic.' + key: value for key, value in values.items()}}


def assemble(context, forced_shadow=False, sensor_only=False, msp_only=False):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    if (forced_shadow or sensor_only or msp_only) and mode != 'hardware':
        raise ValueError('hardware diagnostic entrypoints require mode=hardware')
    for legacy in ('params_dir', 'pilot_config', 'bridge_config'):
        if arg(legacy):
            raise ValueError(legacy + ' is a legacy direct-node option; use runtime_config for the unified launch')
    path, profile = load_profile(mode, arg('runtime_config'))
    controller, controller_parameters = selected_controller(profile, arg('controller'))
    flight = dict(profile['flight'])
    for key in ('trajectory', 'thrust_model', 'thrust_table', 'bag_output'):
        if arg(key):
            flight[key] = arg(key)
    for key in ('shadow_only', 'diagnostic_only', 'sitl_delay_test', 'record_bag'):
        if arg(key):
            flight[key] = boolean(arg(key))
    if forced_shadow:
        if arg('shadow_only') and not boolean(arg('shadow_only')):
            raise ValueError('shadow.launch.py cannot enable hardware output')
        flight['shadow_only'] = True
    shadow = boolean(flight.get('shadow_only', False))
    diagnostic = boolean(flight.get('diagnostic_only', False))
    delay_test = boolean(flight.get('sitl_delay_test', False))
    if mode != 'sitl' and delay_test:
        raise ValueError('sitl_delay_test requires mode=sitl')
    if mode != 'hardware' and (shadow or diagnostic):
        raise ValueError('shadow and diagnostic modes require hardware mode')
    if mode == 'hardware' and arg('mavlink_enabled') and not boolean(arg('mavlink_enabled')):
        raise ValueError('The hardware profile requires MAVLink sensors')
    trajectory = resolve_data_path(path, flight.get('trajectory', ''))
    state = profile.get('state', {})
    state_source = arg('state_source') or state.get('source', 'ros_ekf')
    if state_source not in ('ros_ekf', 'fc_fused', 'gnss', 'mocap'):
        raise ValueError('state.source must be ros_ekf, fc_fused, gnss or mocap')
    mocap = state_source == 'mocap'
    if mode != 'hardware' and state_source == 'gnss':
        raise ValueError('gnss state source requires hardware mode')
    fc_fused = state_source == 'fc_fused'
    if delay_test and state_source != 'ros_ekf':
        raise ValueError('sitl_delay_test requires state.source=ros_ekf')
    sitl_mavlink = mode == 'sitl' and not (fc_fused or delay_test)
    if mode == 'sitl' and arg('mavlink_enabled'):
        if boolean(arg('mavlink_enabled')) != (fc_fused or sitl_mavlink):
            raise ValueError('SITL MAVLink is required except during sitl_delay_test')
    navigation_source = state_source if fc_fused or mocap else ('rtk' if mode == 'sitl' else 'gnss')
    common = dict(mode=mode, use_sim_time=delay_test, runtime_config=str(path),
                  controller=controller, navigation_source=navigation_source, sitl_delay_test=delay_test)
    if sitl_mavlink:
        common['sitl_mavlink_receiver'] = True
    output = dict(profile['output'])
    mavlink = dict(profile.get('mavlink', {}))
    mavlink['state_source'] = state_source if fc_fused or mocap else 'ros_ekf'
    if sitl_mavlink:
        mavlink.setdefault('device', f"tcp://{profile['bridge']['host']}:5762")
        mavlink.setdefault('imu_rate_hz', 250)
        mavlink['sitl_mavlink_receiver'] = True
    fusion = dict(profile['fusion'])
    if mocap:
        # All three nodes read the mocap window from state.mocap_observation_delay.
        # A ROS parameter override here would mask that value only for fusion.
        fusion.pop('observation_delay', None)
        if sitl_mavlink:
            fusion['mocap_message_type'] = 'pose'
            fusion['mocap_topic'] = state.get('mocap_topic', '/sensors/mocap/pose')
        if arg('mocap_topic'):
            fusion['mocap_topic'] = arg('mocap_topic')
    navigation = dict(profile.get('navigation', {}))
    evidence = dict(profile.get('evidence', {}))
    if arg('bench_fixed_gps'):
        mavlink['bench_fixed_gps'] = boolean(arg('bench_fixed_gps'))
    for name in ('bench_gps_latitude', 'bench_gps_longitude', 'bench_gps_altitude_msl'):
        if arg(name):
            mavlink[name] = float(arg(name))
    bench_fixed_gps = boolean(mavlink.get('bench_fixed_gps', False))
    if bench_fixed_gps and (mode != 'hardware' or msp_only or fc_fused or mocap):
        raise ValueError('bench_fixed_gps requires the hardware GNSS path or standalone sensors')
    for name in ('device', 'baud'):
        if arg(name):
            output[name] = int(arg(name)) if name == 'baud' else arg(name)
        if arg('mavlink_' + name):
            mavlink[name] = int(arg('mavlink_' + name)) if name == 'baud' else arg('mavlink_' + name)
    if sensor_only:
        # Keep the standalone sensor entrypoint's existing device/baud arguments.
        for name in ('device', 'baud', 'gps_mode', 'imu_rate_hz', 'gps_rate_hz', 'attitude_rate_hz', 'baro_rate_hz'):
            if arg(name):
                mavlink[name] = int(arg(name)) if name == 'baud' or name.endswith('_hz') else arg(name)
    for name in ('gps_mode', 'altitude_source', 'imu_rate_hz', 'gps_rate_hz', 'attitude_rate_hz', 'baro_rate_hz'):
        if arg('mavlink_' + name):
            mavlink[name] = int(arg('mavlink_' + name)) if name.endswith('_hz') else arg('mavlink_' + name)
    if arg('altitude_source'):
        mavlink['altitude_source'] = arg('altitude_source')
    if bench_fixed_gps:
        if mavlink.get('gps_mode') != 'gnss' or mavlink.get('altitude_source') != 'msl':
            raise ValueError('bench_fixed_gps requires gps_mode=gnss and altitude_source=msl')
        if mavlink.get('gps_rate_hz') != 10:
            raise ValueError('bench_fixed_gps requires gps_rate_hz=10')
        mavlink['attitude_rate_hz'] = max(10, mavlink.get('attitude_rate_hz', 0))
    for name in ('heading_confirmed', 'fc_declination_applied', 'heading_correction_rad'):
        if arg(name):
            navigation[name] = float(arg(name)) if name.endswith('_rad') else boolean(arg(name))
    for name in ('aux_low', 'aux_high'):
        if arg(name):
            evidence[name] = int(arg(name))
    if mode == 'hardware':
        if not sensor_only and not msp_only:
            checked_devices(output, mavlink)
        elif not (mavlink if sensor_only else output).get('device'):
            raise ValueError('The diagnostic serial device must be specified in hardware.yaml or launch arguments')
        if not sensor_only and not (fc_fused or mocap) and mavlink.get('gps_mode') != 'gnss':
            raise ValueError('The hardware profile requires gps_mode=gnss')
    elif fc_fused or sitl_mavlink:
        if not str(mavlink.get('device', '')).startswith('tcp://'):
            raise ValueError('SITL requires mavlink.device=tcp://IPv4:port')
    if not (diagnostic or sensor_only or msp_only):
        checked_model(profile, controller)
        thrust_mapping = checked_thrust_mapping(flight, mode, path, shadow)

    def node(executable, parameters):
        return Node(package='agi_ros2', executable=executable, output='screen', parameters=[parameters])

    processes = []
    if not (sensor_only or msp_only):
        if mocap or sitl_mavlink:
            imu_hz = mavlink.get('imu_rate_hz', 500)
            if imu_hz <= 0:
                raise ValueError('ROS fusion requires a positive MAVLink IMU rate')
        if mocap:
            # Fit the existing minimum sample count at the requested IMU rate, with room for jitter.
            fusion['imu_initialization_duration'] = max(
                fusion.get('imu_initialization_duration', 3.0), 1.2 * fusion.get('imu_initialization_samples', 1000) / imu_hz)
        if fc_fused:
            adapter_parameters = dict(common)
            if mode == 'sitl':
                delay_ms = state.get('sitl_xy_velocity_delay_ms', 0)
                if type(delay_ms) is not int or delay_ms < 0:
                    raise ValueError('state.sitl_xy_velocity_delay_ms must be a nonnegative integer')
                adapter_parameters['sitl_xy_velocity_delay_ms'] = delay_ms
            processes.append(node('fc_state_adapter_node', adapter_parameters))
        else:
            processes.append(node('state_fusion_node', {**fusion, **common}))
        if not diagnostic:
            processes.append(node('control_node', {**common, 'shadow_only': shadow, 'trajectory': trajectory}))
            processes.append(node('command_output_node', {
                **output, **common, **thrust_mapping, 'shadow_only': shadow}))
    if mode == 'hardware':
        if not msp_only:
            processes.append(node('mavlink_sensor_node', {**mavlink, 'use_sim_time': False}))
            if not (fc_fused or mocap):
                # Co-location is an unmeasured approximation; fusion has no barometer lever-arm model.
                processes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                                      name='baro_static_transform', output='screen', parameters=[{'use_sim_time': False}],
                                      arguments=['--x', '0', '--y', '0', '--z', '0',
                                                 '--roll', '0', '--pitch', '0', '--yaw', '0',
                                                 '--frame-id', 'base_link', '--child-frame-id', 'baro_link']))
        if not (sensor_only or msp_only or fc_fused or mocap):
            processes.append(node('gnss_adapter.py', {**navigation, 'use_sim_time': False}))
        if diagnostic or msp_only:
            processes.append(node('betaflight_msp_node', {**output, 'mode': 'monitor', 'use_sim_time': False}))
        if not sensor_only and not msp_only:
            processes.append(node('msp_evidence.py', {**evidence, 'runtime_config': str(path), 'use_sim_time': False}))
    elif fc_fused or sitl_mavlink:
        processes.append(node('mavlink_sensor_node', {**mavlink, 'use_sim_time': False}))
        if sitl_mavlink:
            processes.append(node('msp_evidence.py', {
                **evidence, 'runtime_config': str(path), 'use_sim_time': False, 'sitl_mavlink_receiver': True}))
    controller_model = 'single_rotor_thrust' if controller == 'MPC' else 'geometric_rate_thrust'
    actions = [LogInfo(msg=f'Runtime configuration: {path}; mode={mode}; navigation={navigation_source}; '
                           f'controller={controller}; controller_parameters={controller_parameters}; '
                           f'controller_model={controller_model}; '
                           f'reference={trajectory or "hover"}; shadow={shadow}; diagnostic={diagnostic}; '
                           f'bench_fixed_gps={bench_fixed_gps}' +
                           (' (synthetic navigation, props-off bench only)' if bench_fixed_gps else ''))] + processes
    if boolean(flight.get('record_bag', True)):
        # Resource diagnostics are observational; their exit must not stop flight components.
        actions.append(node('system_monitor.py', {'use_sim_time': False}))
        bag_output = resolve_data_path(path, flight.get('bag_output', ''))
        if not bag_output:
            bag_root = Path.home() / 'agi_bags'
            bag_root.mkdir(parents=True, exist_ok=True)
            sequence = 1
            # Use existing directory numbers rather than the possibly unsynchronized clock.
            for entry in bag_root.iterdir():
                prefix, separator, _ = entry.name.partition('_')
                if entry.is_dir() and separator and prefix.isdecimal():
                    sequence = max(sequence, int(prefix) + 1)
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            bag_output = str(bag_root / f'{sequence}_{mode}_{timestamp}')
        Path(bag_output).parent.mkdir(parents=True, exist_ok=True)
        command = ['ros2', 'bag', 'record', '--all', '--include-hidden-topics', '--output', bag_output]
        if delay_test:
            command.append('--use-sim-time')
        recorder = ExecuteProcess(cmd=command, output='screen')
        actions.append(recorder)
        processes.append(recorder)
    actions.extend(RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason='flight component exited'))])) for process in processes)
    return actions


def generate_launch_description(*, shadow=False, sensor_only=False, msp_only=False):
    defaults = dict(DEFAULTS)
    if shadow or sensor_only or msp_only:
        defaults['mode'] = 'hardware'
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] + [
        OpaqueFunction(function=lambda context: assemble(context, shadow, sensor_only, msp_only))])
