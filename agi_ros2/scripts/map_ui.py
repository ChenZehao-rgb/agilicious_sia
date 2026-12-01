#!/usr/bin/env python3
"""Local ground-computer HTTP UI. No device access, retries, or command queue."""
import argparse
from contextlib import closing
import json
import math
import mimetypes
import re
import sqlite3
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, unquote
from map_store import MapStore, estimate

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterType
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from std_msgs.msg import Empty
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from agi_ros2.srv import ExecuteTrajectory
from agi_ros2.msg import Authority, ComputationStatus, FcEstimatorStatus, FusedState, GeographicGoal, GeographicRoute, GlobalPositionInt, GoalStatus, Health, NavigationOrigin, OutputStatus


def f32(value):
    return struct.unpack('f', struct.pack('f', value))[0]


# Each operation before double promotion in fc_geographic.h is a float operation.
METERS_PER_DEGREE = f32(f32(f32(f32(111.3195) * 1000) * 100) / 10000000) * 10000000 * .01


def finite(*values):
    try:
        return all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in values)
    except OverflowError:
        return False


def clean_json(value):
    if isinstance(value, dict):
        return {key: clean_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean_json(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


TUNING_GROUPS = {
    'trajectory': ('go_to_pose_max_vel', 'go_to_pose_max_acc'),
    'mpc': ('Q_pos_x', 'Q_pos_y', 'Q_pos_z', 'Q_att_x', 'Q_att_y', 'Q_att_z',
            'Q_vel', 'R_collective_thrust', 'R_body_rates', 'exp_decay'),
}
TUNING_METADATA = ('mode', 'controller_type', 'clock_id', 'control_session_start')


def unique_json(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('重复字段: ' + key)
        result[key] = value
    return result


def tuning_patch(payload):
    if not isinstance(payload, dict) or set(payload) != {'group', 'values'}:
        raise ValueError('调参需要 group 和 values')
    group, values = payload['group'], payload['values']
    if not isinstance(group, str) or group not in TUNING_GROUPS or not isinstance(values, dict) or not values:
        raise ValueError('调参分组或参数无效')
    parameters = []
    for name, value in values.items():
        if name not in TUNING_GROUPS[group]:
            raise ValueError('未知参数: ' + name)
        if name == 'R_body_rates' or (name == 'Q_vel' and isinstance(value, list)):
            if not isinstance(value, list) or len(value) != 3 or not finite(*value) or min(value) < 0:
                raise ValueError(name + ' 需要三个有限非负数，顺序 x/y/z')
            value = [float(v) for v in value]
        else:
            if not finite(value) or value < 0 or (value == 0 and (group == 'trajectory' or name == 'exp_decay')):
                raise ValueError('参数数值无效: ' + name)
            value = float(value)
        parameters.append(Parameter(name, value=value).to_parameter_msg())
    return parameters


def mapping_error(state, origin):
    if not state:
        return '未收到地面站融合状态；检查控制链与 ground_station_telemetry 是否启动、DDS 是否互通'
    if state.get('state_source') != 'fc_fused':
        return '当前状态源不是 fc_fused，无法使用 FC 地理原点反算位置'
    if not state.get('fc_state_valid'):
        detail = state.get('readiness_reason') or '未提供原因'
        flags = state.get('fc_flags', 0)
        # Decode only an actual FC snapshot. An absent snapshot must not be
        # mistaken for positive evidence that the aircraft is disarmed.
        if flags & 0x80:
            conditions = []
            if not flags & 0x10:
                conditions.append('FC 未解锁')
            if not flags & 0x40:
                conditions.append('XY 融合未启用')
            if not flags & 1:
                conditions.append('XY 位置无效')
            if not flags & 2:
                conditions.append('Z 位置无效')
            if conditions:
                detail = '、'.join(conditions) + '；' + detail
        return 'FC 融合位置无效：' + detail
    if not origin or not origin['session_id'] or origin['session_id'] != state['navigation_session'] or \
            origin['fc_reset_counter'] != state['fc_reset_counter'] or not origin['fc_time_usec'] or \
            origin['fc_time_usec'] > state['fc_time_usec']:
        return 'FC origin session/reset/time mismatch'
    if origin['header']['frame_id'] != 'odom' or state['header']['frame_id'] != 'odom' or origin['altitude_reference'] != 'msl':
        return 'FC origin must use odom/MSL'
    if not origin['xy_valid'] or not origin['z_valid']:
        return 'FC GPS XY/MSL Z baseline unavailable'
    if not finite(origin['latitude'], origin['longitude'], origin['altitude'], origin['longitude_scale']) or \
            abs(origin['latitude']) > 90 or abs(origin['longitude']) > 180 or not 0 <= origin['longitude_scale'] <= 1:
        return 'invalid FC origin mapping'
    if origin['longitude_scale'] == 0:
        return 'longitude_scale is zero; longitude unknown'
    return None


def geographic_position(position, origin):
    """Inverse FC projection; caller checks mapping_error first. Zero is valid."""
    if not finite(position['x'], position['y'], position['z']):
        return None
    latitude = origin['latitude'] + position['y'] / METERS_PER_DEGREE
    longitude = (origin['longitude'] + position['x'] / (METERS_PER_DEGREE * origin['longitude_scale']) + 180) % 360 - 180
    altitude = origin['altitude'] + position['z']
    if not finite(latitude, longitude, altitude) or abs(latitude) > 90:
        return None
    return {'latitude': latitude, 'longitude': longitude, 'altitude_msl': altitude, 'relative_height': position['z']}


def gps_position_error(topics):
    """Display-only validity: message 33 itself carries no fix status."""
    packet = topics.get('sensors/gps/global_position')
    state_packet = topics.get('fused_state')
    if not packet:
        return '未收到 GPS 全局位置'
    if packet['age_s'] >= 1:
        return 'GPS 全局位置已过期'
    if not state_packet or state_packet['age_s'] >= 1:
        return 'GPS 定位状态未确认或已过期'
    gps, state = packet['data'], state_packet['data']
    if state['state_source'] != 'fc_fused' or not gps['source_session'] or \
            gps['source_session'] != state['navigation_session']:
        return 'GPS 定位状态会话不匹配'
    # Failure notifications can repeat old flags. Compare sender-side ROS sample
    # epochs, never steady clocks or wall clocks from different computers.
    stamp = lambda value: value['sec'] + value['nanosec'] * 1e-9
    health_time = stamp(state['covariance_stamp'])
    if not health_time or abs(stamp(gps['header']['stamp']) - health_time) >= 1:
        return 'GPS 定位状态未确认或已过期'
    if not state['fc_flags'] & 0x80:
        return 'GPS 定位状态未确认'
    if not state['fc_flags'] & 0x20:
        return 'GPS 未定位'
    if abs(gps['lat']) > 900000000 or abs(gps['lon']) > 1800000000:
        return 'GPS 经纬度越界'
    return None


def heading_degrees(q):
    if not finite(*q.values()):
        return None
    norm = math.hypot(*q.values())
    if not math.isfinite(norm) or norm == 0:
        return None
    x, y, z, w = (q[key] / norm for key in ('x', 'y', 'z', 'w'))
    heading = (90 - math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))) % 360
    return 0.0 if heading == 360.0 else heading


class MBTiles:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve() if path else None
        self.info = {'available': False, 'error': '未指定地图包；使用 --mbtiles 指定本机栅格 MBTiles'}
        if self.path:
            try:
                with closing(self.connect()) as db:
                    metadata = dict(db.execute('SELECT name, value FROM metadata'))
                    db.execute('SELECT zoom_level, tile_column, tile_row, tile_data FROM tiles LIMIT 1')
                if metadata.get('format', '').lower() not in ('png', 'jpg', 'jpeg', 'webp'):
                    raise ValueError('只支持 PNG/JPEG/WebP 栅格包；不支持 PBF 向量包或未知 format')
                self.info = {'available': True, 'metadata': metadata, 'error': None}
            except (sqlite3.Error, ValueError, OSError) as error:
                self.info = {'available': False, 'error': str(error)}

    def connect(self):
        return sqlite3.connect(self.path.as_uri() + '?mode=ro', uri=True)

    def tile(self, z, x, y):
        if not self.info['available']:
            return None
        if not 0 <= z <= 30 or not 0 <= x < 2**z or not 0 <= y < 2**z:
            raise ValueError('invalid XYZ tile coordinate')
        with closing(self.connect()) as db:
            row = db.execute('SELECT tile_data FROM tiles WHERE zoom_level=? AND tile_column=? AND tile_row=?',
                             (z, x, 2**z - 1 - y)).fetchone()
        if not row:
            return None
        data = bytes(row[0])
        if data.startswith(b'\x89PNG\r\n\x1a\n'):
            mime = 'image/png'
        elif data.startswith(b'\xff\xd8\xff'):
            mime = 'image/jpeg'
        elif data.startswith(b'RIFF') and data[8:12] == b'WEBP':
            mime = 'image/webp'
        else:
            raise ValueError('tile is not a supported raster image')
        return data, mime


class MapUI(Node):
    def __init__(self, **kwargs):
        super().__init__('map_ui', **kwargs)
        self.lock = threading.Lock()
        self.latest = {}
        self.version = 0
        self.trajectory_client = self.create_client(ExecuteTrajectory, 'flight_control/execute_trajectory')
        self.tuning_get_client = self.create_client(GetParameters, 'flight_control/get_runtime_parameters')
        self.tuning_set_client = self.create_client(SetParametersAtomically, 'flight_control/set_runtime_parameters')
        self.command_publisher = self.create_publisher(GeographicGoal, 'go_to_geographic_position',
                                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                durability=DurabilityPolicy.VOLATILE))
        self.route_publisher = self.create_publisher(GeographicRoute, 'go_to_geographic_route',
                                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                durability=DurabilityPolicy.VOLATILE))
        self.pause_publisher = self.create_publisher(Empty, 'pause_hover',
                                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                                durability=DurabilityPolicy.VOLATILE))
        runtime_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.land_publisher = self.create_publisher(Empty, 'land', runtime_qos)
        self.runtime_publishers = {}
        self.runtime_stop_publishers = {}
        for mode in ('hardware', 'simulation'):
            self.runtime_publishers[mode] = self.create_publisher(Empty, f'ground_station/runtime/{mode}/start', runtime_qos)
            self.runtime_stop_publishers[mode] = self.create_publisher(Empty, f'ground_station/runtime/{mode}/stop', runtime_qos)
            topic = f'runtime/{mode}/status'
            self.create_subscription(DiagnosticArray, 'ground_station/' + topic,
                                     lambda msg, key=topic: self.receive(key, msg), runtime_qos)
        self.runtime_shutdown_publisher = self.create_publisher(Empty, 'ground_station/runtime/hardware/shutdown', runtime_qos)
        topics = {'fused_state': FusedState, 'sensors/gps/global_position': GlobalPositionInt,
                  'sensors/fc/estimator_status': FcEstimatorStatus,
                  'authority': Authority, 'health': Health,
                  'output_status': OutputStatus, 'computation_status': ComputationStatus,
                  'navigation/origin': NavigationOrigin, 'goal_status': GoalStatus}
        for topic, msg_type in topics.items():
            retained = topic in ('navigation/origin', 'goal_status')
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE if retained else ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL if retained else DurabilityPolicy.VOLATILE)
            self.create_subscription(msg_type, 'ground_station/' + topic,
                                     lambda msg, key=topic: self.receive(key, msg), qos)

    def receive(self, topic, message):
        data = message_to_ordereddict(message)
        with self.lock:
            self.version += 1
            self.latest[topic] = {'data': data, 'received': time.monotonic(), 'version': self.version}

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            topics = {key: {'data': item['data'], 'age_s': now - item['received'], 'version': item['version']}
                      for key, item in self.latest.items()}
        state = topics.get('fused_state', {}).get('data')
        origin = topics.get('navigation/origin', {}).get('data')
        error = mapping_error(state, origin)
        position = geographic_position(state['position'], origin) if not error else None
        position_source = 'fc_fused' if position else None
        heading = heading_degrees(state['orientation']) if position else None
        velocity = state['velocity'].values() if position else ()
        speed = math.hypot(*velocity) if position and finite(*velocity) else None
        gps_error = gps_position_error(topics)
        if (not position or topics['fused_state']['age_s'] >= 1) and not gps_error:
            gps = topics['sensors/gps/global_position']['data']
            position = {'latitude': gps['lat'] * 1e-7, 'longitude': gps['lon'] * 1e-7,
                        'altitude_msl': gps['alt'] * .001, 'relative_height': None}
            position_source = 'gps_global'
            heading = gps['hdg'] * .01 if gps['hdg'] < 36000 else None
            speed = math.hypot(gps['vx'], gps['vy'], gps['vz']) * .01 \
                if all(value != 32767 for value in (gps['vx'], gps['vy'], gps['vz'])) else None
        goal = topics.get('goal_status', {}).get('data')
        computation = topics.get('computation_status', {}).get('data')
        active = None
        active_route = []
        # Remote boot ID is an identity, never compared with this computer's boot ID or clock.
        goal_matches = bool(state and goal and computation and goal['clock_id'] == state['clock_id'] and
                            goal['control_session_start'] == computation['control_session_start'] and
                            goal['active_fc_session'] == state['navigation_session'] and
                            goal['active_fc_reset_counter'] == state['fc_reset_counter'] and
                            goal['active_generation'] == state['reset_counter'])
        if not error and goal_matches and goal['active_valid']:
            active = geographic_position(goal['active_enu'], origin)
            active_route = [geographic_position(point, origin) for point in goal.get('active_route_enu', [])]
            if any(point is None for point in active_route):
                active_route = []
        identity = ([state['clock_id'], state['navigation_session'], state['fc_reset_counter'], state['reset_counter'],
                     origin['session_id'], origin['fc_reset_counter'],
                     origin['latitude'], origin['longitude'], origin['altitude'], origin['longitude_scale']]
                    if state and origin else None)
        if position_source == 'gps_global':
            identity = ['gps_global', gps['source_session']]
        elif identity:
            identity = ['fc_fused', identity]
        position_error = None if position else gps_error if 'sensors/gps/global_position' in topics else error
        return clean_json({'topics': topics, 'position': position, 'mapping_error': error,
                           'position_source': position_source, 'position_error': position_error,
                           'heading_deg': heading, 'speed_m_s': speed,
                           'active_position': active, 'active_route': active_route, 'goal_matches_state': goal_matches, 'identity': identity})

    def tuning_call(self, client, request):
        # HTTP worker waits without holding telemetry lock; the existing ROS spin
        # owns response handling. Never spin this node in a second executor.
        if not client.service_is_ready():
            raise ValueError('控制服务未连接，未发送请求')
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2):
            client.remove_pending_request(future)
            raise TimeoutError('结果未确认；可能已执行，不自动重试，请读取当前值核实')
        return future.result()

    def get_tuning(self):
        names = list(TUNING_METADATA) + list(TUNING_GROUPS['trajectory']) + list(TUNING_GROUPS['mpc'])
        response = self.tuning_call(self.tuning_get_client, GetParameters.Request(names=names))
        if len(response.values) != len(names):
            raise ValueError('控制端返回值不完整')
        values = {}
        for name, value in zip(names, response.values):
            values[name] = (list(value.double_array_value) if value.type == ParameterType.PARAMETER_DOUBLE_ARRAY
                            else Parameter.from_parameter_msg(ParameterMsg(name=name, value=value)).value)
        return {**{key: values[key] for key in TUNING_METADATA},
                **{group: {name: values[name] for name in fields} for group, fields in TUNING_GROUPS.items()}}

    def set_tuning(self, payload):
        parameters = tuning_patch(payload)
        response = self.tuning_call(self.tuning_set_client, SetParametersAtomically.Request(parameters=parameters))
        if not response.result.successful:
            return {'status': 'rejected', 'message': '未应用：' + response.result.reason}
        result = {'status': 'applied', 'message': '已确认应用'}
        try:
            result['current'] = self.get_tuning()
        except Exception:
            result['message'] = '已确认应用，回读未完成；请读取当前值核实'
        return result

    def set_takeoff(self, payload):
        if set(payload) != {'enabled', 'height_m'} or not isinstance(payload['enabled'], bool) or \
                not finite(payload['height_m']) or payload['height_m'] <= 0:
            raise ValueError('起飞设置需要布尔值 enabled 和有限正数 height_m')
        parameters = [Parameter('takeoff_enabled', value=payload['enabled']).to_parameter_msg(),
                      Parameter('takeoff_height_m', value=float(payload['height_m'])).to_parameter_msg()]
        response = self.tuning_call(self.tuning_set_client, SetParametersAtomically.Request(parameters=parameters))
        if not response.result.successful:
            return {'status': 'rejected', 'message': '未应用：' + response.result.reason}
        return {'status': 'applied', 'message': '起飞设置已应用'}

    def start_runtime(self, payload):
        return self.runtime_request(payload, 'start')

    def stop_runtime(self, payload):
        return self.runtime_request(payload, 'stop')

    def shutdown_runtime(self, payload):
        return self.runtime_request(payload, 'shutdown')

    def runtime_request(self, payload, action):
        label = {'start': '启动', 'stop': '结束任务', 'shutdown': '关机'}[action]
        if not isinstance(payload, dict) or set(payload) != {'mode'} or payload['mode'] not in ('hardware', 'simulation'):
            raise ValueError(label + '请求只接收 mode: hardware 或 simulation')
        mode = payload['mode']
        if action == 'shutdown' and mode != 'hardware':
            raise ValueError('关机仅支持实机模式')
        with self.lock:
            item = self.latest.get(f'runtime/{mode}/status')
            if not item or time.monotonic() - item['received'] >= 3:
                raise ValueError('该模式服务未连接；' + label + '结果未确认')
            if action == 'shutdown':
                self.runtime_shutdown_publisher.publish(Empty())
            else:
                publishers = self.runtime_publishers if action == 'start' else self.runtime_stop_publishers
                publishers[mode].publish(Empty())
        return {'status': 'sent', 'message': label + '请求已发送，等待执行端反馈'}

    def pause(self, payload):
        if not isinstance(payload, dict) or payload:
            raise ValueError('暂停请求只接收空 JSON 对象 {}')
        with self.lock:
            self.pause_publisher.publish(Empty())
        return {'status': 'sent', 'message': '暂停请求已发送，等待控制端处理'}

    def land(self, payload):
        if payload:
            raise ValueError('降落请求只接收空 JSON 对象 {}')
        with self.lock:
            self.land_publisher.publish(Empty())
        return {'status': 'sent', 'message': '降落请求已发送，等待控制端处理'}

    def trajectories(self):
        response = self.tuning_call(self.trajectory_client, ExecuteTrajectory.Request())
        if response.reason:
            raise ValueError(response.reason)
        return {'filenames': response.filenames}

    def submit_trajectory(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'filename'} or not isinstance(payload['filename'], str):
            raise ValueError('轨迹请求只接收 filename')
        name = payload['filename']
        if not name or Path(name).name != name or '/' in name or '\\' in name or not name.endswith('.csv'):
            raise ValueError('请选择 open_source 目录内的 CSV 文件名')
        response = self.tuning_call(self.trajectory_client, ExecuteTrajectory.Request(filename=name))
        return {'status': 'sent' if response.queued else 'rejected',
                'message': '轨迹加载请求已提交，等待控制端接受' if response.queued else '轨迹请求被拒绝：' + response.reason}

    def submit_route(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'mode', 'points'} or payload['mode'] not in ('straight', 'smooth'):
            raise ValueError('路线只接收 mode: straight/smooth 和 points')
        points = payload['points']
        if not isinstance(points, list) or not points:
            raise ValueError('路线至少需要一个航点')
        messages = []
        for point in points:
            if not isinstance(point, dict) or set(point) != {'latitude', 'longitude', 'altitude_msl'} or \
                    not finite(*point.values()) or abs(point['latitude']) > 90 or abs(point['longitude']) > 180:
                raise ValueError('每个航点必须包含有限 WGS84 经纬度和 MSL 海拔')
            messages.append(GeographicGoal(**{key: float(value) for key, value in point.items()}))
        message = GeographicRoute(mode=GeographicRoute.SMOOTH if payload['mode'] == 'smooth' else GeographicRoute.STRAIGHT,
                                  points=messages)
        with self.lock:
            self.route_publisher.publish(message)
        return {'status': 'sent', 'message': '路线已发送，等待控制端处理；结果未确认'}

    def submit(self, payload):
        if not isinstance(payload, dict) or set(payload) != {'latitude', 'longitude', 'altitude_msl'}:
            raise ValueError('只接收 latitude、longitude、altitude_msl')
        if not finite(*payload.values()) or abs(payload['latitude']) > 90 or abs(payload['longitude']) > 180:
            raise ValueError('目标必须是有限 WGS84 经纬度和 MSL 海拔')
        message = GeographicGoal(**{key: float(value) for key, value in payload.items()})
        # rclpy Publisher.publish is thread-safe. Serialize explicit HTTP submissions;
        # no Pilot calls, queues, timers, replay or application retries exist here.
        with self.lock:
            self.command_publisher.publish(message)
        return {'status': 'sent', 'message': '已发送 / 等待控制端处理；结果未确认', 'target': payload}


def web_directory():
    source = Path(__file__).resolve().parents[1] / 'web'
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('agi_ros2')) / 'web'


def make_server(node, tiles, host, port, maps=None):
    web = web_directory().resolve()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def respond(self, status, data, mime='application/json; charset=utf-8'):
            if not isinstance(data, bytes):
                data = json.dumps(clean_json(data), ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store' if mime.startswith('application/json') else 'no-cache')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' data: blob:; style-src 'self' 'unsafe-inline'; worker-src 'self' blob:; connect-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            path = unquote(urlsplit(self.path).path)
            if path == '/api/state':
                return self.respond(200, node.snapshot())
            if path == '/api/trajectories':
                try:
                    return self.respond(200, node.trajectories())
                except Exception as error:
                    return self.respond(503, {'error': '轨迹列表不可读取：' + str(error)})
            if path == '/api/tuning':
                try:
                    return self.respond(200, node.get_tuning())
                except Exception as error:
                    return self.respond(503, {'error': '参数不可读取：' + str(error)})
            if path == '/api/map':
                return self.respond(200, tiles.info)
            if path == '/api/maps':
                return self.respond(200, maps.status() if maps else {'legacy': True})
            if path.startswith('/maps/') and maps:
                try:
                    _, _, key, name = path.split('/', 3)
                    data, mime = maps.resource(key, name)
                    return self.respond(200, data, mime) if data is not None else self.respond(404, {'error': '离线地图未覆盖此处'})
                except (ValueError, OSError, sqlite3.Error) as error:
                    return self.respond(503, {'error': str(error)})
            tile_match = re.fullmatch(r'/tiles/(\d{1,2})/(\d{1,10})/(\d{1,10})', path)
            if tile_match:
                try:
                    tile = tiles.tile(*(int(x) for x in tile_match.groups()))
                    return self.respond(200, *tile) if tile else self.respond(404, {'error': '地图包或瓦片缺失'})
                except (ValueError, sqlite3.Error) as error:
                    return self.respond(400, {'error': str(error)})
            file = (web / ('index.html' if path == '/' else path.lstrip('/'))).resolve()
            if not file.is_relative_to(web) or not file.is_file():
                return self.respond(404, {'error': 'not found'})
            return self.respond(200, file.read_bytes(), mimetypes.guess_type(file.name)[0] or 'application/octet-stream')

        def do_POST(self):
            map_actions = ('estimate', 'download', 'resume', 'cancel', 'select')
            action = self.path.removeprefix('/api/maps/') if self.path.startswith('/api/maps/') else None
            settings = ('/api/tuning', '/api/takeoff')
            goals = ('/api/goal', '/api/route', '/api/trajectory', '/api/pause', '/api/land')
            if self.path not in settings + goals + ('/api/runtime/start', '/api/runtime/stop', '/api/runtime/shutdown') and (not maps or action not in map_actions):
                return self.respond(404, {'error': 'not found'})
            # JSON and same-origin only: an unrelated website cannot issue flight goals.
            origin = self.headers.get('Origin')
            if origin and origin != 'http://' + self.headers.get('Host', ''):
                return self.respond(403, {'error': 'cross-origin request denied'})
            if self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json':
                return self.respond(415, {'error': 'application/json required'})
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= (65536 if self.path == '/api/route' else 4096):
                    raise ValueError('invalid request length')
                self.connection.settimeout(3)
                data = json.loads(self.rfile.read(size),
                                  object_pairs_hook=unique_json if self.path in settings else dict)
                if not isinstance(data, dict):
                    raise ValueError('JSON object required')
                if self.path == '/api/tuning':
                    result = node.set_tuning(data)
                elif self.path == '/api/takeoff':
                    result = node.set_takeoff(data)
                elif self.path == '/api/land':
                    result = node.land(data)
                elif self.path == '/api/trajectory':
                    result = node.submit_trajectory(data)
                elif self.path == '/api/route':
                    result = node.submit_route(data)
                elif self.path == '/api/goal':
                    result = node.submit(data)
                elif self.path == '/api/pause':
                    result = node.pause(data)
                elif self.path == '/api/runtime/start':
                    result = node.start_runtime(data)
                elif self.path == '/api/runtime/stop':
                    result = node.stop_runtime(data)
                elif self.path == '/api/runtime/shutdown':
                    result = node.shutdown_runtime(data)
                elif action == 'estimate':
                    result = estimate(data.get('bounds'), data.get('maxzoom', 14))
                elif action in ('download', 'resume'):
                    result = maps.start(data)
                elif action == 'select':
                    result = maps.select(data.get('id', ''))
                else:
                    maps.cancel.set()
                    result = maps.status()
            except TimeoutError as error:
                if self.path in settings:
                    return self.respond(503, {'status': 'unconfirmed', 'message': str(error)})
                if self.path in ('/api/runtime/start', '/api/runtime/stop', '/api/runtime/shutdown'):
                    label = {'start': '启动', 'stop': '结束任务', 'shutdown': '关机'}[self.path.rsplit('/', 1)[1]]
                    return self.respond(503, {'error': label + '结果未确认；不自动重试'})
                if self.path == '/api/trajectory':
                    return self.respond(503, {'error': '轨迹请求结果未确认；不自动重试'})
                if self.path == '/api/pause':
                    return self.respond(503, {'error': '暂停结果未确认；不自动重试'})
                if self.path == '/api/land':
                    return self.respond(503, {'error': '降落结果未确认；不自动重试'})
                return self.respond(400, {'error': str(error)})
            except (ValueError, UnicodeError) as error:
                return self.respond(400, {'error': str(error)})
            except Exception:
                if self.path in settings:
                    return self.respond(503, {'status': 'unconfirmed', 'message': '结果未确认；不自动重试，请读取当前值核实'})
                if self.path in ('/api/runtime/start', '/api/runtime/stop', '/api/runtime/shutdown'):
                    label = {'start': '启动', 'stop': '结束任务', 'shutdown': '关机'}[self.path.rsplit('/', 1)[1]]
                    return self.respond(503, {'error': label + '结果未确认；不自动重试'})
                return self.respond(503, {'error': '发布结果未确认；不自动重试' if self.path in goals else '地图操作失败'})
            return self.respond(200 if self.path in settings else 202, result)

    return ThreadingHTTPServer((host, port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--mbtiles')
    parser.add_argument('--map-dir', default=str(Path.home() / '.local/share/agi_ros2/maps'), help='在线缓存及离线地图保存目录')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = MapUI()
    maps = None if args.mbtiles else MapStore(args.map_dir)
    server = make_server(node, MBTiles(args.mbtiles), args.host, args.port, maps)
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    print(f'Map UI: http://{args.host}:{server.server_port}', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        worker.join()
        if maps:
            maps.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
