'use strict';
const $ = id => document.getElementById(id);
const num = value => typeof value === 'number' && Number.isFinite(value);
const fmt = (value, digits = 2) => num(value) ? value.toFixed(digits) : '未知';
const map = L.map('map').setView([0, 0], 2); // Neutral global view, never a navigation origin.
map.attributionControl.setPrefix('Leaflet 1.9.4');
let snapshot = null, identity = null, centered = false, lastHTTP = 0, lastStateVersion = -1;
let httpFailure = null;
let airplane = null, originMarker = null, draftMarker = null, activeMarker = null, track = [];
let altitudeInitialized = false, mapWarning = '';
let positionRendered = false, lastReasons = '';
new ResizeObserver(() => map.invalidateSize({pan: false})).observe($('map'));
const trail = L.polyline([], {color: '#72b6ee', weight: 3}).addTo(map);
const draftRouteLayer = L.featureGroup().addTo(map);
const activeRouteLine = L.polyline([], {color: '#86e1ad', weight: 2, dashArray: '6 8'}).addTo(map);
let routeDraft = [], routeSelected = -1, routeDraftSignature = '';
const trajectoryEnabled = () => $('trajectory-enabled').checked;
const routeEnabled = () => $('route-enabled').checked;
const direction = L.polyline([], {color: '#86e1ad', weight: 2, dashArray: '6 8'}).addTo(map);
const latlng = position => [position.latitude, position.longitude];
const read = id => $(id).value.trim() === '' ? null : Number($(id).value);
function badge(id, text, fresh) { $(id).textContent = text; $(id).className = 'badge ' + (fresh ? 'good' : 'stale'); }
function data(topic) { return snapshot?.topics[topic]?.data; }
function age(topic) { return (snapshot?.topics[topic]?.age_s ?? Infinity) + (performance.now() - lastHTTP) / 1000; }
// Display stale annotations only; these are not flight acceptance gates.
function fresh(topic) { return age(topic) < (['fused_state', 'sensors/gps/global_position', 'sensors/fc/estimator_status'].includes(topic) ? 1 : 3); }
function positionTopic() { return snapshot?.position_source === 'gps_global' ? 'sensors/gps/global_position' : 'fused_state'; }
function positionFresh() {
  return !!snapshot?.position && fresh(positionTopic()) && (snapshot.position_source !== 'gps_global' || fresh('fused_state'));
}
let runtimeBusy = false;
// Remember only the display selection, never an action or a ROS connection.
try {
  const mode = sessionStorage.getItem('runtime-mode');
  if (['hardware', 'simulation'].includes(mode)) $('runtime-mode').value = mode;
} catch (_) {}
const runtimeLabels = {idle: '未启动', starting: '启动中', stopping: '结束中', stopped: '已结束', running: '运行中', failed: '失败', exited: '已退出'};
function renderRuntime() {
  const mode = $('runtime-mode').value, topic = `runtime/${mode}/status`;
  const items = data(topic)?.status || [];
  const values = item => Object.fromEntries((item?.values || []).map(v => [v.key, v.value]));
  const summary = values(items.find(item => item.name === 'summary'));
  const online = !httpFailure && fresh(topic) && summary.mode === mode;
  $('runtime-start').textContent = '一键启动' + (mode === 'hardware' ? '实机' : '仿真');
  $('runtime-start').disabled = runtimeBusy || !online || summary.can_start !== 'true';
  $('runtime-stop').disabled = runtimeBusy || !online || summary.can_stop !== 'true';
  $('runtime-shutdown').hidden = mode !== 'hardware';
  $('runtime-shutdown').disabled = runtimeBusy || !online || summary.can_shutdown !== 'true';
  $('runtime-shutdown-status').hidden = mode !== 'hardware';
  $('runtime-shutdown-status').className = 'detail ' +
    (['failed', 'unknown'].includes(summary.shutdown_state) ? 'runtime-failed' : '');
  $('runtime-shutdown-status').textContent = summary.shutdown_reason
    ? (online ? '' : '最后报告 / 未确认：') + summary.shutdown_reason +
      (summary.shutdown_log ? `\n关机日志：${summary.shutdown_log}` : '') : '';
  $('runtime-service').textContent = (online ? '启动服务在线' : '该模式服务未连接 · 未确认') +
    (summary.hostname ? ` · ${summary.hostname}` : '');
  $('runtime-service').title = summary.instance || '';
  $('runtime-state').textContent = (online ? '' : '最后报告 / 未确认：') + (runtimeLabels[summary.state] || '未确认');
  $('runtime-state').className = 'detail ' + (online && summary.state === 'running' ? 'runtime-running' : '');
  const names = mode === 'hardware' ? [['launch_realtime', '硬件入口']] : [['sitl', 'SITL'], ['flight', '控制链'], ['sim_rc', 'sim_rc']];
  $('runtime-processes').textContent = names.map(([name, label]) => {
    const entry = values(items.find(item => item.name === name));
    return `${label}：${runtimeLabels[entry.state] || '未知'}` + (entry.pid ? ` · PID ${entry.pid}` : '') +
      (entry.exit_code ? ` · 退出码 ${entry.exit_code}` : '');
  }).join('\n');
  $('runtime-log-paths').textContent = names.map(([name, label]) => {
    const entry = values(items.find(item => item.name === name));
    return `${label}：${entry.log || '尚无日志'}`;
  }).join('\n');
  $('runtime-reason').textContent = summary.reason || '';
  $('runtime-reason').className = 'detail ' + (summary.state === 'failed' ? 'runtime-failed' : '');
}
$('runtime-mode').onchange = () => {
  try { sessionStorage.setItem('runtime-mode', $('runtime-mode').value); } catch (_) {}
  $('runtime-request').textContent = ''; renderRuntime();
};
async function requestRuntime(action) {
  if ($('runtime-' + action).disabled) return;
  const mode = $('runtime-mode').value, label = {start: '启动', stop: '结束任务', shutdown: '关机'}[action];
  runtimeBusy = true; renderRuntime();
  $('runtime-request').textContent = `正在发送${label}请求…`;
  try {
    const response = await fetch('/api/runtime/' + action, {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({mode}), signal: AbortSignal.timeout(5000)});
    if (response.status === 404) {
      $('runtime-request').textContent = '地面后台尚未加载此接口，请重启 map_ui.py 并刷新页面；本次请求未执行';
      return;
    }
    const result = await response.json();
    $('runtime-request').textContent = response.ok ? result.message : (result.error || `${label}结果未确认`);
  } catch (_) { $('runtime-request').textContent = `${label}结果未确认；不自动重试，请查看执行端状态`; }
  finally { runtimeBusy = false; renderRuntime(); }
}
$('runtime-start').onclick = () => requestRuntime('start');
$('runtime-stop').onclick = () => requestRuntime('stop');
$('runtime-shutdown').onclick = () => requestRuntime('shutdown');
function marker(previous, point, color, label) {
  if (!point) { if (previous) map.removeLayer(previous); return null; }
  if (previous) { previous.setLatLng(latlng(point)); previous.setTooltipContent(label); return previous; }
  return L.circleMarker(latlng(point), {radius: 7, color, fillColor: color, fillOpacity: .75, weight: 2})
    .bindTooltip(label, {direction: 'top'}).addTo(map);
}
function draft() {
  const latitude = read('latitude'), longitude = read('longitude'), altitude_msl = read('altitude');
  return num(latitude) && Math.abs(latitude) <= 90 && num(longitude) && Math.abs(longitude) <= 180
    ? {latitude, longitude, altitude_msl} : null;
}
function updateDraft() {
  const target = draft(), position = snapshot?.position, origin = data('navigation/origin');
  if (routeEnabled() && routeSelected >= 0) routeDraft[routeSelected] = {latitude: read('latitude'), longitude: read('longitude'), altitude_msl: read('altitude')};
  renderDraftRoute();
  draftMarker = marker(draftMarker, routeEnabled() ? null : target, '#ffbc66', '待选目标');
  let relative = null, distance = null, delta = null;
  if (target && num(target.altitude_msl) && !snapshot?.mapping_error && origin) relative = target.altitude_msl - origin.altitude;
  if (target && position) {
    distance = map.distance(latlng(target), latlng(position));
    if (num(target.altitude_msl)) delta = target.altitude_msl - position.altitude_msl;
  }
  $('target-metrics').textContent = `相对原点高度 ${fmt(relative)} m\n水平距离 ${fmt(distance)} m · 高度差 ${fmt(delta)} m` +
    (position && !positionFresh() ? '\n依据最后位置（已过期）' : '');
}
function selectRoutePoint(index) {
  routeSelected = index;
  const point = routeDraft[index];
  if (point) for (const [id, key] of [['latitude', 'latitude'], ['longitude', 'longitude'], ['altitude', 'altitude_msl']]) {
    $(id).value = point[key] ?? '';
  }
  updateDraft();
}
function renderDraftRoute() {
  const signature = JSON.stringify([routeEnabled(), routeSelected, routeDraft]);
  if (signature === routeDraftSignature) return;
  routeDraftSignature = signature;
  draftRouteLayer.clearLayers();
  $('route-points').replaceChildren();
  if (!routeEnabled()) return;
  const positions = [];
  routeDraft.forEach((point, index) => {
    const button = document.createElement('button'); button.type = 'button';
    button.textContent = `${index + 1}. ${fmt(point.latitude, 7)}, ${fmt(point.longitude, 7)} · ${fmt(point.altitude_msl)} m MSL`;
    button.setAttribute('aria-pressed', String(index === routeSelected));
    button.onclick = () => selectRoutePoint(index);
    const item = document.createElement('li'); item.append(button); $('route-points').append(item);
    if (num(point.latitude) && Math.abs(point.latitude) <= 90 && num(point.longitude) && Math.abs(point.longitude) <= 180) {
      positions.push(latlng(point));
      L.circleMarker(latlng(point), {radius: index === routeSelected ? 8 : 5, color: '#ffbc66'})
        .bindTooltip(`待选 ${index + 1}`, {permanent: true, direction: 'top'}).addTo(draftRouteLayer);
    }
  });
  L.polyline(positions, {color: '#ffbc66', weight: 2}).addTo(draftRouteLayer);
}
async function loadTrajectories() {
  $('trajectory-refresh').disabled = true;
  $('trajectory-list-status').textContent = '正在读取控制端轨迹列表…';
  const selected = $('trajectory-file').value;
  try {
    const response = await fetch('/api/trajectories', {signal: AbortSignal.timeout(5000)});
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '轨迹列表读取失败');
    $('trajectory-file').replaceChildren();
    for (const name of result.filenames) {
      const option = document.createElement('option'); option.value = name; option.textContent = name;
      $('trajectory-file').append(option);
    }
    if (result.filenames.includes(selected)) $('trajectory-file').value = selected;
    $('trajectory-list-status').textContent = result.filenames.length ? `共 ${result.filenames.length} 条轨迹` : 'open_source 目录内没有 CSV';
  } catch (error) {
    $('trajectory-file').replaceChildren();
    $('trajectory-list-status').textContent = error.message;
  } finally { $('trajectory-refresh').disabled = false; }
}
$('trajectory-refresh').onclick = loadTrajectories;
$('trajectory-enabled').onchange = () => {
  if (trajectoryEnabled()) $('route-enabled').checked = false;
  $('trajectory-editor').hidden = !trajectoryEnabled();
  $('route-enabled').disabled = trajectoryEnabled();
  for (const id of ['latitude', 'longitude', 'altitude', 'current-altitude']) $(id).disabled = trajectoryEnabled();
  $('trajectory-file').required = trajectoryEnabled();
  $('route-enabled').onchange();
  if (trajectoryEnabled()) loadTrajectories();
};
$('route-enabled').onchange = () => {
  $('route-editor').hidden = !routeEnabled();
  $('execute').textContent = routeEnabled() ? '执行路线' : '执行目标';
  $('clear').textContent = routeEnabled() ? '清空待选路线' : '清除待选目标';
  if (routeEnabled() && routeSelected >= 0) selectRoutePoint(routeSelected); else updateDraft();
};
$('route-add').onclick = () => {
  const point = draft();
  if (!point || !num(point.altitude_msl)) { $('submission').textContent = '请先输入有效经纬度和海拔'; return; }
  routeDraft.push({...point}); selectRoutePoint(routeDraft.length - 1);
};
$('route-remove').onclick = () => {
  if (routeSelected >= 0) routeDraft.splice(routeSelected, 1);
  selectRoutePoint(routeDraft.length ? Math.min(routeSelected, routeDraft.length - 1) : -1);
};
for (const id of ['latitude', 'longitude', 'altitude']) $(id).addEventListener('input', () => {
  if (id === 'altitude') altitudeInitialized = true;
  updateDraft();
});
map.on('click', event => {
  if (mapSelection) { selectMapCorner(event.latlng); return; }
  if (trajectoryEnabled()) return;
  if (routeEnabled()) {
    routeDraft.push({latitude: Number(event.latlng.lat.toFixed(8)), longitude: Number(event.latlng.wrap().lng.toFixed(8)),
      altitude_msl: routeDraft.length ? routeDraft[routeDraft.length - 1].altitude_msl : read('altitude')});
    selectRoutePoint(routeDraft.length - 1); return;
  }
  $('latitude').value = event.latlng.lat.toFixed(8);
  $('longitude').value = event.latlng.wrap().lng.toFixed(8);
  updateDraft();
});
map.on('dragstart', () => { $('follow').checked = false; });
$('clear').onclick = () => {
  if (routeEnabled()) { routeDraft = []; routeSelected = -1; }
  for (const id of ['latitude', 'longitude', 'altitude']) $(id).value = '';
  altitudeInitialized = true;
  updateDraft();
};
$('current-altitude').onclick = () => {
  if (positionFresh()) {
    $('altitude').value = snapshot.position.altitude_msl.toFixed(3);
    altitudeInitialized = true;
    updateDraft();
  } else $('submission').textContent = '当前有效海拔未知或已过期';
};
$('locate').onclick = () => { if (snapshot?.position) map.setView(latlng(snapshot.position), Math.max(map.getZoom(), 17)); };
$('fit').onclick = () => {
  const points = [snapshot?.position, snapshot?.active_position, draft(), ...(snapshot?.active_route || []), ...(routeEnabled() ? routeDraft : [])].filter(p => p && num(p.latitude) && Math.abs(p.latitude) <= 90 && num(p.longitude) && Math.abs(p.longitude) <= 180).map(latlng);
  if (points.length) map.fitBounds(L.latLngBounds(points), {padding: [65, 65], maxZoom: 18});
};
$('goal-form').addEventListener('submit', async event => {
  event.preventDefault();
  if ($('execute').disabled) return;
  const target = draft();
  const isTrajectory = trajectoryEnabled();
  if (!isTrajectory && (!target || !num(target.altitude_msl))) return;
  if (isTrajectory && !$('trajectory-file').value) return;
  const isRoute = routeEnabled();
  if (isRoute && (!routeDraft.length || routeDraft.some(p => !num(p.latitude) || !num(p.longitude) || !num(p.altitude_msl)))) return;
  const payload = isTrajectory ? {filename: $('trajectory-file').value} : isRoute ? {mode: $('route-mode').value, points: routeDraft.map(p => ({...p}))} : target;
  $('execute').disabled = true;
  $('submission').textContent = '正在发送；结果未确认…';
  try {
    const response = await fetch(isTrajectory ? '/api/trajectory' : isRoute ? '/api/route' : '/api/goal', {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload), signal: AbortSignal.timeout(5000)});
    const result = await response.json();
    $('submission').textContent = response.ok ? `${result.message}\n` + (isTrajectory ? payload.filename : isRoute ? `${payload.points.length} 个航点 · ${payload.mode === 'smooth' ? '平滑' : '直线'}` : `${fmt(target.latitude, 8)}, ${fmt(target.longitude, 8)}, ${fmt(target.altitude_msl)} m MSL`)
      : (result.error || '发送结果未确认');
  } catch (_) { $('submission').textContent = '连接中断：发送结果未确认。请查看控制端全局反馈；不会自动重试。'; }
  finally { $('execute').disabled = false; }
});
$('pause').onclick = async () => {
  if ($('pause').disabled) return;
  $('pause').disabled = true;
  $('submission').textContent = '正在发送暂停请求；结果未确认…';
  try {
    const response = await fetch('/api/pause', {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: '{}', signal: AbortSignal.timeout(5000)});
    const result = await response.json();
    $('submission').textContent = response.ok ? result.message : (result.error || '暂停结果未确认');
  } catch (_) { $('submission').textContent = '连接中断：暂停结果未确认。请查看控制端全局反馈；不会自动重试。'; }
  finally { $('pause').disabled = false; }
};
let takeoffDraft = false, maneuverBusy = false;
$('takeoff-enabled').onchange = $('takeoff-height').oninput = () => { takeoffDraft = true; renderTelemetry(); };
$('takeoff-enabled').disabled = $('takeoff-height').disabled = false;

function renderManeuvers(goal, computation, state, authority, output, httpOK) {
  const session = goal && computation && goal.control_session_start === computation.control_session_start ? goal.control_session_start : null;
  const controlOnline = httpOK && fresh('computation_status');
  const feedbackCurrent = session !== null;
  const connected = controlOnline && feedbackCurrent && Object.hasOwn(goal, 'takeoff_height_m');
  const available = connected && !computation.shadow_only;
  if (connected && !takeoffDraft && !maneuverBusy) {
    $('takeoff-enabled').checked = goal.takeoff_enabled;
    $('takeoff-height').value = goal.takeoff_height_m > 0 ? goal.takeoff_height_m : '';
  }
  $('takeoff-enabled').disabled = $('takeoff-height').disabled = maneuverBusy;
  const height = read('takeoff-height');
  $('takeoff-apply').disabled = !available || maneuverBusy || !num(height) || height <= 0;
  const stateReady = fresh('fused_state') && state?.clock_id === goal?.clock_id && (state?.fc_state_valid || state?.initialized);
  const originHeight = goal?.arm_origin_valid && stateReady
    ? state.position.z - goal.arm_origin_enu.z : null;
  const takeoffState = !controlOnline ? '可先编辑设置，等待控制端上线后应用'
    : !feedbackCurrent ? '等待当前控制会话的起飞设置反馈'
    : !connected ? '遥测缺少起飞设置字段 · 检查控制端和地面站版本'
    : !available ? '影子模式 · 起飞设置暂不能应用'
    : !goal.takeoff_enabled ? '一键起飞未启用'
    : goal.takeoff_ready ? '起飞就绪 · 请用遥控器切 AUTO'
      : goal.arm_origin_valid ? '等待 AUTO 就绪' : '等待记录解锁位置';
  const receiverReady = fresh('authority') && authority?.receiver_valid && authority.rc_link && authority.armed &&
    authority.auto_switch && !authority.kill;
  const outputReady = fresh('output_status') && output?.override_active && output.control_session_start === session;
  $('land').disabled = !available || maneuverBusy || !stateReady || !goal?.arm_origin_valid ||
    !receiverReady || !outputReady || !computation?.hover_stable;
  let phase = '';
  if (available && stateReady && goal.active_valid && outputReady) {
    const stable = goal.active_phase === 3;
    if (goal.active_maneuver === 1) phase = stable ? '起飞完成 · 稳定悬停' : '起飞目标执行中';
    if (goal.active_maneuver === 2) {
      const returning = goal.active_waypoint_index + 1 < goal.active_route_enu.length;
      phase = returning ? '返航中 · 保持高度' : stable ? '终点悬停 · 等待遥控器上锁' : '下降至解锁点上方 0.30 m';
    }
  }
  $('takeoff-state').textContent = [takeoffState, takeoffDraft ? '有未应用的设置' : '', phase,
    num(originHeight) ? `融合高度 ${fmt(originHeight)} m（相对解锁点）` : '']
    .filter(Boolean).join('\n');
}

async function sendManeuver(path, payload) {
  maneuverBusy = true;
  $('maneuver-result').textContent = '等待控制端反馈…';
  renderTelemetry();
  try {
    const response = await fetch(path, {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload), signal: AbortSignal.timeout(3500)});
    const result = await response.json();
    if (result.status === 'applied') takeoffDraft = false;
    $('maneuver-result').textContent = result.message || result.error || '结果未确认';
  } catch (_) {
    $('maneuver-result').textContent = '连接中断，结果未确认。请查看控制端反馈。';
  } finally {
    maneuverBusy = false;
    renderTelemetry();
  }
}
$('takeoff-apply').onclick = () => {
  if (!$('takeoff-apply').disabled)
    sendManeuver('/api/takeoff', {enabled: $('takeoff-enabled').checked, height_m: read('takeoff-height')});
};
$('land').onclick = () => { if (!$('land').disabled) sendManeuver('/api/land', {}); };

function renderTelemetry() {
  renderRuntime();
  const state = data('fused_state'), authority = data('authority'), health = data('health'), output = data('output_status');
  const goal = data('goal_status'), computation = data('computation_status');
  const httpOK = lastHTTP > 0 && !httpFailure && performance.now() - lastHTTP < 1500;
  renderManeuvers(goal, computation, state, authority, output, httpOK);
  const fcHealth = data('sensors/fc/estimator_status');
  const magKnown = httpOK && fresh('sensors/fc/estimator_status') && fcHealth?.valid && fcHealth.clock_aligned &&
    fcHealth.version === 1 && !!(fcHealth.flags & 0x80);
  const magFresh = magKnown && !!(fcHealth.flags & 0x08);
  badge('mag-heading', magKnown ? (magFresh ? '磁航向 新鲜' : '磁航向 不新鲜') : '磁航向 未知', magFresh);
  const localSource = state?.state_source === 'mocap' ? '动捕' : state?.state_source === 'ros_ekf' ? 'ROS EKF' : '';
  const localReady = !!localSource && fresh('fused_state') && state.initialized && state.estimator_ready && state.navigation_ready;
  // A late browser timer is not evidence of a broken HTTP connection. Keep
  // transport failures separate from delayed rendering and stale ROS topics.
  badge('connection', httpFailure || (!lastHTTP ? 'UI 连接中' : !httpOK ? 'UI 在线 · 更新延迟' :
    positionFresh() ? 'UI 在线 · 位置更新中' : localReady ? 'UI 在线 · 本地状态更新中' :
    snapshot?.position ? 'UI 在线 · 位置未连接 / 过期' : 'UI 在线 · 状态已收到，位置无效'), httpOK && (positionFresh() || localReady));
  const prefix = topic => fresh(topic) ? '' : '过期 · ';
  const receiverKnown = !!authority && fresh('authority') && authority.receiver_valid;
  badge('authority', authority ? `${prefix('authority')}${receiverKnown
    ? `解锁请求 ${authority.arm_switch ? 'ON' : 'OFF'} / 实际解锁 ${authority.armed ? 'ON' : 'OFF'} / AUTO ${authority.auto_switch ? 'ON' : 'OFF'}`
    : '遥控证据无效 / 解锁状态未知'}` : '遥控 / 解锁状态未知', receiverKnown && authority.rc_link);
  badge('output', output ? `${prefix('output_status')}输出 ${output.override_active ? '接管中' : '未接管'}` : '输出 未知', !!output && fresh('output_status') && output.transport_healthy);
  badge('navigation', snapshot?.position_source === 'gps_global' ? 'GPS 位置 · 融合导航不可用' :
    !snapshot?.mapping_error && snapshot?.position ? `${prefix('fused_state')}FC 导航 / 原点有效` :
    localSource && fresh('fused_state') ? `${localSource} · ${localReady ? '本地导航就绪' : '本地导航未就绪'}` :
    '导航未知 · ' + (snapshot?.position_error || snapshot?.mapping_error || '位置无效'), positionFresh() || localReady);
  $('navigation').title = localSource && fresh('fused_state') ? state.readiness_reason || '' : snapshot?.mapping_error || '';
  badge('battery', health ? `${prefix('health')}电压 ${fmt(health.battery_voltage)} V` : '电压 未知', !!health && num(health.battery_voltage) && fresh('health'));
  const connected = fresh('fused_state') && fresh('computation_status') && httpOK;
  const phase = goal?.pause_active ? ['无在线目标', '减速中', '悬停收敛中', '已暂停，稳定悬停']
    : ['无在线目标', '跟踪目标 / 转向', '终点收敛', '稳定悬停'];
  const sessionMatches = !!goal && !!computation && goal.control_session_start === computation.control_session_start && goal.clock_id === state?.clock_id;
  const phaseConfirmed = connected && sessionMatches && (!goal.active_valid || snapshot.goal_matches_state);
  const initialAuto = !goal?.active_valid && computation?.trajectory_active;
  const intermediate = goal?.active_route_enu?.length && goal.active_waypoint_index + 1 < goal.active_route_enu.length;
  const phaseText = goal?.route_preparing ? '路线准备中 · 保持悬停' : initialAuto ? (computation.hover_stable ? '稳定悬停' : 'AUTO 控制中') : intermediate && goal.active_phase === 2 ? '航点收敛' : phase[goal?.active_phase] || '阶段未知';
  const phaseColor = initialAuto ? (computation.hover_stable ? 'hovering' : 'settling') : ['idle', 'tracking', 'settling', 'hovering'][goal?.active_phase];
  $('phase').textContent = `${phaseConfirmed ? '' : '未确认 · 最后报告：'}${phaseText}`;
  $('phase').className = 'phase ' + (phaseConfirmed ? phaseColor || 'unconfirmed' : 'unconfirmed');
  $('active-detail').textContent = goal?.active_valid ? `活动请求 #${goal.active_request_sequence}\nENU ${fmt(goal.active_enu.x)}, ${fmt(goal.active_enu.y)}, ${fmt(goal.active_enu.z)} m` +
    (!snapshot.goal_matches_state ? '\n会话未匹配；不显示旧目标坐标' : '') : initialAuto ? 'AUTO 参考已激活 · 尚无在线目标' : goal ? '当前快照无活动目标' : '活动目标未知';
  if (goal?.active_trajectory) {
    $('active-detail').textContent += `\nCSV ${goal.active_trajectory}` + (goal.active_phase === 3 ? '\n轨迹完成 · 稳定悬停，等待下一条指令' : '');
  }
  if (goal?.active_route_enu?.length) {
    $('active-detail').textContent += `\n${goal.active_route_mode === 1 ? '平滑' : '直线'}路线 · 航点 ${goal.active_waypoint_index + 1}/${goal.active_route_enu.length}` +
      (goal.active_phase === 3 ? '\n路线完成 · 最终稳定悬停' : goal.active_route_mode === 1 ? '\n进度依据参考过点时刻' : '');
  }
  if (goal?.request_sequence) {
    const requested = goal.request_source === 'go_to_geographic_position' ? goal.requested_geographic : goal.requested_enu;
    const values = goal.request_source === 'execute_trajectory' ? `CSV ${goal.requested_trajectory}` : goal.request_source === 'go_to_geographic_route' ? `${goal.requested_route?.points?.length || 0} 个航点 · ${goal.requested_route?.mode === 1 ? '平滑' : '直线'}路线` : goal.request_source === 'pause_hover' ? '暂停并悬停' : goal.request_source === 'go_to_geographic_position' ? `${fmt(requested.latitude, 8)}, ${fmt(requested.longitude, 8)}, ${fmt(requested.altitude_msl)} m MSL`
      : `${fmt(requested.x)}, ${fmt(requested.y)}, ${fmt(requested.z)} m (${goal.request_frame})`;
    const action = {takeoff: '一键起飞', land: '一键降落'}[goal.request_source];
    $('request').textContent = `#${goal.request_sequence} · ${['无请求', '待处理', '已接受', '已拒绝'][goal.request_state] || '未知'}\n${action ? action + ' · ' : ''}${values}\n${goal.request_reason}`;
  } else $('request').textContent = '尚无目标请求';
  const reasons = [['目标', goal?.active_reason], ['控制', computation?.reason], ['输出', output?.reason],
    ['最近故障', output?.last_fault], ['健康', health?.reason]]
    .flatMap(([label, value]) => (value || '').split(/[\r\n;；]+/).map(text => [label, text.trim()]).filter(([, text]) => text));
  const signature = JSON.stringify(reasons);
  if (signature !== lastReasons) {
    lastReasons = signature;
    $('reason').replaceChildren(...reasons.map(([label, text]) => {
      const item = document.createElement('li'); item.textContent = `${label}：${text}`; return item;
    }));
  }
  const labels = {'fused_state': '融合位置 / 姿态', 'sensors/gps/global_position': 'GPS 全局位置',
    'sensors/fc/estimator_status': 'FC 磁航向 / 估计状态', authority: '授权', health: '电池 / 健康',
    output_status: '输出', computation_status: '控制', 'navigation/origin': '原点快照', goal_status: '目标快照'};
  $('freshness').textContent = Object.entries(labels).map(([key, label]) => `${label}：${fmt(Number.isFinite(age(key)) ? age(key) : null, 1)} s` +
    (key === 'navigation/origin' || key === 'goal_status' ? ' · 保留型' : fresh(key) ? '' : ' · 未更新')).join('\n');
  if (airplane) airplane.getElement()?.classList.toggle('old', !positionFresh() || !httpOK);
}
function renderState() {
  checkTuningSession(snapshot);
  const key = JSON.stringify(snapshot.identity);
  if (key !== identity) {
    identity = key; track = []; trail.setLatLngs([]); lastStateVersion = -1;
    if (airplane) { map.removeLayer(airplane); airplane = null; }
  }
  const point = snapshot.position, origin = data('navigation/origin');
  originMarker = marker(originMarker, !snapshot.mapping_error ? origin : null, '#5ecce8', 'FC 导航原点');
  activeRouteLine.setLatLngs((snapshot.active_route || []).map(latlng));
  activeMarker = marker(activeMarker, snapshot.active_position, '#86e1ad', data('goal_status')?.pause_active ? '悬停点' : '已接受目标');
  direction.setLatLngs(point && snapshot.active_position ? [latlng(point), latlng(snapshot.active_position)] : []);
  if (point) {
    if (!airplane) airplane = L.marker(latlng(point), {icon: L.divIcon({className: 'aircraft', html: '<span>▲</span>', iconSize: [36, 36], iconAnchor: [18, 18]})}).addTo(map);
    airplane.setLatLng(latlng(point));
    const arrow = airplane.getElement()?.querySelector('span');
    if (arrow) { arrow.style.transform = `rotate(${snapshot.heading_deg ?? 0}deg)`; arrow.textContent = num(snapshot.heading_deg) ? '▲' : '●'; }
    const version = snapshot.topics[positionTopic()].version;
    if (version !== lastStateVersion) {
      lastStateVersion = version;
      track.push(latlng(point)); if (track.length > 2400) track.shift(); trail.setLatLngs(track);
      if (!centered) { map.setView(latlng(point), 17, {animate: false}); centered = true; }
      else if ($('follow').checked && positionFresh()) map.panTo(latlng(point), {animate: false});
    }
    if (!altitudeInitialized && positionFresh()) { $('altitude').value = point.altitude_msl.toFixed(3); altitudeInitialized = true; }
  }
  if (!positionRendered) { renderPosition(); positionRendered = true; }
  updateDraft(); renderTelemetry();
}
function renderPosition() {
  if (!snapshot) return;
  const point = snapshot.position;
  let text = '位置未知 · ' + (snapshot.position_error || snapshot.mapping_error || '非有限位置');
  if (point) {
    const source = snapshot.position_source === 'gps_global' ? 'GPS' : 'FC 融合';
    text = `${source} · ${fmt(point.latitude, 7)}, ${fmt(point.longitude, 7)} · MSL ${fmt(point.altitude_msl)} m · 相对原点 ${fmt(point.relative_height)} m · ${fmt(snapshot.speed_m_s)} m/s · 航向 ${fmt(snapshot.heading_deg, 1)}°` +
      (positionFresh() && !httpFailure && performance.now() - lastHTTP < 1500 ? '' : ' · 位置过期');
  }
  // Only the bottom-left text is throttled; markers and the trail stay live.
  if ($('position').textContent !== text) $('position').textContent = text;
}
async function poll() {
  const start = performance.now();
  let updated = false;
  try {
    const response = await fetch('/api/state', {cache: 'no-store', signal: AbortSignal.timeout(1500)});
    if (!response.ok) throw new Error('HTTP');
    snapshot = await response.json(); lastHTTP = performance.now(); httpFailure = null; updated = true;
  } catch (error) {
    httpFailure = error.name === 'TimeoutError' ? 'UI 请求超时' : error.name === 'TypeError' ? 'UI HTTP 中断' : 'UI 数据读取失败';
  }
  // Rendering exceptions must not be reported as network failures or stop polling.
  try { if (updated) renderState(); else renderTelemetry(); }
  finally {
    // One in-flight request. Nominal 20 Hz local rendering, independent of DDS relay rates.
    setTimeout(poll, Math.max(0, 50 - (performance.now() - start)));
  }
}
async function loadMap() {
  try {
    const info = await (await fetch('/api/map')).json();
    if (!info.available) { setMapStatus('地图 · 未加载', false); mapWarning = info.error; return; }
    const meta = info.metadata;
    setMapStatus('地图 · 本地栅格', true);
    $('map-summary').title = meta.name || '本地栅格地图';
    const options = {};
    for (const key of ['minzoom', 'maxzoom']) if (meta[key] !== undefined && num(Number(meta[key])) && Number(meta[key]) >= 0 && Number(meta[key]) <= 30) options[key === 'minzoom' ? 'minNativeZoom' : 'maxNativeZoom'] = Number(meta[key]);
    // Attribution is untrusted package metadata; render as text, never execute HTML.
    const attribution = document.createElement('span'); attribution.textContent = meta.attribution || '地图来源未提供';
    options.attribution = attribution.innerHTML;
    L.tileLayer('/tiles/{z}/{x}/{y}', {...options, maxZoom: 30}).on('tileerror', () => {
      setMapStatus('地图 · 瓦片缺失', false);
      mapWarning = '当前视野有缺失瓦片；底图覆盖不限制目标输入'; $('map-warning').textContent = mapWarning;
    }).addTo(map);
    if (meta.bounds) {
      const b = meta.bounds.split(',').map(Number);
      if (b.length === 4 && b.every(num) && b[0] >= -180 && b[2] <= 180 && b[1] >= -90 && b[3] <= 90 && b[0] < b[2] && b[1] < b[3] && !centered) map.fitBounds([[b[1], b[0]], [b[3], b[2]]]);
    }
  } catch (_) { mapWarning = '本机地图元数据读取失败'; setMapStatus('地图 · 加载失败', false); }
  finally { $('map-warning').textContent = mapWarning; }
}
setInterval(renderTelemetry, 250);
setInterval(renderPosition, 200);
poll();
