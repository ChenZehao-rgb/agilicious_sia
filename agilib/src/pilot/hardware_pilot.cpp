#include "agilib/pilot/hardware_pilot.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>

#include "agilib/estimator/feedthrough/feedthrough_estimator.hpp"

namespace agi::hardware {
namespace {
bool insideFence(const Vector<3>& point, const Vector<3>& minimum, const Vector<3>& maximum) {
	return point.allFinite() && (minimum.array() < maximum.array()).all() && (point.array() >= minimum.array()).all() &&
	       (point.array() <= maximum.array()).all();
}

class CommandSink final : public BridgeBase {
public:
	explicit CommandSink(const TimeFunction& clock) : BridgeBase("Hardware command sink", clock, 0.0, 0, false, false) {}

protected:
	bool sendCommand(const Command& command, bool) override { return command.isRatesThrust() && command.collective_thrust >= 0; }
};
}  // namespace

HardwarePilot::HardwarePilot(const PilotParams& params, TimeFunction clock, TimeFunction steady_clock, NavigationPolicy policy,
                             double observation_delay, ReceiverPolicy receiver_policy)
        : _clock(std::move(clock)),
          _steady_clock(steady_clock ? std::move(steady_clock) : _clock),
          _navigation_policy(policy),
          _observation_delay(observation_delay),
          _receiver_policy(receiver_policy),
          _go_to_pose_max_vel(params.go_to_pose_max_vel_),
          _go_to_pose_max_acc(params.go_to_pose_max_acc_),
          _yaw_rate_max(params.quad_.omega_max_.z()),
          _brake_deceleration(params.brake_deceleration_),
          _start_land_speed(params.start_land_speed_),
          _owner(std::this_thread::get_id()),
          _reference(std::make_shared<CapturedReference>()),
          _gate(policy, observation_delay, receiver_policy) {
	const auto& cfg = params.pipeline_cfg_;
	if (!std::isfinite(_go_to_pose_max_vel) || _go_to_pose_max_vel <= 0)
		throw ParameterException("go_to_pose_max_vel must be finite and positive");
	if (!std::isfinite(_go_to_pose_max_acc) || _go_to_pose_max_acc <= 0)
		throw ParameterException("go_to_pose_max_acc must be finite and positive");
	// Check before constructing Pilot, whose general-purpose constructor may open devices.
	if (!_clock || !params.valid() || cfg.bridge_cfg.type != "External" || cfg.estimator_cfg.type != "External" ||
	    (cfg.outer_controller_cfg.type != "MPC" && cfg.outer_controller_cfg.type != "GEO") || cfg.sampler_cfg.type != "Time" ||
	    (!cfg.inner_controller_cfg.type.empty() && cfg.inner_controller_cfg.type != "None") ||
	    (!params.guard_cfg_.type.empty() && params.guard_cfg_.type != "None") || params.velocity_in_bodyframe_ ||
	    params.outerloop_divisor_ != 1 || !std::isfinite(params.dt_min_) || std::abs(params.dt_min_ - .01) > 1e-9) {
		throw ParameterException(
		        "HardwarePilot requires External estimator/bridge, MPC or GEO, Time, no inner controller/guard, "
		        "world velocity and dt=0.01");
	}
	if (policy == NavigationPolicy::FcFused && cfg.outer_controller_cfg.parameters["drag_compensation"].isDefined() &&
	    cfg.outer_controller_cfg.parameters["drag_compensation"].as<bool>())
		throw ParameterException("FC state has no measured acceleration; drag compensation must be disabled");
	_pilot = std::make_unique<Pilot>(params, _clock);
	if (!_pilot->registerExternalEstimator(std::make_shared<FeedthroughEstimator>(nullptr)))
		throw std::runtime_error("could not register fused-state handoff");
	_sink = std::make_shared<CommandSink>(_clock);
	if (!_pilot->registerExternalDebugBridge(_sink)) throw std::runtime_error("could not register command sink");
	_pilot->enable(false);
}

std::pair<double, double> HardwarePilot::getTrajectoryParameters() const {
	checkOwner();
	return {_go_to_pose_max_vel, _go_to_pose_max_acc};
}

bool HardwarePilot::setTrajectoryParameters(double max_velocity, double max_acceleration) {
	checkOwner();
	if (!std::isfinite(max_velocity) || max_velocity <= 0 || !std::isfinite(max_acceleration) || max_acceleration <= 0) return false;
	_go_to_pose_max_vel = max_velocity;
	_go_to_pose_max_acc = max_acceleration;
	return true;
}

std::shared_ptr<MpcController> HardwarePilot::getMpcController() {
	checkOwner();
	return _pilot->getMpcController();
}

bool HardwarePilot::setTrajectory(const SetpointVector& points) {
	checkOwner();
	if (_reference_active || points.size() < 2 || points.front().state.t != 0) return false;
	double previous = -1;
	for (const auto& point : points) {
		if (!point.state.valid() || !point.input.valid() || point.state.t <= previous) return false;
		previous = point.state.t;
	}
	_reference->setTrajectory(std::make_shared<SampledTrajectory>(points));
	return true;
}

void HardwarePilot::checkOwner() const {
	if (_owner != std::this_thread::get_id()) throw std::logic_error("HardwarePilot must have one control-thread owner");
}

void HardwarePilot::clearRoute() {
	_route = {};
	_preparing_route = {};
	_route_index = 0;
	_route_running = false;
	_reference->cancelSmoothPreparation();
}

bool HardwarePilot::startRouteLeg(const OnlineRoute& route, size_t index, double now, double velocity, double acceleration) {
	if (route.landing && index + 1 == route.points.size()) velocity = std::min(velocity, _start_land_speed);
	return _reference->goToPosition(route.points[index], now, velocity, acceleration, _yaw_rate_max, !route.landing);
}

std::string HardwarePilot::goalRejection(const QuadState& state, double now, bool internal) {
	if (!internal && (_reference->smoothPreparing() || _route_running)) return "route active/preparing";
	if (!_reference_active) return "AUTO reference inactive";
	if (_reference->movingAt(now)) return "trajectory moving";
	const auto hover = _reference->getSetpoint(state, now).state;
	if (!state.valid() || !hover.valid()) return "state/reference invalid";
	if (state.v.norm() > kHoverSpeed) return "not stable: speed > 0.2 m/s";
	if ((state.p - hover.p).norm() > kHoverPositionError) return "not stable: position error > 0.2 m";
	return {};
}

void HardwarePilot::reportOutputFault() {
	checkOwner();
	Evidence failed;
	failed.now = _steady_clock();
	_gate.update(failed);
	_previous_auto = true;
	_warm_cycles = 0;
	_reference_active = false;
	_reference->clearOnlineTarget();
	clearRoute();
	_online_moving = false;
	_reference_start = NAN;
	_shadow_low_seen = false;
}

ControlDecision HardwarePilot::tick(const QuadState& state, Evidence evidence, bool shadow_only, bool navigation_valid,
                                    bool computation_requested, const Vector<3>* go_to_position, bool pause_hover,
                                    const Vector<3>& fence_min, const Vector<3>& fence_max, const OnlineRoute* route,
                                    std::shared_ptr<SampledTrajectory> trajectory, const ArmRelativeRequest& arm_relative) {
	checkOwner();
	const bool was_preparing = _reference->smoothPreparing();
	if (_navigation_policy == NavigationPolicy::FcFused &&
	    (evidence.fc_session != _fc_session || evidence.fc_generation != _fc_generation ||
	     evidence.fc_reset_counter != _fc_reset_counter)) {
		reportOutputFault();
		if (evidence.fc_session != _fc_session || evidence.fc_reset_counter != _fc_reset_counter) _previous_fc_sample = NAN;
		_fc_session = evidence.fc_session;
		_fc_generation = evidence.fc_generation;
		_fc_reset_counter = evidence.fc_reset_counter;
	}
	const bool new_fc_sample = _navigation_policy != NavigationPolicy::FcFused || !std::isfinite(_previous_fc_sample) ||
	                           evidence.fc_sample_time > _previous_fc_sample;
	if (new_fc_sample) _previous_fc_sample = evidence.fc_sample_time;
	ControlDecision result;
	result.route_request_result = route != nullptr;
	const double now = _clock();
	evidence.now = _steady_clock();
	evidence.command_valid = false;
	evidence.command_time = NAN;
	evidence.solve_seconds = NAN;
	evidence.controller_warm = _warm_cycles >= 50;
	const bool cadence_ok =
	        !std::isfinite(_previous_tick) || (now > _previous_tick && (!evidence.timing_checks || now - _previous_tick <= .025));
	_previous_tick = now;
	const bool state_ok = (_navigation_policy != NavigationPolicy::FcFused || !SafetyGate::fcFailure(evidence)) && state.valid() &&
	                      SafetyGate::fresh(now, state.t, SafetyGate::kStateMaxAge, evidence.timing_checks) &&
	                      std::abs(state.q().norm() - 1.0) < 1e-3;
	result.state_valid = state_ok && cadence_ok && (!shadow_only || navigation_valid);
	const bool receiver_ok = !evidence.kill && !SafetyGate::receiverFailure(evidence, _receiver_policy);
	const bool compute_healthy =
	        shadow_only ? navigation_valid
	                    : SafetyGate::inputsHealthy(evidence, _navigation_policy, _observation_delay, _receiver_policy);
	const bool ready = computation_requested && new_fc_sample && result.state_valid && compute_healthy && !evidence.kill &&
	                   (_receiver_policy == ReceiverPolicy::FreshSamples || (receiver_ok && evidence.armed)) &&
	                   (_receiver_policy != ReceiverPolicy::MavlinkSwitches || evidence.arm_switch);
	if (!ready || !receiver_ok || !evidence.armed || !evidence.auto_switch) {
		_reference_active = false;
		_reference->clearOnlineTarget();
		clearRoute();
		_online_moving = false;
		_reference_start = NAN;
	}
	if (!ready || !receiver_ok) _shadow_low_seen = false;
	if (shadow_only && ready && receiver_ok && evidence.controller_warm && !evidence.auto_switch) _shadow_low_seen = true;
	const bool candidate = !_reference_active && ready && receiver_ok && evidence.armed && evidence.auto_switch && !_previous_auto &&
	                       (shadow_only ? (_shadow_low_seen && evidence.controller_warm) : _gate.canEnterAuto(evidence));
	const bool takeoff = !shadow_only && candidate && arm_relative.maneuver == ArmRelativeManeuver::Takeoff;
	const bool landing = arm_relative.maneuver == ArmRelativeManeuver::Landing;
	if (takeoff || landing) result.maneuver = arm_relative.maneuver;
	if (evidence.auto_switch) _shadow_low_seen = false;
	std::string compute_failure;
	bool goal_installed = false;
	bool route_queued = false;
	bool segment_ended = false;
	if (landing)
		result.goal_event = "landing rejected: AUTO/state/authorization unavailable";
	else if (pause_hover)
		result.goal_event = "pause_hover rejected: AUTO/state/authorization unavailable";
	else if (trajectory)
		result.goal_event = "CSV trajectory rejected: AUTO/state/authorization unavailable";
	else if (route)
		result.goal_event = "route rejected: AUTO/state/authorization unavailable";
	else if (go_to_position)
		result.goal_event = "go_to_position rejected: AUTO/state/authorization unavailable";
	if (!ready) {
		_warm_cycles = 0;
	} else {
		const auto begin = std::chrono::steady_clock::now();
		try {
			_pilot->odometryCallback(state);
			// Manual warmup follows the vehicle. The AUTO edge captures the entry pose.
			if (!_reference_active) _reference->capture(state, now, candidate && !takeoff);
			if (_online_moving && !_reference->movingAt(now)) {
				_online_moving = false;
				segment_ended = true;
				result.goal_event =
				        _reference->pauseActive()
				                ? "pause_hover segment ended; holding stop point (stability requires actual state)"
				                : "go_to_position segment ended; holding target (arrival requires stable state)";
			}
			if (takeoff) {
				const auto& target = arm_relative.target;
				if (pause_hover)
					result.goal_event = "takeoff rejected: pause pending";
				else if (!target)
					result.goal_event = "takeoff rejected: unlock position unavailable";
				else if (!insideFence(state.p, fence_min, fence_max) || !insideFence(*target, fence_min, fence_max))
					result.goal_event = "takeoff rejected: start or target outside configured geofence";
				else if (target->z() <= state.p.z())
					result.goal_event = "takeoff rejected: target must be above current position";
				else if (!std::isfinite(_start_land_speed) || _start_land_speed <= 0 ||
				         !_reference->goToPosition(*target, now, std::min(_go_to_pose_max_vel, _start_land_speed),
				                                   _go_to_pose_max_acc, _yaw_rate_max, false))
					result.goal_event = "takeoff rejected: trajectory generation failed";
				else {
					_online_moving = _reference->movingAt(now);
					goal_installed = true;
				}
			} else if (pause_hover && _reference_active) {
				std::string rejection;
				try {
					rejection = _reference->pauseHover(now, _brake_deceleration, fence_min, fence_max);
				} catch (const std::exception& error) {
					rejection = error.what();
				}
				goal_installed = rejection.empty();
				if (goal_installed) {
					clearRoute();
					_online_moving = _reference->movingAt(now);
				} else
					result.goal_event = "pause_hover rejected: " + rejection;
			} else if (landing && !shadow_only && receiver_ok && _gate.mode() == Mode::AutoActive) {
				std::string rejection = goalRejection(state, now);
				const auto& target = arm_relative.target;
				if (rejection.empty() && !target) rejection = "unlock position unavailable";
				if (rejection.empty() && !insideFence(*target, fence_min, fence_max))
					rejection = "target outside configured geofence";
				if (rejection.empty() && (!std::isfinite(_start_land_speed) || _start_land_speed <= 0))
					rejection = "invalid start_land_speed";
				if (rejection.empty()) {
					const Vector<3> hover = _reference->getSetpoint(state, now).state.p;
					Vector<3> overhead = *target;
					overhead.z() = hover.z();
					if (hover.z() < target->z())
						rejection = "hover reference below landing height";
					else if (!insideFence(hover, fence_min, fence_max) || !insideFence(overhead, fence_min, fence_max))
						rejection = "hover reference or return waypoint outside configured geofence";
					else {
						OnlineRoute plan;
						plan.landing = true;
						if ((hover - overhead).head<2>().norm() > 1e-6 && hover.z() > target->z())
							plan.points.push_back(overhead);
						plan.points.push_back(*target);
						if (startRouteLeg(plan, 0, now, _go_to_pose_max_vel, _go_to_pose_max_acc)) {
							_route = std::move(plan);
							_route_index = 0;
							_route_running = true;
							_route_velocity = _go_to_pose_max_vel;
							_route_acceleration = _go_to_pose_max_acc;
							_online_moving = _reference->movingAt(now);
							goal_installed = true;
						} else {
							rejection = "trajectory generation failed";
						}
					}
				}
				if (!rejection.empty()) result.goal_event = "landing rejected: " + rejection;
			} else if (trajectory) {
				const std::string rejection = goalRejection(state, now);
				if (!rejection.empty())
					result.goal_event = "CSV trajectory rejected: " + rejection;
				else if (_reference->startSampledTrajectory(trajectory, now, fence_min, fence_max)) {
					clearRoute();
					_online_moving = true;
					goal_installed = true;
				} else
					result.goal_event =
					        "CSV trajectory rejected: invalid reference or endpoint outside configured geofence";
			} else if (route) {
				std::string rejection = goalRejection(state, now);
				if (route->points.empty()) rejection = "empty route";
				for (const auto& point : route->points) {
					if (!point.allFinite())
						rejection = "nonfinite waypoint";
					else if (!(point.array() >= fence_min.array()).all() || !(point.array() <= fence_max.array()).all())
						rejection = "waypoint outside configured geofence";
				}
				if (rejection.empty()) {
					if (route->smooth) {
						rejection = _reference->beginSmoothRoute(route->points, now, _go_to_pose_max_vel,
						                                         _go_to_pose_max_acc, _yaw_rate_max);
						if (rejection.empty()) {
							_preparing_route = *route;
							route_queued = true;
						}
					} else if (_reference->goToPosition(route->points.front(), now, _go_to_pose_max_vel,
					                                    _go_to_pose_max_acc, _yaw_rate_max)) {
						_route = *route;
						_route_index = 0;
						_route_running = true;
						_online_moving = true;
						goal_installed = true;
					} else {
						rejection = "trajectory generation failed";
					}
					if (rejection.empty()) {
						_route_velocity = _go_to_pose_max_vel;
						_route_acceleration = _go_to_pose_max_acc;
					}
				}
				if (!rejection.empty()) result.goal_event = "route rejected: " + rejection;
			} else if (!pause_hover && go_to_position) {
				const std::string rejection = goalRejection(state, now);
				if (!go_to_position->allFinite()) {
					result.goal_event = "go_to_position rejected: nonfinite position";
				} else if (!rejection.empty()) {
					result.goal_event = "go_to_position rejected: " + rejection;
				} else if (_reference->goToPosition(*go_to_position, now, _go_to_pose_max_vel, _go_to_pose_max_acc,
				                                    _yaw_rate_max)) {
					clearRoute();
					goal_installed = true;
					_online_moving = true;
				} else {
					result.goal_event = "go_to_position rejected: trajectory generation failed";
				}
			}
			if (!pause_hover && _reference->smoothPreparing()) {
				const std::string prepared = _reference->prepareSmoothRoute(now, goalRejection(state, now, true).empty());
				if (prepared == "ready") {
					_route = std::move(_preparing_route);
					_preparing_route = {};
					_route_index = 0;
					_route_running = true;
					_online_moving = true;
					goal_installed = true;
					result.route_request_result = true;
				} else if (!prepared.empty()) {
					_reference->cancelSmoothPreparation();
					_preparing_route = {};
					result.route_request_result = true;
					result.goal_event = "route rejected: " + prepared;
				}
			}
			if (!pause_hover && _route_running && !_reference->smoothPreparing()) {
				if (_route.smooth) _route_index = _reference->smoothWaypointIndex(now);
				if (goalRejection(state, now, true).empty()) {
					if (!_route.smooth && _route_index + 1 < _route.points.size()) {
						if (startRouteLeg(_route, _route_index + 1, now, _route_velocity, _route_acceleration)) {
							++_route_index;
							_online_moving = true;
							result.goal_event = "route advancing after actual stable hover";
						} else {
							result.goal_event = _route.landing
							                            ? "landing cancelled: descent planning failed"
							                            : "route cancelled: next segment generation failed";
							result.goal_event += "; holding current point";
							clearRoute();
						}
					} else {
						_route_running = false;
					}
				}
			}
			const bool compute_reference = !takeoff || goal_installed;
			if (compute_reference && !_reference_registered) _reference_registered = _pilot->addReference(_reference);
			if (compute_reference && _reference_registered && _pilot->runPipelineChecked(now)) {
				const auto& references = _pilot->getReferenceSetpoints();
				if (!references.empty()) result.reference = references.front().state;
				const Command command = _pilot->getCommand();
				if (command.isRatesThrust() && command.collective_thrust >= 0 &&
				    SafetyGate::fresh(now, command.t, SafetyGate::kStateMaxAge, evidence.timing_checks)) {
					result.command = command;
					evidence.command_valid = true;
					evidence.command_time = _steady_clock();
				}
			} else if (compute_reference) {
				compute_failure = "reference registration or control pipeline failed";
			}
		} catch (const std::exception& error) {
			compute_failure = error.what();
			evidence.command_valid = false;
		}
		evidence.solve_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
		if (evidence.command_valid && (!evidence.timing_checks || evidence.solve_seconds <= .008)) {
			if (new_fc_sample) _warm_cycles = std::min(_warm_cycles + 1, 50u);
		} else {
			_warm_cycles = 0;
			result.command = Command();
			evidence.command_valid = false;
		}
	}
	_previous_auto = evidence.auto_switch;
	evidence.controller_warm = _warm_cycles >= 50;
	evidence.now = _steady_clock();
	const bool fc_fresh_after = _navigation_policy != NavigationPolicy::FcFused || !SafetyGate::fcFailure(evidence);
	if (!fc_fresh_after) {
		_warm_cycles = 0;
		evidence.controller_warm = false;
		_shadow_low_seen = false;
	}
	const bool authorized = _gate.update(evidence);
	result.permit_override = !shadow_only && authorized && (_reference_active || candidate);
	const bool commit =
	        candidate && evidence.command_valid && evidence.controller_warm && fc_fresh_after && (shadow_only || authorized);
	if (commit) {
		_reference_active = true;
		_reference_start = now;
	}
	if (!evidence.command_valid || !fc_fresh_after || (!shadow_only && !result.permit_override)) {
		_reference_active = false;
		_reference->clearOnlineTarget();
		clearRoute();
		_online_moving = false;
		_reference_start = NAN;
		if (!evidence.command_valid) _shadow_low_seen = false;
	}
	if (!shadow_only && !SafetyGate::inputsHealthy(evidence, _navigation_policy, _observation_delay, _receiver_policy))
		_warm_cycles = 0;
	result.trajectory_active = _reference_active;
	result.reference_elapsed = _reference_active ? now - _reference_start : 0;
	result.evidence = evidence;
	result.mode = _gate.mode();
	result.reason = _gate.reason();
	result.route_preparing = _reference->smoothPreparing();
	result.goal_pending = result.route_preparing && (!route || route_queued);
	if (result.goal_pending && route) result.goal_event = "route preparing; holding current reference";
	result.waypoint_index = _route_index;
	if (was_preparing && !result.route_preparing && !goal_installed && !pause_hover && !result.route_request_result) {
		result.route_request_result = true;
		result.goal_event = "route rejected: preparation cancelled by control/safety check";
	}
	result.goal_rejection = goalRejection(state, now);
	if (segment_ended && !_reference_active && !go_to_position && !pause_hover)
		result.goal_event = "go_to_position cleared: control/safety check failed";
	if (goal_installed) {
		result.goal_accepted = _reference_active;
		if (takeoff)
			result.goal_event = _reference_active ? "takeoff accepted: climb reference installed"
			                                      : "takeoff rejected: control/safety check failed after planning";
		else if (landing)
			result.goal_event = _reference_active ? "landing accepted: return and hover above unlock position"
			                                      : "landing rejected: control/safety check failed after planning";
		else if (pause_hover)
			result.goal_event = _reference_active ? "pause_hover accepted: braking/hover reference installed or already active"
			                                      : "pause_hover rejected: control/safety check failed after planning";
		else if (trajectory)
			result.goal_event = _reference_active ? "CSV trajectory accepted: captured position/heading, terminal hover"
			                                      : "CSV trajectory rejected: control/safety check failed after loading";
		else if (route || result.route_request_result)
			result.goal_event = _reference_active ? "route accepted: absolute odom route installed"
			                                      : "route rejected: control/safety check failed after planning";
		else
			result.goal_event = _reference_active ? "go_to_position accepted: absolute odom target installed"
			                                      : "go_to_position rejected: control/safety check failed after planning";
	}
	if (takeoff && !goal_installed && result.goal_event.empty()) result.goal_event = "takeoff rejected: trajectory generation failed";
	result.pause_active = _reference->pauseActive();
	if (_reference->hasOnlineTarget()) {
		result.active_endpoint = _route.points.empty() ? _reference->onlineEndpoint() : _route.points[_route_index];
		result.online_goal_phase = _online_moving
		                                   ? OnlineGoalPhase::Moving
		                                   : (result.goal_rejection.empty() ? OnlineGoalPhase::Stable : OnlineGoalPhase::Settling);
		if (result.pause_active) {
			if (_online_moving)
				result.reason += "; pause braking";
			else if (result.goal_rejection.empty())
				result.reason += "; paused stable hover";
			else
				result.reason += "; pause holding; settling";
		} else {
			result.reason += _online_moving ? "; online target moving"
			                                : (result.goal_rejection.empty() ? "; online target stable hover"
			                                                                 : "; online target holding; settling");
		}
	}
	if (!result.goal_event.empty()) result.reason += "; " + result.goal_event;
	if (!compute_failure.empty()) result.reason += "; " + compute_failure;
	if (!cadence_ok) result.reason += "; cadence";
	if (!state_ok) result.reason += "; state age/validity";
	if (shadow_only && !navigation_valid) result.reason += "; navigation unavailable";
	if (!computation_requested)
		result.reason += "; safety check; no new computation";
	else if (!new_fc_sample)
		result.reason += "; duplicate/regressed FC sample";
	return result;
}
}  // namespace agi::hardware
