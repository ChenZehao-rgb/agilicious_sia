#include "agi_ros2/control_node.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>

#include "agi_ros2/fc_geographic.h"
#include "agi_ros2/fc_state_evidence.h"
#include "agi_ros2/node_common.h"
#include "agi_ros2/runtime_config.h"
#include "agilib/bridge/betaflight/betaflight_msp_bridge.hpp"
#include "agilib/reference/trajectory_csv.hpp"
#include "rclcpp/create_timer.hpp"

namespace agi_ros2 {
namespace {
constexpr std::array<const char*, 11> kMpcNames = {"Q_pos_x", "Q_pos_y",    "Q_pos_z",   "Q_att_x", "Q_att_y",  "Q_att_z",
                                                   "Q_vel",   "Q_omega_xy", "Q_omega_z", "R",       "exp_decay"};
constexpr double kUnknownTime = std::numeric_limits<double>::quiet_NaN();
constexpr double kLandingHeight = 0.30;
constexpr uint16_t kFcArmedFlag = 1u << 4;
using agi::hardware::ArmRelativeManeuver;
using agi::hardware::monotonicSeconds;
using agi::hardware::SafetyGate;

bool isTakeoffParameter(const std::string& name) { return name == "takeoff_enabled" || name == "takeoff_height_m"; }
}  // namespace

ControlNode::ControlNode()
        : Node("flight_control"),
          _clock_id(readClockId()),
          _session_start(monotonicSeconds()),
          _previous_clock(kUnknownTime),
          _authority_receive_time(kUnknownTime),
          _health_receive_time(kUnknownTime),
          _output_receive_time(kUnknownTime) {
	rcl_interfaces::msg::ParameterDescriptor shadow_descriptor;
	shadow_descriptor.read_only = true;
	_mode = declare_parameter<std::string>("mode", "sitl", shadow_descriptor);
	const auto profile = loadRuntimeConfig(*this, _mode);
	_navigation_policy = declareNavigationPolicy(*this, profile, _mode);
	_observation_delay = declareObservationDelay(*this, profile, false, _navigation_policy == agi::hardware::NavigationPolicy::Mocap);
	const auto geofence = [this, &profile, &shadow_descriptor](const char* name) {
		std::vector<double> bounds(3, 0.0);
		if (profile && profile->section("evidence")[name].isDefined()) {
			const auto configured = profile->section("evidence")[name];
			if (!configured.isSequence() || configured.size() != 3) throw std::invalid_argument(name);
			for (int i = 0; i < 3; ++i) bounds[i] = configured[i].as<double>();
		}
		bounds = declare_parameter<std::vector<double>>(name, bounds, shadow_descriptor);
		if (bounds.size() != 3 || !std::all_of(bounds.begin(), bounds.end(), [](double x) { return std::isfinite(x); }))
			throw std::invalid_argument(name);
		return bounds;
	};
	_geofence_min = geofence("geofence_min");
	_geofence_max = geofence("geofence_max");
	_shadow_only = declare_parameter<bool>("shadow_only", profile ? profile->section("flight")["shadow_only"].as<bool>() : false,
	                                       shadow_descriptor);
	_fc_event_control = _navigation_policy == agi::hardware::NavigationPolicy::FcFused;
	_mavlink_receiver = declareMavlinkReceiver(*this, _mode);
	if (_shadow_only && _mode != "hardware") throw std::invalid_argument("shadow_only requires hardware mode");
	if (_mode != "sitl" && _mode != "hardware") {
		throw std::invalid_argument("mode must be sitl or hardware");
	}
	if ((_mavlink_receiver || _fc_event_control) && get_parameter("use_sim_time").as_bool()) {
		throw std::invalid_argument("MAVLink receiver or FC state requires use_sim_time=false");
	}
	_simulation_time = _mode == "sitl" && get_parameter("use_sim_time").as_bool();
	const bool delay_test = declare_parameter<bool>(
	        "sitl_delay_test", profile ? profile->section("flight")["sitl_delay_test"].as<bool>() : false, shadow_descriptor);
	if (delay_test && !_simulation_time) {
		throw std::invalid_argument("sitl_delay_test requires mode=sitl and use_sim_time=true");
	}
	_timing_checks = !delay_test;
	if (delay_test) RCLCPP_INFO(get_logger(), "SITL delay test: timing limits disabled");

	const auto params_dir = declare_parameter<std::string>("params_dir", "");
	const auto pilot_file = declare_parameter<std::string>("pilot_config", "pilot_ros2.yaml");
	const auto trajectory = declare_parameter<std::string>(
	        "trajectory", profile ? profile->resolvePath(profile->section("flight")["trajectory"].as<std::string>()) : "",
	        shadow_descriptor);
	_params = profile ? profile->createPilotParams()
	                  : std::make_unique<agi::PilotParams>(std::filesystem::path(params_dir) / pilot_file, params_dir);
	_goal_status.takeoff_height_m = _params->takeoff_heigth_;
	RCLCPP_INFO(get_logger(), "Controller: %s; period=0.010 s; computation budget=0.008 s",
	            _params->pipeline_cfg_.outer_controller_cfg.type.c_str());
	_pilot = std::make_unique<agi::hardware::HardwarePilot>(
	        *_params, [this] { return _control_time; }, [this] { return _simulation_time ? _control_time : monotonicSeconds(); },
	        _navigation_policy, _observation_delay,
	        _mavlink_receiver ? agi::hardware::ReceiverPolicy::MavlinkSwitches
	        : _fc_event_control ? agi::hardware::ReceiverPolicy::LatchedSwitches
	                            : agi::hardware::ReceiverPolicy::FreshSamples);
	const auto mpc = _pilot->getMpcController();
	if (mpc && mpc->getParameters()->disturbance_compensation_) {
		_disturbance.emplace(_params->quad_);
		_output_timing_sub =
		        create_subscription<msg::OutputTiming>("output_timing", 100, [this](msg::OutputTiming::ConstSharedPtr message) {
			        if (message->clock_id != _clock_id || message->control_session_start != _session_start) return;
			        const double applied =
			                _simulation_time ? stampSeconds(message->header.stamp) : message->output_finished_steady_time;
			        _disturbance->confirm(message->command_sequence, applied, message->override_active);
		        });
	}
	if (!trajectory.empty()) {
		const auto rows = agi::trajectory_csv::readTrajectoryRows(trajectory);
		const auto points = agi::trajectory_csv::loadTrajectory(rows, 0, agi::Vector<3>::Zero(), 0,
		                                                        agi::trajectory_csv::estimateSourceMass(rows),
		                                                        -std::numeric_limits<double>::infinity());
		if (!_pilot->setTrajectory(points)) {
			throw std::invalid_argument("Invalid trajectory timestamps or states");
		}
		RCLCPP_INFO(get_logger(), "Loaded trajectory: %s (%zu samples, %.3f s)", trajectory.c_str(), points.size(),
		            points.back().state.t);
	}
	_execute_trajectory = create_service<srv::ExecuteTrajectory>(
	        "~/execute_trajectory", std::bind(&ControlNode::executeTrajectory, this, std::placeholders::_1, std::placeholders::_2));
	_get_runtime_parameters = create_service<rcl_interfaces::srv::GetParameters>(
	        "~/get_runtime_parameters",
	        std::bind(&ControlNode::getRuntimeParameters, this, std::placeholders::_1, std::placeholders::_2));
	_set_runtime_parameters = create_service<rcl_interfaces::srv::SetParametersAtomically>(
	        "~/set_runtime_parameters",
	        std::bind(&ControlNode::setRuntimeParameters, this, std::placeholders::_1, std::placeholders::_2));
	_state_sub = create_subscription<msg::FusedState>("fused_state", 1, std::bind(&ControlNode::onState, this, std::placeholders::_1));
	_goal_sub = create_subscription<geometry_msgs::msg::PointStamped>(
	        "go_to_position", 1, std::bind(&ControlNode::onGoToPosition, this, std::placeholders::_1));
	_route_sub = create_subscription<msg::GeographicRoute>("go_to_geographic_route", 1,
	                                                       std::bind(&ControlNode::onGeographicRoute, this, std::placeholders::_1));
	_pause_sub = create_subscription<std_msgs::msg::Empty>("pause_hover", rclcpp::QoS(1).reliable().durability_volatile(),
	                                                       std::bind(&ControlNode::onPauseHover, this, std::placeholders::_1));
	_land_sub = create_subscription<std_msgs::msg::Empty>("land", rclcpp::QoS(1).reliable().durability_volatile(),
	                                                      std::bind(&ControlNode::onLand, this, std::placeholders::_1));
	_origin_sub = create_subscription<msg::NavigationOrigin>("navigation/origin", rclcpp::QoS(1).transient_local(),
	                                                         std::bind(&ControlNode::onOrigin, this, std::placeholders::_1));
	_geographic_goal_sub = create_subscription<msg::GeographicGoal>(
	        "go_to_geographic_position", 1, std::bind(&ControlNode::onGeographicGoal, this, std::placeholders::_1));
	_authority_sub =
	        create_subscription<msg::Authority>("authority", 1, std::bind(&ControlNode::onAuthority, this, std::placeholders::_1));
	_health_sub = create_subscription<msg::Health>("health", 1, [this](msg::Health::ConstSharedPtr message) {
		_health = *message;
		_health_receive_time = monotonicSeconds();
	});
	_output_sub = create_subscription<msg::OutputStatus>("output_status", 1,
	                                                     std::bind(&ControlNode::onOutputStatus, this, std::placeholders::_1));
	_computation_pub = create_publisher<msg::ComputationStatus>("computation_status", 10);
	_command_pub = create_publisher<msg::ControlCommand>("control_command", 1);
	_reference_pub = create_publisher<nav_msgs::msg::Odometry>("reference", 1);
	_diagnostic_pub = create_publisher<std_msgs::msg::Float64MultiArray>("control_diagnostics", 10);
	_status_pub = create_publisher<std_msgs::msg::String>("status", 1);
	_goal_status_pub = create_publisher<msg::GoalStatus>("goal_status", rclcpp::QoS(1).transient_local());
	publishGoalStatus();
	if (_fc_event_control) {
		// Subscription admission drives normal computation. This timer services
		// coalesced samples and independently checks safety when input stops.
		_timer = create_wall_timer(std::chrono::milliseconds(1), std::bind(&ControlNode::dispatchFcState, this));
	} else if (_simulation_time) {
		// A paused /clock must not run duplicate control ticks or consume warmup.
		_timer = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.01), std::bind(&ControlNode::tick, this));
	} else {
		_timer = create_wall_timer(std::chrono::milliseconds(10), std::bind(&ControlNode::tick, this));
	}
}

void ControlNode::executeTrajectory(const std::shared_ptr<srv::ExecuteTrajectory::Request> request,
                                    std::shared_ptr<srv::ExecuteTrajectory::Response> response) {
	if (!request->filename.empty()) {
		beginGoalRequest("execute_trajectory", "captured CSV");
		_goal_status.requested_trajectory = request->filename;
	}
	try {
		const auto directory = std::filesystem::canonical(AGI_TRAJECTORY_DIRECTORY);
		if (request->filename.empty()) {
			for (const auto& entry : std::filesystem::directory_iterator(directory)) {
				if (entry.is_regular_file() && entry.path().extension() == ".csv" &&
				    std::filesystem::canonical(entry.path()).parent_path() == directory)
					response->filenames.push_back(entry.path().filename().string());
			}
			std::sort(response->filenames.begin(), response->filenames.end());
			return;
		}
		const std::filesystem::path name(request->filename);
		if (name.filename() != name || name.extension() != ".csv") throw std::invalid_argument("expected a CSV filename");
		const auto path = std::filesystem::canonical(directory / name);
		if (path.parent_path() != directory || !std::filesystem::is_regular_file(path))
			throw std::invalid_argument("trajectory must belong to open_source");
		if (_output_fault || _pending_pause || _pending_goal || _pending_route || _pending_landing || _trajectory_load.valid())
			throw std::invalid_argument("another target/loading/pause or output reset pending");
		if (!_goal_rejection.empty()) throw std::invalid_argument(_goal_rejection);
		// Disk I/O, parsing and allocation stay off the control executor. Only a
		// ready candidate enters tick(), where current authority/hover is rechecked.
		_trajectory_load = std::async(std::launch::async, [path] {
			const auto rows = agi::trajectory_csv::readTrajectoryRows(path);
			const auto points = agi::trajectory_csv::loadTrajectory(rows, 0, agi::Vector<3>::Zero(), 0,
			                                                        agi::trajectory_csv::estimateSourceMass(rows), -agi::INF);
			return std::make_shared<agi::SampledTrajectory>(points);
		});
		_trajectory_filename = request->filename;
		_pending_trajectory = true;
		_pending_goal_sequence = _goal_status.request_sequence;
		_goal_status.request_reason = "loading CSV; holding current reference";
		response->queued = true;
		response->reason = _goal_status.request_reason;
	} catch (const std::exception& error) {
		response->reason = error.what();
		if (!request->filename.empty()) {
			_goal_status.request_state = msg::GoalStatus::REJECTED;
			_goal_status.request_reason = error.what();
		}
	}
	if (!request->filename.empty()) publishGoalStatus();
}

void ControlNode::getRuntimeParameters(const std::shared_ptr<rcl_interfaces::srv::GetParameters::Request> request,
                                       std::shared_ptr<rcl_interfaces::srv::GetParameters::Response> response) {
	const auto trajectory = _pilot->getTrajectoryParameters();
	const auto controller = _pilot->getMpcController();
	const auto mpc = controller ? controller->getParameters() : nullptr;
	for (const auto& name : request->names) {
		rclcpp::Parameter value(name);
		if (name == "mode")
			value = rclcpp::Parameter(name, _mode);
		else if (name == "controller_type")
			value = rclcpp::Parameter(name, controller ? "MPC" : "GEO");
		else if (name == "clock_id")
			value = rclcpp::Parameter(name, _clock_id);
		else if (name == "control_session_start")
			value = rclcpp::Parameter(name, _session_start);
		else if (name == "go_to_pose_max_vel")
			value = rclcpp::Parameter(name, trajectory.first);
		else if (name == "go_to_pose_max_acc")
			value = rclcpp::Parameter(name, trajectory.second);
		else if (name == "takeoff_enabled")
			value = rclcpp::Parameter(name, _goal_status.takeoff_enabled);
		else if (name == "takeoff_height_m")
			value = rclcpp::Parameter(name, _goal_status.takeoff_height_m);
		else if (mpc) {
			const auto found = std::find(kMpcNames.begin(), kMpcNames.end(), name);
			const auto index = std::distance(kMpcNames.begin(), found);
			if (index < 3)
				value = rclcpp::Parameter(name, mpc->Q_pos_[index]);
			else if (index < 6)
				value = rclcpp::Parameter(name, mpc->Q_att_[index - 3]);
			else if (index == 6)
				value = rclcpp::Parameter(name, std::vector<double>{mpc->Q_vel_[0], mpc->Q_vel_[1], mpc->Q_vel_[2]});
			else if (name == "Q_omega_xy")
				value = rclcpp::Parameter(name, std::vector<double>{mpc->Q_omega_.x(), mpc->Q_omega_.y()});
			else if (name == "Q_omega_z")
				value = rclcpp::Parameter(name, mpc->Q_omega_.z());
			else if (name == "R")
				value = rclcpp::Parameter(name, std::vector<double>{mpc->R_[0], mpc->R_[1], mpc->R_[2], mpc->R_[3]});
			else if (name == "exp_decay")
				value = rclcpp::Parameter(name, mpc->exp_decay_);
		}
		response->values.push_back(value.get_parameter_value().to_value_msg());
	}
}

void ControlNode::setRuntimeParameters(const std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Request> request,
                                       std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Response> response) {
	const double begin = monotonicSeconds();
	try {
		if (request->parameters.empty()) throw std::invalid_argument("empty patch");
		if (std::any_of(request->parameters.begin(), request->parameters.end(),
		                [](const auto& parameter) { return isTakeoffParameter(parameter.name); })) {
			using Type = rcl_interfaces::msg::ParameterType;
			std::optional<bool> enabled;
			std::optional<double> height;
			for (const auto& parameter : request->parameters) {
				if (parameter.name == "takeoff_enabled" && !enabled && parameter.value.type == Type::PARAMETER_BOOL)
					enabled = parameter.value.bool_value;
				else if (parameter.name == "takeoff_height_m" && !height && parameter.value.type == Type::PARAMETER_DOUBLE)
					height = parameter.value.double_value;
				else
					throw std::invalid_argument("expected takeoff_enabled (bool) and takeoff_height_m (double)");
			}
			if (!enabled || !height || !std::isfinite(*height) || *height <= 0)
				throw std::invalid_argument("takeoff requires both settings and a finite positive height");
			if (*enabled && (_shadow_only || _authority.auto_switch))
				throw std::invalid_argument("takeoff requires an output-enabled controller and physical AUTO low");
			_goal_status.takeoff_enabled = *enabled;
			_goal_status.takeoff_height_m = *height;
			_goal_status.takeoff_ready =
			        *enabled && _goal_status.arm_origin_valid && _pilot->mode() == agi::hardware::Mode::AutoStandby;
			publishGoalStatus();
			response->result.successful = true;
			response->result.reason = "installed";
			return;
		}
		auto trajectory = _pilot->getTrajectoryParameters();
		const auto controller = _pilot->getMpcController();
		const auto candidate = controller ? controller->getParameters() : nullptr;
		std::set<std::string> seen;
		bool trajectory_group = false, mpc_group = false;
		for (const auto& parameter : request->parameters) {
			const auto& name = parameter.name;
			if (!seen.insert(name).second) throw std::invalid_argument("duplicate parameter: " + name);
			const bool is_trajectory = name == "go_to_pose_max_vel" || name == "go_to_pose_max_acc";
			const auto found = std::find(kMpcNames.begin(), kMpcNames.end(), name);
			if (!is_trajectory && found == kMpcNames.end()) throw std::invalid_argument("unknown parameter: " + name);
			trajectory_group |= is_trajectory;
			mpc_group |= !is_trajectory;
			if (trajectory_group && mpc_group) throw std::invalid_argument("one group per patch");
			if (!is_trajectory && !candidate) throw std::invalid_argument("MPC unavailable for GEO");
			const auto& value = parameter.value;
			using Type = rcl_interfaces::msg::ParameterType;
			if (value.type == Type::PARAMETER_DOUBLE_ARRAY) {
				const auto& weights = value.double_array_value;
				if (name == "Q_vel" && weights.size() == 3)
					std::copy(weights.begin(), weights.end(), candidate->Q_vel_.data());
				else if (name == "Q_omega_xy" && weights.size() == 2)
					std::copy(weights.begin(), weights.end(), candidate->Q_omega_.data());
				else if (name == "R" && weights.size() == 4)
					std::copy(weights.begin(), weights.end(), candidate->R_.data());
				else
					throw std::invalid_argument("Unexpected weight array or length for " + name);
				continue;
			}
			if (value.type != Type::PARAMETER_DOUBLE && value.type != Type::PARAMETER_INTEGER)
				throw std::invalid_argument("numeric value required: " + name);
			const double number = value.type == Type::PARAMETER_DOUBLE ? value.double_value : value.integer_value;
			if (name == "go_to_pose_max_vel")
				trajectory.first = number;
			else if (name == "go_to_pose_max_acc")
				trajectory.second = number;
			else {
				const auto index = std::distance(kMpcNames.begin(), found);
				if (index < 3)
					candidate->Q_pos_[index] = number;
				else if (index < 6)
					candidate->Q_att_[index - 3] = number;
				else if (index == 6)
					candidate->Q_vel_.setConstant(number);
				else if (name == "Q_omega_xy")
					candidate->Q_omega_.head<2>().setConstant(number);
				else if (name == "Q_omega_z")
					candidate->Q_omega_.z() = number;
				else if (name == "R")
					candidate->R_.setConstant(number);
				else if (name == "exp_decay")
					candidate->exp_decay_ = number;
			}
		}
		// This callback runs between complete cycles on HardwarePilot's owner executor.
		response->result.successful = trajectory_group ? _pilot->setTrajectoryParameters(trajectory.first, trajectory.second)
		                                               : controller->updateParameters(candidate);
		response->result.reason = response->result.successful ? "installed" : "invalid values or weighted matrix overflow";
	} catch (const std::invalid_argument& error) {
		response->result.successful = false;
		response->result.reason = error.what();
	}
	RCLCPP_INFO(get_logger(), "Runtime parameters: installed=%d callback_us=%.1f reason=%s", response->result.successful,
	            1e6 * (monotonicSeconds() - begin), response->result.reason.c_str());
}

void ControlNode::clearArmOrigin() {
	_arm_observed_time = kUnknownTime;
	if (!_goal_status.arm_origin_valid) return;
	_goal_status.arm_origin_valid = _goal_status.takeoff_ready = false;
	_goal_status.arm_origin_enu = geometry_msgs::msg::Point();
	publishGoalStatus();
}

agi::Vector<3> ControlNode::armRelativeTarget(double height) const {
	const auto& origin = _goal_status.arm_origin_enu;
	return {origin.x, origin.y, origin.z + height};
}

void ControlNode::onAuthority(msg::Authority::ConstSharedPtr message) {
	const double received = monotonicSeconds();
	const bool session_changed = _authority.session_id != message->session_id;
	const bool timed_modes = _mavlink_receiver || _fc_event_control;
	if (timed_modes && session_changed) _output_fault = true;
	if (_output_fault || (_mavlink_receiver && !message->arm_switch) || !message->auto_switch || !message->armed || message->kill ||
	    !message->rc_link) {
		if (_disturbance) _disturbance->reset();
		clearPendingGoal("AUTO authorization unavailable");
	}
	if (session_changed) {
		clearArmOrigin();
		_observed_disarmed = false;
	}
	const double max_age = SafetyGate::kReceiverEvidenceMaxAge;
	const bool fresh = timed_modes ? message->clock_id == _clock_id &&
	                                         SafetyGate::fresh(received, message->rc_request_steady_time, max_age) &&
	                                         SafetyGate::fresh(received, message->status_request_steady_time, max_age)
	                               : SafetyGate::fresh(now().seconds(), stampSeconds(message->header.stamp), .100, _timing_checks);
	if (!fresh || !message->receiver_valid || !message->rc_link || message->kill || message->session_id.empty()) {
		clearArmOrigin();
		_observed_disarmed = false;
	} else if (!message->armed) {
		clearArmOrigin();
		_observed_disarmed = true;
	} else if (_mavlink_receiver && !message->arm_switch) {
		clearArmOrigin();
		_observed_disarmed = false;
	} else if (_observed_disarmed) {
		_arm_observed_time = received;
		_observed_disarmed = false;
	}
	_authority = *message;
	_authority_receive_time = received;
}

void ControlNode::onState(msg::FusedState::ConstSharedPtr message) {
	const double received = monotonicSeconds();
	if (message->clock_id != _clock_id) {
		if (_fc_event_control) {
			clearArmOrigin();
			_output_fault = true;
			_state.fc_state_valid = false;
			_origin = msg::NavigationOrigin();
			runCycle(false);
		}
		return;
	}
	FcControlSchedule::Update update = FcControlSchedule::Update::Sample;
	if (_fc_event_control) {
		update = _fc_schedule.observe(message->navigation_session, message->reset_counter, message->fc_reset_counter,
		                              message->fc_time_usec, message->fc_state_sample_steady_time, message->published_steady_time,
		                              received, message->state_source == "fc_fused" && message->fc_state_valid);
		if (update == FcControlSchedule::Update::Ignore) return;
	}
	const bool source_changed = !_state.navigation_session.empty() && message->navigation_session != _state.navigation_session;
	const bool state_reset = (!_state.clock_id.empty() && message->reset_counter != _state.reset_counter) ||
	                         (_fc_event_control && message->fc_reset_counter != _state.fc_reset_counter);
	if (source_changed || (state_reset && _goal_status.arm_origin_valid)) clearArmOrigin();
	if (state_reset || source_changed ||
	    (_fc_event_control && (message->navigation_session != _state.navigation_session || !message->fc_state_valid))) {
		_output_fault = true;
		clearPendingGoal("FC state/session/reset changed");
		_origin = msg::NavigationOrigin();
	}
	_state = *message;
	_state_receive_time = received;
	if (_fc_event_control) {
		if (update == FcControlSchedule::Update::Fault) {
			_state.fc_state_valid = false;
			_origin = msg::NavigationOrigin();
			_output_fault = true;
			runCycle(false);
		} else {
			dispatchFcState();
		}
	}
}

void ControlNode::onOutputStatus(msg::OutputStatus::ConstSharedPtr message) {
	if (message->clock_id != _clock_id) {
		return;
	}
	if (!_output.clock_id.empty() && (_output.session_start != message->session_start || _output.fault_count != message->fault_count)) {
		_output_fault = true;
	}
	if (_disturbance && (_output_fault || (_output.override_active && !message->override_active))) _disturbance->reset();
	_output = *message;
	_output_receive_time = monotonicSeconds();
}

void ControlNode::clearPendingGoal(const char* reason) {
	const bool preparing = _goal_status.route_preparing;
	if (_pending_goal || _pending_route || _pending_trajectory || _pending_landing || _goal_status.route_preparing) {
		RCLCPP_WARN(get_logger(), "go_to_position rejected: %s", reason);
		if (_pending_goal_sequence == _goal_status.request_sequence) {
			_goal_status.request_state = msg::GoalStatus::REJECTED;
			_goal_status.request_reason = reason;
			publishGoalStatus();
		}
	}
	_pending_goal.reset();
	_pending_route.reset();
	_pending_trajectory = false;
	_pending_landing = false;
	_goal_status.route_preparing = false;
	if (_pending_pause && _pending_pause_sequence == _goal_status.request_sequence) {
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = reason;
		publishGoalStatus();
	}
	_pending_pause = false;
	if (_goal_status.active_valid) {
		_goal_status.active_valid = false;
		_goal_status.active_route_enu.clear();
		_goal_status.active_trajectory.clear();
		_goal_status.active_waypoint_index = 0;
		_goal_status.pause_active = false;
		_goal_status.active_maneuver = msg::GoalStatus::NO_MANEUVER;
		_goal_status.active_phase = msg::GoalStatus::NO_TARGET;
		_goal_status.active_reason = reason;
		publishGoalStatus();
	}
	_goal_rejection = reason;
	if (preparing) publishGoalStatus();
}

void ControlNode::onPauseHover(std_msgs::msg::Empty::ConstSharedPtr) {
	// Finish the superseded pending request before publishing the new request.
	if ((_pending_goal || _pending_route || _pending_trajectory || _pending_landing || _goal_status.route_preparing) &&
	    _pending_goal_sequence == _goal_status.request_sequence) {
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = "superseded by pause_hover";
		publishGoalStatus();
	}
	_pending_goal.reset();
	_pending_route.reset();
	_pending_trajectory = false;
	_pending_landing = false;
	beginGoalRequest("pause_hover", "odom");
	// Coalesce pending pauses into the latest sequence; no command queue or replay.
	_pending_pause = true;
	_pending_pause_sequence = _goal_status.request_sequence;
	publishGoalStatus();
}

void ControlNode::onLand(std_msgs::msg::Empty::ConstSharedPtr) {
	if (_pending_landing) return;
	beginGoalRequest("land", "odom");
	std::string rejection;
	if (_shadow_only || !_output.override_active || _output.control_session_start != _session_start)
		rejection = "AUTO output not active";
	else if (!_goal_status.arm_origin_valid)
		rejection = "unlock position unavailable";
	else if (_output_fault || _pending_pause || _pending_goal || _pending_route || _pending_trajectory)
		rejection = "another target/pause or output reset pending";
	else
		rejection = _goal_rejection;
	if (rejection.empty()) {
		const auto target = armRelativeTarget(kLandingHeight);
		_goal_status.requested_enu.x = target.x();
		_goal_status.requested_enu.y = target.y();
		_goal_status.requested_enu.z = target.z();
		_pending_landing = true;
		_pending_goal_sequence = _goal_status.request_sequence;
	} else {
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = rejection;
	}
	publishGoalStatus();
}

void ControlNode::onGoToPosition(geometry_msgs::msg::PointStamped::ConstSharedPtr message) {
	beginGoalRequest("go_to_position", message->header.frame_id);
	_goal_status.requested_enu = message->point;
	enqueueGoal(agi::Vector<3>(message->point.x, message->point.y, message->point.z), message->header.frame_id);
	publishGoalStatus();
}

void ControlNode::beginGoalRequest(const char* source, const std::string& frame) {
	++_goal_status.request_sequence;
	_goal_status.request_source = source;
	_goal_status.request_frame = frame;
	_goal_status.requested_geographic = msg::GeographicGoal();
	_goal_status.requested_enu = geometry_msgs::msg::Point();
	_goal_status.requested_route = msg::GeographicRoute();
	_goal_status.requested_trajectory.clear();
	_goal_status.request_state = msg::GoalStatus::PENDING;
	_goal_status.request_reason = "waiting for control tick";
}

void ControlNode::publishGoalStatus() {
	_goal_status.header.stamp = now();
	_goal_status.header.frame_id = "odom";
	_goal_status.clock_id = _clock_id;
	_goal_status.control_session_start = _session_start;
	++_goal_status.revision;
	_goal_status_pub->publish(_goal_status);
}

void ControlNode::updateGoalStatus(const agi::hardware::ControlDecision& decision, const std::optional<agi::Vector<3>>& goal, bool pause,
                                   bool route, const std::string& trajectory) {
	bool changed = false;
	if (decision.maneuver == ArmRelativeManeuver::Takeoff) {
		beginGoalRequest("takeoff", "odom");
		if (_goal_status.arm_origin_valid) {
			const auto target = armRelativeTarget(_goal_status.takeoff_height_m);
			_goal_status.requested_enu.x = target.x();
			_goal_status.requested_enu.y = target.y();
			_goal_status.requested_enu.z = target.z();
		}
		_pending_goal_sequence = _goal_status.request_sequence;
		if (decision.goal_accepted) _goal_status.takeoff_enabled = false;
	}
	const bool is_pause = pause && decision.maneuver != ArmRelativeManeuver::Takeoff;
	const uint64_t sequence = is_pause ? _pending_pause_sequence : _pending_goal_sequence;
	const bool arm_relative = decision.maneuver != ArmRelativeManeuver::None;
	if (goal || pause || route || !trajectory.empty() || decision.route_request_result || arm_relative) {
		if (sequence == _goal_status.request_sequence) {
			_goal_status.request_state = decision.goal_pending && !pause ? msg::GoalStatus::PENDING
			                             : decision.goal_accepted        ? msg::GoalStatus::ACCEPTED
			                                                             : msg::GoalStatus::REJECTED;
			_goal_status.request_reason = decision.goal_event;
			changed = true;
		}
		// Idempotent pauses retain the first installed active request identity.
		if (decision.goal_accepted && !(pause && _goal_status.pause_active)) {
			_goal_status.active_request_sequence = sequence;
			_goal_status.active_trajectory = trajectory;
			_goal_status.active_maneuver = static_cast<uint8_t>(decision.maneuver);
			_goal_status.active_enu.x = decision.active_endpoint.x();
			_goal_status.active_enu.y = decision.active_endpoint.y();
			_goal_status.active_enu.z = decision.active_endpoint.z();
			_goal_status.active_fc_session = _state.navigation_session;
			_goal_status.active_fc_reset_counter = _state.fc_reset_counter;
			_goal_status.active_generation = _state.reset_counter;
			changed = true;
		}
	}
	const auto& active_route = _pilot->activeRoute();
	if (decision.goal_accepted || _goal_status.active_route_enu.size() != active_route.points.size()) {
		_goal_status.active_route_enu.clear();
		for (const auto& point : active_route.points) {
			geometry_msgs::msg::Point value;
			value.x = point.x();
			value.y = point.y();
			value.z = point.z();
			_goal_status.active_route_enu.push_back(value);
		}
		_goal_status.active_route_mode = active_route.smooth ? msg::GeographicRoute::SMOOTH : msg::GeographicRoute::STRAIGHT;
		changed = true;
	}
	if (_goal_status.active_waypoint_index != decision.waypoint_index) {
		_goal_status.active_waypoint_index = decision.waypoint_index;
		_goal_status.active_enu.x = decision.active_endpoint.x();
		_goal_status.active_enu.y = decision.active_endpoint.y();
		_goal_status.active_enu.z = decision.active_endpoint.z();
		changed = true;
	}
	if (_goal_status.route_preparing != decision.route_preparing) {
		_goal_status.route_preparing = decision.route_preparing;
		changed = true;
	}
	const auto phase = static_cast<uint8_t>(decision.online_goal_phase);
	const bool active = phase != msg::GoalStatus::NO_TARGET;
	if (!active && !_goal_status.active_trajectory.empty()) {
		_goal_status.active_trajectory.clear();
		changed = true;
	}
	if (!active && _goal_status.active_maneuver != msg::GoalStatus::NO_MANEUVER) {
		_goal_status.active_maneuver = msg::GoalStatus::NO_MANEUVER;
		changed = true;
	}
	if (_goal_status.active_valid != active || _goal_status.active_phase != phase ||
	    _goal_status.pause_active != decision.pause_active) {
		_goal_status.pause_active = decision.pause_active;
		_goal_status.active_reason = active ? decision.goal_rejection : decision.reason;
		_goal_status.active_valid = active;
		_goal_status.active_phase = phase;
		changed = true;
	}
	if (active && _goal_status.active_maneuver == msg::GoalStatus::LANDING && active_route.points.empty()) {
		_goal_status.active_maneuver = msg::GoalStatus::NO_MANEUVER;
		_goal_status.active_reason = decision.goal_event;
		changed = true;
	}
	const bool takeoff_ready =
	        _goal_status.takeoff_enabled && _goal_status.arm_origin_valid && decision.mode == agi::hardware::Mode::AutoStandby;
	if (_goal_status.takeoff_ready != takeoff_ready) {
		_goal_status.takeoff_ready = takeoff_ready;
		changed = true;
	}
	if (changed) publishGoalStatus();
}

void ControlNode::onOrigin(msg::NavigationOrigin::ConstSharedPtr message) {
	// A retained or delayed previous-session sample must not replace this mapping.
	if (!_state.navigation_session.empty() && message->session_id != _state.navigation_session) return;
	if (!_state.navigation_session.empty() && message->fc_reset_counter != _state.fc_reset_counter) return;
	if (message->session_id == _origin.session_id && message->fc_time_usec < _origin.fc_time_usec) return;
	// Equal-time invalidation is allowed; equal-time replay cannot restore validity.
	if (message->session_id == _origin.session_id && message->fc_time_usec == _origin.fc_time_usec && message->xy_valid &&
	    message->z_valid)
		return;
	_origin = *message;
}

void ControlNode::onGeographicGoal(msg::GeographicGoal::ConstSharedPtr message) {
	beginGoalRequest("go_to_geographic_position", "WGS84/MSL");
	_goal_status.requested_geographic = *message;
	std::array<double, 3> target;
	const char* reason = fc::geographicTarget(_origin, _state, *message, target);
	RCLCPP_INFO(get_logger(),
	            "geographic input: lat=%.10f lon=%.10f MSL=%.4f; origin=(%.10f,%.10f,%.4f) scale=%.9g "
	            "session=%s reset=%u fc_us=%llu",
	            message->latitude, message->longitude, message->altitude_msl, _origin.latitude, _origin.longitude, _origin.altitude,
	            _origin.longitude_scale, _origin.session_id.c_str(), _origin.fc_reset_counter,
	            static_cast<unsigned long long>(_origin.fc_time_usec));
	if (reason) {
		RCLCPP_WARN(get_logger(), "go_to_geographic_position rejected: %s", reason);
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = reason;
		publishGoalStatus();
		return;
	}
	// Conversion and admission share this node's single executor and pending slot.
	const bool pending = enqueueGoal(agi::Vector<3>(target[0], target[1], target[2]), "odom");
	_goal_status.requested_enu.x = target[0];
	_goal_status.requested_enu.y = target[1];
	_goal_status.requested_enu.z = target[2];
	publishGoalStatus();
	RCLCPP_INFO(get_logger(), "geographic converted ENU=(%.6f,%.6f,%.6f), pending=%s; tick acceptance is separate", target[0],
	            target[1], target[2], pending ? "true" : "false");
}

void ControlNode::onGeographicRoute(msg::GeographicRoute::ConstSharedPtr message) {
	beginGoalRequest("go_to_geographic_route", "WGS84/MSL");
	_goal_status.requested_route = *message;
	agi::hardware::OnlineRoute route;
	route.smooth = message->mode == msg::GeographicRoute::SMOOTH;
	std::string rejection;
	if (message->mode != msg::GeographicRoute::STRAIGHT && message->mode != msg::GeographicRoute::SMOOTH)
		rejection = "unknown route mode";
	else if (message->points.empty())
		rejection = "empty route";
	for (const auto& point : message->points) {
		if (!rejection.empty()) break;
		std::array<double, 3> target;
		if (const char* reason = fc::geographicTarget(_origin, _state, point, target))
			rejection = reason;
		else
			route.points.emplace_back(target[0], target[1], target[2]);
	}
	if (!rejection.empty()) {
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = rejection;
	} else {
		enqueueRoute(route, "odom");
	}
	publishGoalStatus();
}

bool ControlNode::enqueueGoal(const agi::Vector<3>& target, const std::string& frame) {
	return enqueueRoute({{target}, false}, frame, false);
}

bool ControlNode::enqueueRoute(const agi::hardware::OnlineRoute& route, const std::string& frame, bool multi) {
	std::string rejection;
	if (frame != "odom")
		rejection = "frame_id must be odom";
	else if (route.points.empty())
		rejection = "empty route";
	else if (_output_fault)
		rejection = "output/state reset pending";
	else if (_pending_pause)
		rejection = "pause_hover pending";
	else if (_pending_goal || _pending_route || _pending_trajectory || _pending_landing)
		rejection = "another target pending";
	else
		rejection = _goal_rejection;
	for (const auto& target : route.points) {
		if (!target.allFinite()) rejection = "nonfinite position";
		// Apply exactly the existing endpoint fence to every waypoint.
		if (rejection.empty() && (_mavlink_receiver || _fc_event_control)) {
			for (int i = 0; i < 3; ++i) {
				if (!(_geofence_min[i] < _geofence_max[i] && target(i) >= _geofence_min[i] &&
				      target(i) <= _geofence_max[i]))
					rejection = "target outside configured geofence";
			}
		}
	}
	if (!rejection.empty()) {
		RCLCPP_WARN(get_logger(), "go_to_position rejected: %s", rejection.c_str());
		_goal_status.request_state = msg::GoalStatus::REJECTED;
		_goal_status.request_reason = rejection;
		return false;
	}
	// The sole executor hands this slot to the next control cycle. The stamp is ignored.
	// This is not acceptance: current state/authority and the solve are checked in tick().
	if (multi)
		_pending_route = route;
	else
		_pending_goal = route.points.front();
	_pending_goal_sequence = _goal_status.request_sequence;
	return true;
}

void ControlNode::tick() { runCycle(true); }

void ControlNode::dispatchFcState() { runCycle(_fc_schedule.take(monotonicSeconds())); }

void ControlNode::runCycle(bool computation_requested) {
	const bool holding = _fc_event_control && !computation_requested;
	const auto fc_check = holding ? agi::hardware::FcStateCheck::Hold : agi::hardware::FcStateCheck::Input;
	const double state_max_age = holding ? SafetyGate::kFcHoldMaxAge : SafetyGate::kStateMaxAge;
	const auto cycle_start = std::chrono::steady_clock::now();
	_cycle_start_time = monotonicSeconds();
	const auto timely = [this](double now, double sample, double limit) {
		return SafetyGate::fresh(now, sample, limit, _timing_checks);
	};
	// FC epochs already share the host clock. Reject future evidence through
	// the normal gates instead of sleeping on the sole safety/control thread.
	_control_time =
	        _fc_event_control
	                ? now().seconds()
	                : alignedRosTime(*this, std::max({stampSeconds(_state.header.stamp), stampSeconds(_state.navigation_sample_stamp),
	                                                  stampSeconds(_authority.header.stamp), stampSeconds(_health.header.stamp)}));
	const double wall = monotonicSeconds();
	const double safety_now = _simulation_time ? _control_time : wall;
	const bool clock_reset = std::isfinite(_previous_clock) &&
	                         (_control_time < _previous_clock || (_timing_checks && _control_time - _previous_clock > 0.25));
	const bool fault = _output_fault || clock_reset;
	const auto warm_before = _pilot->warmCycles();
	if (clock_reset) {
		clearArmOrigin();
		_observed_disarmed = false;
	}
	if (fault) {
		clearPendingGoal("output/state/clock reset");
		_pilot->reportOutputFault();
		_output_fault = false;
	}
	_previous_clock = _control_time;

	agi::QuadState state;
	state.setZero();
	state.t = kUnknownTime;
	if ((_navigation_policy == agi::hardware::NavigationPolicy::FcFused ? _state.fc_state_valid : _state.initialized) &&
	    _state.clock_id == _clock_id && _state.header.frame_id == "odom" &&
	    timely(wall, _state.published_steady_time, _simulation_time ? kSitlWallTimeout : state_max_age)) {
		state.t = stampSeconds(_state.header.stamp);
		state.p = agi::Vector<3>{_state.position.x, _state.position.y, _state.position.z};
		state.v = agi::Vector<3>{_state.velocity.x, _state.velocity.y, _state.velocity.z};
		state.q(agi::Quaternion(_state.orientation.w, _state.orientation.x, _state.orientation.y, _state.orientation.z));
		state.w = agi::Vector<3>{_state.body_rates.x, _state.body_rates.y, _state.body_rates.z};
		state.a = agi::Vector<3>{_state.acceleration.x, _state.acceleration.y, _state.acceleration.z};
	}
	agi::hardware::Evidence evidence;
	evidence.timing_checks = _timing_checks;
	evidence.now = safety_now;
	evidence.imu_time = _state.clock_id == _clock_id ? (_simulation_time ? state.t : _state.imu_receive_time) : kUnknownTime;
	evidence.imu_sample_time = _state.clock_id == _clock_id && _state.initialized
	                                   ? (_simulation_time ? state.t : _state.imu_sample_steady_time)
	                                   : kUnknownTime;
	evidence.rtk_time = _state.initialized ? safety_now - (_control_time - stampSeconds(_state.rtk_stamp)) : kUnknownTime;
	evidence.navigation_sample_time =
	        _state.initialized ? safety_now - (_control_time - stampSeconds(_state.navigation_sample_stamp)) : kUnknownTime;
	evidence.navigation_receive_time = _simulation_time ? evidence.navigation_sample_time : _state.rtk_receive_time;
	if (_mavlink_receiver || _fc_event_control) {
		evidence.rc_time = _authority.clock_id == _clock_id ? _authority.rc_request_steady_time : kUnknownTime;
		evidence.status_time = _authority.clock_id == _clock_id ? _authority.status_request_steady_time : kUnknownTime;
	} else {
		const double rc_stamp = stampSeconds(_authority.header.stamp);
		evidence.rc_time = rc_stamp > 0 ? safety_now - (_control_time - rc_stamp) : kUnknownTime;
		evidence.status_time = evidence.rc_time;
	}
	evidence.receiver_valid = _authority.receiver_valid && !_authority.session_id.empty() &&
	                          ((!_mavlink_receiver && !_fc_event_control) || _authority.clock_id == _clock_id);
	evidence.rc_link = _authority.rc_link &&
	                   timely(wall, _authority_receive_time, _simulation_time ? kSitlWallTimeout : SafetyGate::kReceiverEvidenceMaxAge);
	evidence.armed = _authority.armed;
	evidence.arm_switch = _authority.arm_switch;
	evidence.auto_switch = _authority.auto_switch;
	evidence.kill = _authority.kill;
	evidence.rtk_fixed = _state.rtk_fixed && (_simulation_time || timely(wall, _state.rtk_receive_time, 0.3));
	evidence.heading_valid = _state.heading_valid;
	evidence.accuracy_ok = _state.accuracy_ok;
	evidence.synchronized = _state.synchronized;
	const bool health_fresh = timely(wall, _health_receive_time, _simulation_time ? kSitlWallTimeout : 0.2) &&
	                          timely(_control_time, stampSeconds(_health.header.stamp), 0.2);
	const bool output_fresh = timely(wall, _output_receive_time, _simulation_time ? kSitlWallTimeout : 0.05) &&
	                          timely(wall, _output.steady_time, _simulation_time ? kSitlWallTimeout : 0.05);
	evidence.imu_calibrated = health_fresh && _health.imu_calibrated;
	evidence.converged = health_fresh && _health.converged && _state.initialized;
	evidence.imu_ready = health_fresh && (_mode == "hardware" ? _health.fc_imu_ready : _health.imu_ready) && _state.imu_ready;
	evidence.estimator_ready = health_fresh && _state.estimator_ready && (_mode == "hardware" || _health.estimator_ready);
	evidence.clock_aligned = _state.clock_aligned;
	evidence.accuracy_known = _state.accuracy_known;
	const bool mocap = _navigation_policy == agi::hardware::NavigationPolicy::Mocap;
	const bool local_navigation = mocap ? _state.state_source == "mocap" && _state.navigation_source == "mocap"
	                                    : _state.navigation_source == "gnss";
	evidence.navigation_ready = health_fresh && (_mode == "hardware" || _health.navigation_ready) && _state.navigation_ready &&
	                            local_navigation && (mocap || (_state.fix_type >= 3 && _state.fix_type <= 6)) &&
	                            timely(wall, _state.rtk_receive_time, .3);
	if (agi::hardware::usesLocalNavigation(_navigation_policy)) evidence.accuracy_ok = _state.navigation_accuracy_ok;
	evidence.config_verified = health_fresh && _health.config_verified;
	evidence.thrust_calibrated = health_fresh && _health.thrust_calibrated && output_fresh && _output.thrust_calibrated;
	evidence.thrust_mapping_ready = health_fresh && _health.thrust_mapping_ready && output_fresh && _output.thrust_mapping_ready;
	evidence.geofence_ok = health_fresh && _health.geofence_ok;
	if (_mavlink_receiver || _fc_event_control) {
		evidence.geofence_ok = health_fresh && state.valid();
		for (int i = 0; i < 3; ++i)
			evidence.geofence_ok = evidence.geofence_ok && _geofence_min[i] < _geofence_max[i] &&
			                       state.p(i) >= _geofence_min[i] && state.p(i) <= _geofence_max[i];
	}
	evidence.msp_healthy = health_fresh && _health.transport_healthy && output_fresh && _output.transport_healthy &&
	                       (_mode == "hardware" || !_mavlink_receiver || evidence.config_verified);
	bool navigation_valid =
	        local_navigation && _state.navigation_valid && _state.clock_aligned && _state.heading_valid &&
	        (!mocap || (evidence.navigation_ready && evidence.estimator_ready && evidence.imu_ready)) &&
	        timely(_control_time, stampSeconds(_state.rtk_stamp), SafetyGate::acceptedNavigationMaxAge(_observation_delay)) &&
	        timely(_control_time, stampSeconds(_state.navigation_sample_stamp), .3) && timely(wall, _state.rtk_receive_time, .3) &&
	        timely(wall, _state.imu_receive_time, .010);
	if (_navigation_policy == agi::hardware::NavigationPolicy::FcFused) {
		setFcEvidence(_state, evidence);
		navigation_valid = SafetyGate::fcFailure(evidence, fc_check) == nullptr;
		evidence.estimator_ready = evidence.navigation_ready = navigation_valid;
		evidence.accuracy_ok = navigation_valid;
	}
	const auto receiver_policy = _mavlink_receiver   ? agi::hardware::ReceiverPolicy::MavlinkSwitches
	                             : _fc_event_control ? agi::hardware::ReceiverPolicy::LatchedSwitches
	                                                 : agi::hardware::ReceiverPolicy::FreshSamples;
	if (SafetyGate::receiverFailure(evidence, receiver_policy) || evidence.kill) {
		clearArmOrigin();
		_observed_disarmed = false;
	} else if (computation_requested && evidence.armed && std::isfinite(_arm_observed_time) &&
	           _state_receive_time >= _arm_observed_time && navigation_valid && state.valid() &&
	           timely(_control_time, state.t, SafetyGate::kStateMaxAge) && std::abs(state.q().norm() - 1.0) < 1e-3 &&
	           (!_fc_event_control || (_state.fc_flags & kFcArmedFlag))) {
		// The FC resets Z and may enable XY on ARM. The armed estimator
		// snapshot prevents recording the last valid pre-ARM coordinates.
		_goal_status.arm_origin_enu.x = state.p.x();
		_goal_status.arm_origin_enu.y = state.p.y();
		_goal_status.arm_origin_enu.z = state.p.z();
		_goal_status.arm_origin_valid = true;
		_arm_observed_time = kUnknownTime;
		publishGoalStatus();
	}
	const bool healthy_idle = _fc_event_control && !computation_requested && !fault && navigation_valid && state.valid() &&
	                          timely(_control_time, state.t, state_max_age) && evidence.armed && !evidence.kill &&
	                          (!_mavlink_receiver || evidence.arm_switch) &&
	                          (_shadow_only ? !SafetyGate::receiverFailure(evidence, receiver_policy)
	                                        : SafetyGate::inputsHealthy(evidence, _navigation_policy, _observation_delay,
	                                                                    receiver_policy, fc_check));
	if (healthy_idle) {
		_fc_fault_reported = false;
		return;
	}
	// Evaluate every millisecond, notify immediately on failure, then retain a
	// 100 Hz NaN diagnostic heartbeat while the same failure persists.
	if (_fc_event_control && !computation_requested) {
		if (_fc_fault_reported && !fault && wall - _last_fault_publication < .010) return;
		_fc_fault_reported = true;
		_last_fault_publication = wall;
	} else {
		_fc_fault_reported = false;
	}
	_computation_requested = computation_requested;
	_sample_age_before = _fc_event_control ? monotonicSeconds() - evidence.fc_sample_time : NAN;
	std::shared_ptr<agi::SampledTrajectory> trajectory;
	if (_trajectory_load.valid() && _trajectory_load.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
		try {
			auto candidate = _trajectory_load.get();
			if (_pending_trajectory) trajectory = std::move(candidate);
		} catch (const std::exception& error) {
			if (_pending_trajectory && _pending_goal_sequence == _goal_status.request_sequence) {
				_goal_status.request_state = msg::GoalStatus::REJECTED;
				_goal_status.request_reason = error.what();
				publishGoalStatus();
			}
		}
		_pending_trajectory = false;
	}
	const bool pause = _pending_pause;
	const auto goal = pause ? std::nullopt : _pending_goal;
	const auto route = pause ? std::nullopt : _pending_route;
	agi::hardware::ArmRelativeRequest arm_relative;
	if (_pending_landing) {
		if (output_fresh && _output.override_active && _output.control_session_start == _session_start) {
			arm_relative.maneuver = ArmRelativeManeuver::Landing;
			if (_goal_status.arm_origin_valid) arm_relative.target = armRelativeTarget(kLandingHeight);
		} else if (_pending_goal_sequence == _goal_status.request_sequence) {
			_goal_status.request_state = msg::GoalStatus::REJECTED;
			_goal_status.request_reason = "AUTO output not active or stale";
			publishGoalStatus();
		}
	} else if (_goal_status.takeoff_enabled && evidence.auto_switch && _pilot->mode() != agi::hardware::Mode::AutoActive) {
		arm_relative.maneuver = ArmRelativeManeuver::Takeoff;
		if (_goal_status.arm_origin_valid) arm_relative.target = armRelativeTarget(_goal_status.takeoff_height_m);
	}
	_pending_route.reset();
	_pending_pause = false;
	_pending_goal.reset();
	_pending_landing = false;
	const bool fenced = _mavlink_receiver || _fc_event_control || arm_relative.maneuver != ArmRelativeManeuver::None;
	const agi::Vector<3> fence_min = fenced ? agi::Vector<3>(_geofence_min.data()) : agi::Vector<3>::Constant(-agi::INF);
	const agi::Vector<3> fence_max = fenced ? agi::Vector<3>(_geofence_max.data()) : agi::Vector<3>::Constant(agi::INF);
	if (_disturbance) {
		// FC and real-time ROS EKF states both carry their acquisition epoch in CLOCK_MONOTONIC.
		// A ROS /clock simulation instead uses sample and output-completion stamps in simulated time.
		const double sample = _simulation_time    ? state.t
		                      : _fc_event_control ? _state.fc_state_sample_steady_time
		                                          : _state.imu_sample_steady_time;
		const bool active = !fault && computation_requested && state.valid() && evidence.armed && evidence.auto_switch &&
		                    !evidence.kill && output_fresh && _output.override_active &&
		                    _output.control_session_start == _session_start &&
		                    SafetyGate::fresh(safety_now, sample, SafetyGate::kStateMaxAge, _timing_checks) &&
		                    SafetyGate::inputsHealthy(evidence, _navigation_policy, _observation_delay, receiver_policy);
		if (active) {
			_disturbance_valid =
			        _disturbance->update(sample, state.p, state.v, state.q(), agi::Vector<3>(_state.position_variance.data()),
			                             agi::Vector<3>(_state.velocity_variance.data()));
		} else {
			_disturbance->reset();
			_disturbance_valid = false;
		}
		_injected_disturbance = _disturbance->disturbance();
		_pilot->getMpcController()->setDisturbanceEstimate(_injected_disturbance);
	}
	const auto decision =
	        _pilot->tick(state, evidence, _shadow_only, navigation_valid, computation_requested, goal ? &*goal : nullptr, pause,
		             fence_min, fence_max, route ? &*route : nullptr, pause ? nullptr : trajectory, arm_relative);
	_goal_rejection = decision.goal_rejection;
	updateGoalStatus(decision, goal, pause, route.has_value(), trajectory && !pause ? _trajectory_filename : "");
	_cycle_end_time = monotonicSeconds();
	if (warm_before > 0 && (fault || _pilot->warmCycles() < warm_before)) ++_warm_resets;
	_cycle_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();
	if (!decision.goal_event.empty()) {
		RCLCPP_INFO(get_logger(), "%s; solve=%.6f s; cycle=%.6f s", decision.goal_event.c_str(), decision.evidence.solve_seconds,
		            _cycle_seconds);
		if (goal && decision.goal_accepted)
			RCLCPP_INFO(get_logger(), "Online absolute odom target: [%.3f, %.3f, %.3f] m", (*goal).x(), (*goal).y(),
			            (*goal).z());
	}
	publishDecision(decision, state);
}

void ControlNode::publishDecision(const agi::hardware::ControlDecision& decision, const agi::QuadState& state) {
	msg::ControlCommand command;
	if (_simulation_time) {
		command.header.stamp = rosStamp(_control_time);
	} else {
		command.header.stamp = now();
	}
	command.header.frame_id = "base_link";
	command.clock_id = evidenceClockId(_clock_id, _simulation_time);
	command.sequence = ++_sequence;
	// Agilib stores collective thrust as acceleration; expose physical N on ROS.
	command.total_thrust = decision.command.collective_thrust * _params->quad_.m_;
	command.body_rates.x = decision.command.omega.x();
	command.body_rates.y = decision.command.omega.y();
	command.body_rates.z = decision.command.omega.z();
	command.permit_override = !_shadow_only && decision.permit_override;
	command.mode = static_cast<uint8_t>(decision.mode);
	command.evidence = encodeEvidence(decision.evidence);
	command.control_session_start = _session_start;
	command.state_stamp = _state.header.stamp;
	command.state_published_steady_time = _state.published_steady_time;
	command.state_received_steady_time = _state_receive_time;
	command.control_start_steady_time = _cycle_start_time;
	command.control_end_steady_time = _cycle_end_time;
	command.published_steady_time = monotonicSeconds();
	if (_disturbance && command.permit_override) {
		const double issued = _simulation_time ? stampSeconds(command.header.stamp) : command.published_steady_time;
		_disturbance->issued(command.sequence, issued, decision.command.collective_thrust);
	}
	_command_pub->publish(command);
	msg::ComputationStatus computation;
	computation.header = command.header;
	computation.shadow_only = _shadow_only;
	computation.state_valid = decision.state_valid;
	computation.mpc_success = decision.evidence.command_valid;
	computation.controller_type = _params->pipeline_cfg_.outer_controller_cfg.type;
	computation.controller_success = decision.evidence.command_valid;
	computation.warm_cycles = _pilot->warmCycles();
	computation.trajectory_active = decision.trajectory_active;
	computation.hover_stable = decision.trajectory_active && decision.goal_rejection.empty();
	computation.reference_elapsed = decision.reference_elapsed;
	computation.solve_seconds = decision.evidence.solve_seconds;
	computation.cycle_seconds = _cycle_seconds;
	computation.state_age = _control_time - state.t;
	computation.navigation_age = _control_time - stampSeconds(_state.rtk_stamp);
	computation.imu_age = decision.evidence.now - decision.evidence.imu_time;
	computation.state_source = _state.state_source;
	computation.fc_time_usec = _state.fc_time_usec;
	computation.control_session_start = _session_start;
	computation.command_sequence = command.sequence;
	computation.fc_generation = _state.reset_counter;
	computation.fc_session = _state.navigation_session;
	computation.computation_requested = _computation_requested;
	computation.fc_sample_age_before = _sample_age_before;
	computation.fc_sample_age_after = _fc_event_control ? _cycle_end_time - _state.fc_state_sample_steady_time : NAN;
	computation.ignored_states = _fc_schedule.ignored;
	computation.coalesced_states = _fc_schedule.coalesced;
	computation.warm_resets = _warm_resets;
	computation.fc_sample_age = _state.state_source == "fc_fused" ? decision.evidence.now - _state.fc_state_sample_steady_time : NAN;
	computation.fc_receive_age = _state.state_source == "fc_fused" ? decision.evidence.now - _state.fc_state_receive_steady_time : NAN;
	computation.fc_publish_delay =
	        _state.state_source == "fc_fused" ? _state.published_steady_time - _state.fc_state_sample_steady_time : NAN;
	computation.reason = decision.reason;
	if (!_state.readiness_reason.empty()) computation.reason += "; fusion: " + _state.readiness_reason;
	if (!_health.reason.empty()) computation.reason += "; health: " + _health.reason;
	_computation_pub->publish(computation);

	std_msgs::msg::Float64MultiArray diagnostic;
	const auto& evidence = decision.evidence;
	diagnostic.data = {_control_time,
	                   evidence.now,
	                   evidence.now - evidence.imu_time,
	                   _control_time - state.t,
	                   _control_time - stampSeconds(_state.rtk_stamp),
	                   evidence.now - evidence.rc_time,
	                   evidence.solve_seconds,
	                   static_cast<double>(_pilot->warmCycles()),
	                   decision.permit_override ? 1.0 : 0.0,
	                   static_cast<double>(decision.mode),
	                   _disturbance.has_value() ? 1.0 : 0.0,
	                   _disturbance_valid ? 1.0 : 0.0,
	                   _injected_disturbance.x(),
	                   _injected_disturbance.y(),
	                   _injected_disturbance.z()};
	_diagnostic_pub->publish(diagnostic);
	std_msgs::msg::String status;
	status.data = std::string(SafetyGate::name(decision.mode)) + ": " + decision.reason;
	_status_pub->publish(status);
	if (decision.reference.valid()) {
		const auto& reference = decision.reference;
		nav_msgs::msg::Odometry message;
		message.header.stamp = rosStamp(reference.t);
		message.header.frame_id = "odom";
		message.pose.pose.position.x = reference.p.x();
		message.pose.pose.position.y = reference.p.y();
		message.pose.pose.position.z = reference.p.z();
		message.pose.pose.orientation.w = reference.q().w();
		message.pose.pose.orientation.x = reference.q().x();
		message.pose.pose.orientation.y = reference.q().y();
		message.pose.pose.orientation.z = reference.q().z();
		message.twist.twist.linear.x = reference.v.x();
		message.twist.twist.linear.y = reference.v.y();
		message.twist.twist.linear.z = reference.v.z();
		message.twist.twist.angular.x = reference.w.x();
		message.twist.twist.angular.y = reference.w.y();
		message.twist.twist.angular.z = reference.w.z();
		_reference_pub->publish(message);
	}
}

}  // namespace agi_ros2
