#include "agi_ros2/command_output_node.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "agi_ros2/fc_state_evidence.h"
#include "agi_ros2/node_common.h"
#include "agi_ros2/runtime_config.h"
#include "agilib/types/quadrotor.hpp"
#include "agilib/utils/yaml.hpp"

namespace agi_ros2 {
namespace {
constexpr double kUnknownTime = std::numeric_limits<double>::quiet_NaN();
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
constexpr double kGravity = 9.8066;
constexpr double kMocapStateMaxAge = 0.025;
constexpr std::array<uint16_t, 4> kIdleChannels = {1500, 1500, 1000, 1500};
using agi::hardware::NavigationPolicy;
using agi::hardware::SafetyGate;
using agi::hardware::monotonicSeconds;
}  // namespace

CommandOutputNode::CommandOutputNode()
        : Node("command_output"),
          _clock_id(readClockId()),
          _session_start(monotonicSeconds()),
          _command_receive_time(kUnknownTime),
          _authority_receive_time(kUnknownTime),
          _health_receive_time(kUnknownTime),
          _previous_command_time(kUnknownTime),
          _previous_ros_time(kUnknownTime) {
	rcl_interfaces::msg::ParameterDescriptor shadow_descriptor;
	shadow_descriptor.read_only = true;
	_mode = declare_parameter<std::string>("mode", "sitl", shadow_descriptor);
	const auto profile = loadRuntimeConfig(*this, _mode);
	_navigation_policy = declareNavigationPolicy(*this, profile, _mode);
	_observation_delay = declareObservationDelay(*this, profile, false, _navigation_policy == agi::hardware::NavigationPolicy::Mocap);
	_shadow_only = declare_parameter<bool>("shadow_only", profile ? profile->section("flight")["shadow_only"].as<bool>() : false,
	                                       shadow_descriptor);
	const auto policy = _navigation_policy;
	_mavlink_receiver = declareMavlinkReceiver(*this, _mode);
	_latched_receiver = _mavlink_receiver || policy == agi::hardware::NavigationPolicy::FcFused;
	const auto receiver_policy =
	        _mavlink_receiver ? agi::hardware::ReceiverPolicy::MavlinkSwitches
	        : _latched_receiver ? agi::hardware::ReceiverPolicy::LatchedSwitches : agi::hardware::ReceiverPolicy::FreshSamples;
	_gate = std::make_unique<SafetyGate>(policy, _observation_delay, receiver_policy);
	if (_shadow_only && _mode != "hardware") throw std::invalid_argument("shadow_only requires hardware mode");
	if (_mode != "sitl" && _mode != "hardware") {
		throw std::invalid_argument("mode must be sitl or hardware");
	}
	if (_latched_receiver && get_parameter("use_sim_time").as_bool()) {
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
	const auto bridge_file = declare_parameter<std::string>("bridge_config", "betaflight_udp.yaml");
	const auto device = declare_parameter<std::string>(
	        "device", profile && _mode == "hardware" ? profile->section("output")["device"].as<std::string>() : "/dev/ttyAMA0",
	        shadow_descriptor);
	const int baud = declare_parameter<int>(
	        "baud", profile && _mode == "hardware" ? profile->section("output")["baud"].as<int>() : 921600, shadow_descriptor);
	_thrust_model = declare_parameter<std::string>("thrust_model",
	                                               profile && profile->section("flight")["thrust_model"].isDefined()
	                                                       ? profile->section("flight")["thrust_model"].as<std::string>()
	                                                       : "table",
	                                               shadow_descriptor);
	if (_thrust_model != "table" && _thrust_model != "quadratic") {
		throw std::invalid_argument("thrust_model must be table or quadratic");
	}
	if (_thrust_model == "quadratic" && _mode != "hardware") {
		throw std::invalid_argument("quadratic thrust_model requires hardware mode");
	}
	const auto thrust_file =
	        declare_parameter<std::string>("thrust_table",
	                                       profile && _thrust_model == "table" && profile->section("flight")["thrust_table"].isDefined()
	                                               ? profile->resolvePath(profile->section("flight")["thrust_table"].as<std::string>())
	                                               : "",
	                                       shadow_descriptor);
	const bool mapping_loaded = profile ? _bridge_params.load(profile->section("bridge"))
	                                    : _bridge_params.load(std::filesystem::path(params_dir) / bridge_file);
	if (!mapping_loaded) throw std::invalid_argument("Invalid Betaflight channel mapping");
	agi::Quadrotor quad;
	if (profile) {
		quad = profile->loadQuadrotor();
	} else {
		const agi::Yaml pilot_config(std::filesystem::path(params_dir) / pilot_file);
		const auto quad_file = pilot_config["quadrotor"].as<std::string>();
		if (!quad.load(std::filesystem::path(params_dir) / "quads" / quad_file) || !quad.valid())
			throw std::invalid_argument("Invalid vehicle mass configuration");
	}
	_mass = quad.m_;
	if (_mode == "hardware" && (quad.omega_max_ * kRadiansToDegrees - _bridge_params.max_rate_deg_s).maxCoeff() > 1e-3) {
		throw std::invalid_argument("pilot.quadrotor.omega_max exceeds the configured Betaflight ACTUAL maximum rate");
	}
	_mapper = std::make_unique<agi::BetaflightRcMapper>(_bridge_params);
	if (_thrust_model == "quadratic") {
		const auto airframe = declare_parameter<std::string>(
		        "thrust_quadratic.airframe",
		        profile && profile->section("flight")["thrust_quadratic"]["airframe"].isDefined()
		                ? profile->section("flight")["thrust_quadratic"]["airframe"].as<std::string>()
		                : "small",
		        shadow_descriptor);
		if (airframe != "small" && airframe != "big") {
			throw std::invalid_argument("thrust_quadratic.airframe must be small or big");
		}
		const auto model_parameter = [&](const std::string& name) {
			double value = std::numeric_limits<double>::quiet_NaN();
			if (profile && profile->section("flight")["thrust_quadratic"][name].isDefined()) {
				const auto configured = profile->section("flight")["thrust_quadratic"][name];
				value = configured.as<double>();
				// The legacy YAML numeric parser accepts suffixes; reject them here
				// so direct-node configuration agrees with launch validation.
				const std::string text = configured.as<std::string>();
				size_t parsed = 0;
				std::stod(text, &parsed);
				if (parsed != text.size()) throw std::invalid_argument("Invalid thrust_quadratic." + name);
			}
			return declare_parameter<double>("thrust_quadratic." + name, value, shadow_descriptor);
		};
		const double a1_n = airframe == "small" ? model_parameter("a1_n") : 0.0;
		const double a2_n = airframe == "small" ? model_parameter("a2_n") : 0.0;
		const double a3_n = airframe == "small" ? model_parameter("a3_n") : 0.0;
		const double reference_voltage_v = model_parameter("reference_voltage_v");
		const double voltage_exponent_p = model_parameter("voltage_exponent_p");
		_quadratic_thrust = std::make_unique<agi::hardware::QuadraticThrustModel>(
		        a1_n, a2_n, a3_n, reference_voltage_v, voltage_exponent_p, _bridge_params.min_check, airframe);
		_thrust_model_source = airframe == "big" ? "manufacturer_hover_fit" : "measured_cubic";
		if (airframe == "big") {
			RCLCPP_WARN(get_logger(),
			            "Thrust model: quadratic, airframe=big (manufacturer_hover_fit), reference_voltage_v=%.12g, "
			            "voltage_exponent_p=%.12g; manufacturer shape anchored to 2.4 kg hover at raw RC 1348.2696014, "
			            "21.6564 V; other inputs/voltages extrapolated; voltage exponent unidentified "
			            "(p=0 disables compensation; reference voltage is nominal)",
			            reference_voltage_v, voltage_exponent_p);
		} else {
			RCLCPP_WARN(get_logger(),
			            "Thrust model: quadratic, airframe=small (measured_cubic), a1_n=%.12g, a2_n=%.12g, a3_n=%.12g, "
			            "reference_voltage_v=%.12g, voltage_exponent_p=%.12g; full-range cubic with voltage compensation",
			            a1_n, a2_n, a3_n, reference_voltage_v, voltage_exponent_p);
		}
	} else if (!thrust_file.empty()) {
		loadThrustTable(thrust_file);
	}
	if (_mode == "hardware") {
		if (!_thrust && !_quadratic_thrust && !_shadow_only) {
			throw std::invalid_argument("Hardware output requires a thrust_table");
		}
		_msp = std::make_unique<agi::hardware::BetaflightMspBridge>(device, baud, policy, _observation_delay, receiver_policy);
	} else {
		_destination.sin_family = AF_INET;
		_destination.sin_port = htons(_bridge_params.port);
		if (inet_pton(AF_INET, _bridge_params.host.c_str(), &_destination.sin_addr) != 1) {
			throw std::invalid_argument("Invalid UDP destination address");
		}
		_socket_fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
		if (_socket_fd < 0) {
			throw std::runtime_error("Cannot open SITL UDP socket");
		}
	}
	_status_pub = create_publisher<msg::OutputStatus>("output_status", 1);
	_timing_pub = create_publisher<msg::OutputTiming>("output_timing", 100);
	_command_sub = create_subscription<msg::ControlCommand>("control_command", 1,
	                                                        std::bind(&CommandOutputNode::onCommand, this, std::placeholders::_1));
	_authority_sub = create_subscription<msg::Authority>("authority", 1, [this](msg::Authority::ConstSharedPtr message) {
		_authority_session_changed = _latched_receiver && _authority.session_id != message->session_id;
		const bool revoke = _authority_session_changed || (_latched_receiver && !message->receiver_valid) || message->kill ||
		                    !message->armed || (_mavlink_receiver && !message->arm_switch) ||
		                    message->auto_switch != _authority.auto_switch || !message->rc_link;
		_authority = *message;
		_authority_receive_time = monotonicSeconds();
		if (revoke) {
			processOutput();
		}
	});
	if (_mode == "sitl" && _mavlink_receiver) {
		_sitl_receiver_sub = create_subscription<msg::Authority>(
		        "sitl/receiver_input", 1, [this](msg::Authority::ConstSharedPtr message) {
			        _sitl_receiver = *message;
			        if (_override_active &&
			            (message->kill || !message->rc_link || !message->arm_switch || !message->auto_switch)) {
				        processOutput();
			        }
		        });
	}
	if (policy == NavigationPolicy::FcFused || policy == NavigationPolicy::Mocap) {
		_fused_state_sub = create_subscription<msg::FusedState>(
		        "fused_state", 1, std::bind(&CommandOutputNode::onFusedState, this, std::placeholders::_1));
	}
	_health_sub = create_subscription<msg::Health>("health", 1, [this](msg::Health::ConstSharedPtr message) {
		_health = *message;
		_health_receive_time = monotonicSeconds();
		const bool navigation_ready =
		        _navigation_policy == NavigationPolicy::FcFused ? _health.fc_estimator_healthy
			: _navigation_policy == NavigationPolicy::Mocap ? _health.fc_imu_ready
			: _navigation_policy == NavigationPolicy::Gnss
		                ? (_mode == "hardware" ? _health.fc_imu_ready
		                                       : (_health.imu_ready && _health.estimator_ready && _health.navigation_ready))
		                : (_health.imu_calibrated && _health.converged);
		if (!navigation_ready || (_mode != "hardware" && !_health.config_verified) || !_health.thrust_mapping_ready ||
		    (_mode != "hardware" && !_health.geofence_ok) || !_health.transport_healthy ||
		    (_mode == "hardware" && (!std::isfinite(_health.battery_voltage) || _health.battery_voltage <= 0)))
			processOutput();
	});
	if (_msp) {
		_telemetry = std::make_unique<MspTelemetry>(*this, false);
		_msp_timer = create_wall_timer(std::chrono::milliseconds(1), [this] {
			// RC stays on the 100 Hz control-command callback: adding another
			// independent 10 ms wait would age the command's IMU evidence.
			_telemetry->tick(*_msp, monotonicSeconds() + 0.0025);
			if (!_telemetry->healthy() && _transport_healthy) {
				_transport_healthy = false;
				reportFault("MSP override transport failed");
				processOutput();
			}
		});
	}
	_watchdog = create_wall_timer(std::chrono::milliseconds(_navigation_policy == agi::hardware::NavigationPolicy::FcFused ? 1 : 5),
	                              std::bind(&CommandOutputNode::watchdog, this));
}

CommandOutputNode::~CommandOutputNode() {
	if (_socket_fd >= 0) {
		sendUdp(kIdleChannels, false);
		close(_socket_fd);
	}
	// Closing MSP lets the firmware's override lease expire.
}

void CommandOutputNode::loadThrustTable(const std::string& filename) {
	std::ifstream input(filename);
	if (!input) {
		throw std::invalid_argument("Cannot open thrust calibration table");
	}
	std::vector<double> voltages;
	std::vector<double> pwm;
	std::vector<std::vector<double>> forces;
	std::string line;
	bool first = true;
	while (std::getline(input, line)) {
		std::replace(line.begin(), line.end(), ',', ' ');
		std::istringstream row_stream(line);
		double value;
		std::vector<double> row;
		while (row_stream >> value) {
			row.push_back(value);
		}
		if (!row_stream.eof() || row.size() < 3) {
			throw std::invalid_argument("Invalid thrust calibration row");
		}
		if (first) {
			pwm.assign(row.begin() + 1, row.end());
			first = false;
		} else {
			voltages.push_back(row.front());
			forces.emplace_back(row.begin() + 1, row.end());
		}
	}
	_thrust = std::make_unique<agi::hardware::ThrustTable>(voltages, pwm, forces);
}

void CommandOutputNode::onCommand(msg::ControlCommand::ConstSharedPtr message) {
	const double received = monotonicSeconds();
	if (message->clock_id != evidenceClockId(_clock_id, _simulation_time) || !std::isfinite(message->evidence.now) ||
	    (_timing_checks && _simulation_time && message->evidence.now > now().seconds() + 0.010) ||
	    (std::isfinite(_previous_command_time) && message->evidence.now <= _previous_command_time)) {
		return;
	}
	_previous_command_time = message->evidence.now;
	_command = *message;
	_command_receive_time = received;
	_output_check_time = NAN;
	processOutput(true);
	msg::OutputTiming timing;
	timing.header.stamp = now();
	timing.clock_id = _clock_id;
	timing.control_session_start = _command.control_session_start;
	timing.command_sequence = _command.sequence;
	timing.state_stamp = _command.state_stamp;
	timing.command_published_steady_time = _command.published_steady_time;
	timing.command_received_steady_time = received;
	timing.output_check_steady_time = _output_check_time;
	timing.output_finished_steady_time = monotonicSeconds();
	timing.imu_receive_steady_time = _simulation_time ? NAN : _command.evidence.imu_time;
	timing.override_active = _override_active;
	timing.fault_count = _fault_count;
	timing.reason = _reason;
	_timing_pub->publish(timing);
}

void CommandOutputNode::onFusedState(msg::FusedState::ConstSharedPtr message) {
	const bool changed = _fused_state.reset_counter != message->reset_counter ||
	                     _fused_state.navigation_session != message->navigation_session;
	if (_navigation_policy == NavigationPolicy::FcFused) {
		_fused_state = *message;
		if (changed || !message->fc_state_valid) processOutput();
		return;
	}
	const double wall = monotonicSeconds();
	const bool was_ready = mocapStateReady(wall);
	_fused_state = *message;
	if (changed) {
		// A reset or session change invalidates the cached command.
		_mocap_epoch_observed_time = wall;
	}
	if (changed || ((was_ready || _override_active) && !mocapStateReady(wall))) processOutput();
}

std::array<uint16_t, 4> CommandOutputNode::mapCommand() const {
	if (!std::isfinite(_command.total_thrust) || _command.total_thrust < 0 || !std::isfinite(_command.body_rates.x) ||
	    !std::isfinite(_command.body_rates.y) || !std::isfinite(_command.body_rates.z)) {
		throw std::invalid_argument("Nonfinite or negative thrust/rates command");
	}
	if (_mode == "hardware") {
		const agi::Vector<3> rates(_command.body_rates.x, _command.body_rates.y, _command.body_rates.z);
		if ((rates.cwiseAbs() * kRadiansToDegrees - _bridge_params.max_rate_deg_s).maxCoeff() > 1e-3)
			throw std::out_of_range("Requested body rate exceeds the calibrated Betaflight ACTUAL rate envelope");
	}
	std::array<uint16_t, 4> channels = kIdleChannels;
	channels[0] = _mapper->rateToPwm(_mapper->inverseActualRate(_command.body_rates.x * kRadiansToDegrees, 0), _bridge_params.deadband);
	// Betaflight reverses RC yaw internally in both hardware and SITL; body rates are FLU.
	channels[1] = _mapper->rateToPwm(_mapper->inverseActualRate(_command.body_rates.y * kRadiansToDegrees, 1), _bridge_params.deadband);
	channels[3] =
	        _mapper->rateToPwm(_mapper->inverseActualRate(-_command.body_rates.z * kRadiansToDegrees, 2), _bridge_params.yaw_deadband);
	const double acceleration = _command.total_thrust / _mass;
	if (_msp) {
		if (!std::isfinite(_health.battery_voltage) || _health.battery_voltage <= 0) {
			throw std::out_of_range("Battery voltage unavailable/stale/nonpositive");
		}
		channels[2] = _quadratic_thrust ? _quadratic_thrust->totalThrustToRc(_command.total_thrust, _health.battery_voltage)
		                                : _thrust->collectiveThrustToRc(acceleration, _mass, _health.battery_voltage);
	} else {
		const double motor = (_bridge_params.motor_idle + (1 - _bridge_params.motor_idle) * _bridge_params.hover_throttle) *
		                     std::sqrt(acceleration / kGravity);
		channels[2] = static_cast<uint16_t>(
		        std::lround(_bridge_params.min_check +
			            (2000 - _bridge_params.min_check) *
			                    std::clamp((motor - _bridge_params.motor_idle) / (1 - _bridge_params.motor_idle), 0.0, 1.0)));
	}
	return channels;
}

void CommandOutputNode::reportFault(const std::string& reason) {
	++_fault_count;
	_reason = reason;
	_last_fault = reason;
}

bool CommandOutputNode::mocapStateReady(double wall) const {
	const auto& state = _fused_state;
	return state.clock_id == _clock_id && state.header.frame_id == "odom" && state.state_source == "mocap" &&
	       state.navigation_source == "mocap" && !state.navigation_session.empty() && state.initialized && state.imu_ready &&
	       state.estimator_ready && state.navigation_ready && state.navigation_accuracy_ok && state.accuracy_known &&
	       state.heading_valid && state.clock_aligned && SafetyGate::fresh(wall, state.imu_sample_steady_time, kMocapStateMaxAge) &&
	       SafetyGate::fresh(wall, state.published_steady_time, kMocapStateMaxAge);
}

void CommandOutputNode::processOutput(bool new_command) {
	// Independent hardware interlock, including forged permit_override messages.
	if (_shadow_only) {
		_override_active = false;
		_reason = "Shadow only: serial control frames disabled";
		publishStatus();
		return;
	}
	const auto timely = [this](double now, double sample, double limit) {
		return SafetyGate::fresh(now, sample, limit, _timing_checks);
	};
	const double ros_time = alignedRosTime(*this, std::max({stampSeconds(_authority.header.stamp), stampSeconds(_health.header.stamp),
	                                                        stampSeconds(_command.header.stamp)}));
	auto evidence = decodeEvidence(_command.evidence);
	evidence.timing_checks = _timing_checks;
	const double wall = monotonicSeconds();
	_output_check_time = wall;
	evidence.now = _simulation_time ? ros_time : wall;
	const bool command_fresh =
	        _command.clock_id == evidenceClockId(_clock_id, _simulation_time) && _command.header.frame_id == "base_link" &&
	        timely(wall, _command_receive_time, _simulation_time ? kSitlWallTimeout : 0.025) &&
	        timely(evidence.now, _command.evidence.now, 0.025) && timely(ros_time, stampSeconds(_command.header.stamp), 0.025);
	const bool receiver_valid = _authority.receiver_valid && !_authority.session_id.empty() && !_authority_session_changed &&
	                            (!_latched_receiver || _authority.clock_id == _clock_id);
	// Current physical authority replaces the command's receiver snapshot, not
	// its command/state epochs. Session and ARM/AUTO matching still apply below.
	agi::hardware::Evidence receiver;
	receiver.now = evidence.now;
	receiver.timing_checks = _timing_checks;
	receiver.receiver_valid = receiver_valid;
	receiver.rc_link = _authority.rc_link &&
	                   timely(wall, _authority_receive_time, _simulation_time ? kSitlWallTimeout : SafetyGate::kReceiverEvidenceMaxAge);
	receiver.rc_time = _latched_receiver ? _authority.rc_request_steady_time : stampSeconds(_authority.header.stamp);
	receiver.status_time = _authority.status_request_steady_time;
	// FreshSamples uses ROS time for the Authority header, including non-clock SITL.
	if (!_latched_receiver) receiver.now = ros_time;
	const bool rc_fresh = !SafetyGate::receiverFailure(
	        receiver, _latched_receiver ? agi::hardware::ReceiverPolicy::LatchedSwitches : agi::hardware::ReceiverPolicy::FreshSamples);
	const bool sitl_mavlink = _mode == "sitl" && _mavlink_receiver;
	const bool sitl_input_fresh =
	        sitl_mavlink && _sitl_receiver.receiver_valid && _sitl_receiver.rc_link && _sitl_receiver.clock_id == _clock_id &&
	        SafetyGate::fresh(wall, _sitl_receiver.rc_request_steady_time, .100);
	const bool sitl_manual = sitl_input_fresh && !_sitl_receiver.kill;
	const bool sitl_arm = sitl_manual && _sitl_receiver.arm_switch;
	const bool sitl_auto = sitl_manual && _sitl_receiver.auto_switch;
	const bool health_fresh = timely(wall, _health_receive_time, _simulation_time ? kSitlWallTimeout : 0.2) &&
	                          timely(ros_time, stampSeconds(_health.header.stamp), 0.2);
	// New authority can revoke old commands immediately, but never authorize a
	// command computed under a different ARM/AUTO state.
	const bool authority_matches = evidence.armed == _authority.armed && evidence.auto_switch == _authority.auto_switch;
	// Authority and command travel on different DDS topics. A new AUTO edge
	// may arrive before its matching control decision (or vice versa). Wait for
	// that pair without consuming the healthy low edge. Never defer a revocation
	// while output is active, and never extend the command's original deadline.
	if (command_fresh && !authority_matches && !_override_active && rc_fresh && _authority.armed &&
	    (!_mavlink_receiver || _authority.arm_switch) && !_authority.kill &&
	    (!sitl_mavlink || (sitl_arm && sitl_auto == _authority.auto_switch))) {
		publishStatus();
		return;
	}
	evidence.receiver_valid = evidence.receiver_valid && receiver_valid;
	_authority_session_changed = false;
	evidence.rc_link = evidence.rc_link && rc_fresh;
	if (_latched_receiver) {
		evidence.rc_time = receiver.rc_time;
		evidence.status_time = receiver.status_time;
	}
	evidence.kill = evidence.kill || _authority.kill;
	evidence.armed = evidence.armed && _authority.armed;
	evidence.arm_switch = evidence.arm_switch && _authority.arm_switch;
	evidence.auto_switch = _authority.auto_switch;
	// Battery freshness is encoded as NaN by the hardware evidence producer.
	const bool battery_valid = _mode != "hardware" || (std::isfinite(_health.battery_voltage) && _health.battery_voltage > 0);
	evidence.command_valid = evidence.command_valid && command_fresh && authority_matches && battery_valid &&
	                         (!_authority.auto_switch || _command.permit_override);
	if (sitl_mavlink) {
		evidence.kill = evidence.kill || !sitl_manual;
		evidence.arm_switch = evidence.arm_switch && sitl_arm;
		evidence.command_valid = evidence.command_valid && (!_authority.auto_switch || sitl_auto);
	}
	// Health freshness is a single interlock for all fields below.
	evidence.msp_healthy = evidence.msp_healthy && _transport_healthy && health_fresh && _health.transport_healthy;
	evidence.config_verified = evidence.config_verified && _health.config_verified;
	evidence.msp_healthy = evidence.msp_healthy && (_mode == "hardware" || !_mavlink_receiver || evidence.config_verified);
	evidence.geofence_ok = evidence.geofence_ok && (_mode == "hardware" || _health.geofence_ok);
	evidence.thrust_calibrated = evidence.thrust_calibrated && _health.thrust_calibrated;
	evidence.thrust_mapping_ready =
	        evidence.thrust_mapping_ready && _health.thrust_mapping_ready && (_mode == "sitl" || _thrust || _quadratic_thrust);
	evidence.imu_calibrated = evidence.imu_calibrated && _health.imu_calibrated;
	evidence.converged = evidence.converged && _health.converged;
	evidence.imu_ready = evidence.imu_ready && (_mode == "hardware" ? _health.fc_imu_ready : _health.imu_ready);
	evidence.estimator_ready = evidence.estimator_ready && (_mode == "hardware" || _health.estimator_ready);
	evidence.navigation_ready = evidence.navigation_ready && (_mode == "hardware" || _health.navigation_ready);
	if (_navigation_policy == NavigationPolicy::Mocap) {
		const double command_state_time = _command.state_published_steady_time;
		evidence.navigation_ready = evidence.navigation_ready && mocapStateReady(wall) &&
		                            command_state_time >= _mocap_epoch_observed_time && command_state_time <= _command.evidence.now;
	}
	if (_navigation_policy == NavigationPolicy::FcFused) {
		agi::hardware::Evidence latest;
		latest.now = wall;
		setFcEvidence(_fused_state, latest);
		evidence.fc_valid = evidence.fc_valid && _fused_state.clock_id == _clock_id &&
		                    !SafetyGate::fcFailure(latest, agi::hardware::FcStateCheck::Hold) &&
		                    evidence.fc_session == latest.fc_session && evidence.fc_generation == latest.fc_generation &&
		                    evidence.fc_reset_counter == latest.fc_reset_counter;
	}
	bool active = _gate->update(evidence, agi::hardware::FcStateCheck::CommandHold) && _command.permit_override;
	// Heartbeats and watchdog callbacks may revoke, but never transmit another
	// copy of a healthy hardware command or claim a new physical write.
	if (active && !new_command && _msp) {
		publishStatus();
		return;
	}
	const auto faults_before = _fault_count;
	auto channels = kIdleChannels;
	if (active) {
		try {
			channels = mapCommand();
		} catch (const std::exception& error) {
			reportFault(error.what());
			evidence.command_valid = false;
			_gate->update(evidence, agi::hardware::FcStateCheck::CommandHold);
			active = false;
		}
	}
	// An upstream callback may already have recorded the specific failure.
	// Keep that cause until it has been published, instead of replacing it with a generic revocation.
	if (_override_active && !active && _authority.auto_switch && !_authority.kill && _fault_count == faults_before &&
	    _fault_count == _last_status_fault_count) {
		reportFault("Output revoked: " + _gate->reason());
	}
	if (_authority.auto_switch && !active) {
		evidence.command_valid = false;
	}
	if (_msp) {
		// The MSP bridge has its own gate, which must also observe healthy AUTO
		// low.
		const uint64_t previous_errors = _msp->errors();
		const bool sent = _msp->sendOverride(channels, evidence, monotonicSeconds() + 0.002);
		if (_telemetry) _telemetry->recordWrite(*_msp, _command.sequence, _command.control_session_start);
		if (sent && _telemetry) _telemetry->sentRc(channels, _msp->errors());
		if (active && !sent) {
			reportFault("MSP output rejected or write failed");
			if (_msp->errors() != previous_errors) {
				_transport_healthy = false;
			}
			active = false;
		}
	} else if (!sitl_mavlink || sitl_input_fresh) {
		bool arm = sitl_arm;
		if (sitl_mavlink) {
			// Forward receiver switches while MAVLink confirms them. On AUTO
			// revocation, the simulator returns to the pilot's current sticks.
			if (!active && sitl_manual) channels = _sitl_receiver.manual_aetr;
		} else {
			if (!active && rc_fresh && !_authority.kill && !_authority.auto_switch) channels = _authority.manual_aetr;
			arm = rc_fresh && !_authority.kill && _authority.armed && (!_authority.auto_switch || active);
		}
		if (!sendUdp(channels, arm, sitl_auto)) {
			if (_transport_healthy) {
				reportFault("UDP send failed");
			}
			_transport_healthy = false;
			active = false;
		}
	}
	_override_active = active;
	if (active) {
		_reason = "Authorized output";
	} else if (_fault_count != _last_status_fault_count) {
		// Publish the new fault before later conservative state summaries.
		// A successful gate check can still be followed by a failed write.
		_reason = _last_fault;
	} else if (!rc_fresh) {
		const auto* reason =
		        _mavlink_receiver ? "Receiver evidence unavailable or FC/link fault" : "RC timeout/link unavailable: SITL disarms";
		_reason = reason +
		          std::string(" ages=") + std::to_string(wall - _authority_receive_time) + "," +
		          std::to_string(ros_time - stampSeconds(_authority.header.stamp));
	} else if (_authority.kill || !_authority.armed || (_mavlink_receiver && !_authority.arm_switch)) {
		_reason = "Receiver KILL, ARM request low or FC disarmed";
	} else if (_authority.auto_switch) {
		_reason = "AUTO rejected: " + _gate->reason();
	} else {
		_reason = "Manual receiver passthrough";
	}
	publishStatus();
}

void CommandOutputNode::watchdog() {
	const auto timely = [this](double now, double sample, double limit) {
		return SafetyGate::fresh(now, sample, limit, _timing_checks);
	};
	// Short SITL stalls freeze acquisition/command age, not the independent
	// wall liveness deadline. Hardware keeps its original 25 ms deadline.
	const double wall = monotonicSeconds();
	const double ros_time = now().seconds();
	if (_simulation_time && std::isfinite(_previous_ros_time) && ros_time < _previous_ros_time) {
		// Invalidate the old epoch, but allow new lower timestamps after the
		// required healthy AUTO-low/high recovery cycle.
		_command = msg::ControlCommand();
		_previous_command_time = kUnknownTime;
		processOutput();
	}
	_previous_ros_time = ros_time;
	const double safety_now = _simulation_time ? ros_time : wall;
	// Source-sample hold expiry and command expiry use different epochs.
	// Recheck both even if an adapter invalid event is overwritten at depth 1.
	if (_navigation_policy == NavigationPolicy::FcFused || !_timing_checks ||
	    (_navigation_policy == NavigationPolicy::Mocap && _override_active && !mocapStateReady(wall)) ||
	    !timely(wall, _command_receive_time, _simulation_time ? kSitlWallTimeout : 0.025) ||
	    !timely(safety_now, _command.evidence.now, 0.025)) {
		processOutput();
	} else {
		publishStatus();
	}
}

void CommandOutputNode::publishStatus() {
	const double wall = monotonicSeconds();
	if (wall - _last_status_time < .020 && _reason == _last_status_reason && _fault_count == _last_status_fault_count &&
	    _override_active == _last_status_active)
		return;
	_last_status_time = wall;
	_last_status_reason = _reason;
	_last_status_fault_count = _fault_count;
	_last_status_active = _override_active;
	msg::OutputStatus status;
	status.header.stamp = now();
	status.clock_id = _clock_id;
	status.steady_time = monotonicSeconds();
	status.output_check_steady_time = _output_check_time;
	status.control_session_start = _command.control_session_start;
	status.command_sequence = _command.sequence;
	status.fc_sample_age_at_check = _navigation_policy == agi::hardware::NavigationPolicy::FcFused
	                                        ? _output_check_time - _command.evidence.fc_sample_time
	                                        : NAN;
	status.fc_generation = _command.evidence.fc_generation;
	status.fc_session = _command.evidence.fc_session;
	status.transport_healthy = _transport_healthy;
	status.thrust_calibrated = _mode == "sitl" || static_cast<bool>(_thrust);
	status.thrust_mapping_ready = _mode == "sitl" || _thrust || _quadratic_thrust;
	status.thrust_model = _mode == "sitl" ? "sitl" : _thrust_model;
	status.thrust_model_source = _mode == "sitl"     ? "simulation"
	                             : _quadratic_thrust ? _thrust_model_source
	                             : _thrust           ? "measured_table"
	                                                 : "unavailable";
	status.fault_count = _fault_count;
	status.session_start = _session_start;
	status.override_active = _override_active;
	status.reason = _reason;
	status.last_fault = _last_fault;
	status.write_seconds = _msp ? _msp->lastWriteSeconds() : 0.0;
	status.command_age = (_simulation_time ? now().seconds() : wall) - _command.evidence.command_time;
	_status_pub->publish(status);
}

bool CommandOutputNode::sendUdp(const std::array<uint16_t, 4>& channels, bool arm, bool auto_switch) {
	std::array<uint8_t, 40> bytes{};
	const double time = monotonicSeconds();
	uint64_t bits;
	static_assert(sizeof(bits) == sizeof(time));
	std::memcpy(&bits, &time, sizeof(bits));
	for (int i = 0; i < 8; ++i) {
		bytes[i] = (bits >> (8 * i)) & 255;
	}
	for (int i = 0; i < 16; ++i) {
		uint16_t value = i < 4 ? channels[i] : 1000;
		if ((i == 4 && arm) || (i == 7 && auto_switch)) {
			value = 2000;
		}
		if (value < 1000 || value > 2000) {
			value = 1000;
		}
		bytes[8 + 2 * i] = value & 255;
		bytes[9 + 2 * i] = value >> 8;
	}
	return sendto(_socket_fd, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&_destination), sizeof(_destination)) ==
	       static_cast<ssize_t>(bytes.size());
}

}  // namespace agi_ros2
