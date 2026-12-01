#ifndef AGI_ROS2_COMMAND_OUTPUT_NODE_H_
#define AGI_ROS2_COMMAND_OUTPUT_NODE_H_

#include <netinet/in.h>

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "agi_ros2/msg/authority.hpp"
#include "agi_ros2/msg/control_command.hpp"
#include "agi_ros2/msg/fused_state.hpp"
#include "agi_ros2/msg/health.hpp"
#include "agi_ros2/msg/output_status.hpp"
#include "agi_ros2/msg/output_timing.hpp"
#include "agi_ros2/msp_telemetry.h"
#include "agilib/bridge/betaflight/betaflight_msp_bridge.hpp"
#include "agilib/bridge/betaflight/betaflight_rc_mapper.hpp"
#include "agilib/bridge/betaflight/hardware_safety.hpp"
#include "agilib/bridge/betaflight/quadratic_thrust_model.h"
#include "agilib/bridge/betaflight/thrust_table.hpp"
#include "agilib/bridge/betaflight_udp/betaflight_udp_bridge_params.hpp"
#include "rclcpp/rclcpp.hpp"

namespace agi_ros2 {

// A single-threaded executor owns transport construction, I/O and destruction.
class CommandOutputNode final : public rclcpp::Node {
public:
	CommandOutputNode();
	~CommandOutputNode() override;

private:
	void loadThrustTable(const std::string& filename);
	void onCommand(msg::ControlCommand::ConstSharedPtr message);
	void onFusedState(msg::FusedState::ConstSharedPtr message);
	bool mocapStateReady(double wall) const;
	void processOutput(bool new_command = false);
	void watchdog();
	void publishStatus();
	void reportFault(const std::string& reason);
	std::array<uint16_t, 4> mapCommand() const;
	bool sendUdp(const std::array<uint16_t, 4>& channels, bool arm, bool auto_switch = false);

	const std::string _clock_id;
	const double _session_start;
	std::string _mode;
	std::string _thrust_model;
	std::string _thrust_model_source;
	bool _shadow_only = false;
	bool _simulation_time = false;
	bool _latched_receiver = false;
	bool _mavlink_receiver = false;
	bool _timing_checks = true;
	agi::hardware::NavigationPolicy _navigation_policy = agi::hardware::NavigationPolicy::Rtk;
	double _mass = 0.0;
	double _observation_delay = 0.0;
	int _socket_fd = -1;
	sockaddr_in _destination{};
	agi::BetaflightUdpBridgeParams _bridge_params;
	std::unique_ptr<agi::BetaflightRcMapper> _mapper;
	std::unique_ptr<agi::hardware::BetaflightMspBridge> _msp;
	std::unique_ptr<MspTelemetry> _telemetry;
	rclcpp::TimerBase::SharedPtr _msp_timer;
	std::unique_ptr<agi::hardware::ThrustTable> _thrust;
	std::unique_ptr<agi::hardware::QuadraticThrustModel> _quadratic_thrust;
	std::unique_ptr<agi::hardware::SafetyGate> _gate;
	msg::ControlCommand _command;
	msg::Authority _authority;
	msg::Authority _sitl_receiver;
	msg::Health _health;
	msg::FusedState _fused_state;
	rclcpp::Subscription<msg::FusedState>::SharedPtr _fused_state_sub;
	double _mocap_epoch_observed_time = NAN;
	double _command_receive_time;
	double _output_check_time = NAN;
	double _authority_receive_time;
	double _health_receive_time;
	double _previous_command_time;
	double _previous_ros_time;
	bool _transport_healthy = true;
	bool _override_active = false;
	bool _authority_session_changed = false;
	uint64_t _fault_count = 0;
	std::string _reason = "Waiting for control and authority";
	std::string _last_fault;
	double _last_status_time = 0.0;
	std::string _last_status_reason;
	uint64_t _last_status_fault_count = 0;
	bool _last_status_active = false;
	rclcpp::Subscription<msg::ControlCommand>::SharedPtr _command_sub;
	rclcpp::Subscription<msg::Authority>::SharedPtr _authority_sub;
	rclcpp::Subscription<msg::Authority>::SharedPtr _sitl_receiver_sub;
	rclcpp::Subscription<msg::Health>::SharedPtr _health_sub;
	rclcpp::Publisher<msg::OutputStatus>::SharedPtr _status_pub;
	rclcpp::Publisher<msg::OutputTiming>::SharedPtr _timing_pub;
	rclcpp::TimerBase::SharedPtr _watchdog;
};

}  // namespace agi_ros2

#endif  // AGI_ROS2_COMMAND_OUTPUT_NODE_H_
