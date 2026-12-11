#ifndef AGI_ROS2_CONTROL_NODE_H_
#define AGI_ROS2_CONTROL_NODE_H_

#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "agi_ros2/control_disturbance.h"
#include "agi_ros2/fc_control_schedule.h"
#include "agi_ros2/msg/authority.hpp"
#include "agi_ros2/msg/computation_status.hpp"
#include "agi_ros2/msg/control_command.hpp"
#include "agi_ros2/msg/fused_state.hpp"
#include "agi_ros2/msg/geographic_goal.hpp"
#include "agi_ros2/msg/geographic_route.hpp"
#include "agi_ros2/msg/goal_status.hpp"
#include "agi_ros2/msg/health.hpp"
#include "agi_ros2/msg/navigation_origin.hpp"
#include "agi_ros2/msg/output_status.hpp"
#include "agi_ros2/msg/output_timing.hpp"
#include "agi_ros2/srv/execute_trajectory.hpp"
#include "agilib/pilot/hardware_pilot.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace agi_ros2 {

// Owns trajectory tracking and the authority FSM; never opens a transport.
class ControlNode final : public rclcpp::Node {
public:
	ControlNode();

private:
	void getRuntimeParameters(const std::shared_ptr<rcl_interfaces::srv::GetParameters::Request> request,
	                          std::shared_ptr<rcl_interfaces::srv::GetParameters::Response> response);
	void setRuntimeParameters(const std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Request> request,
	                          std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Response> response);
	rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr _get_runtime_parameters;
	rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr _set_runtime_parameters;
	void executeTrajectory(const std::shared_ptr<srv::ExecuteTrajectory::Request> request,
	                       std::shared_ptr<srv::ExecuteTrajectory::Response> response);
	rclcpp::Service<srv::ExecuteTrajectory>::SharedPtr _execute_trajectory;
	std::future<std::shared_ptr<agi::SampledTrajectory>> _trajectory_load;
	bool _pending_trajectory = false;
	std::string _trajectory_filename;
	void onAuthority(msg::Authority::ConstSharedPtr message);
	void onState(msg::FusedState::ConstSharedPtr message);
	void onOutputStatus(msg::OutputStatus::ConstSharedPtr message);
	void onGoToPosition(geometry_msgs::msg::PointStamped::ConstSharedPtr message);
	void onPauseHover(std_msgs::msg::Empty::ConstSharedPtr message);
	void onLand(std_msgs::msg::Empty::ConstSharedPtr message);
	void clearArmOrigin();
	agi::Vector<3> armRelativeTarget(double height) const;
	void onGeographicGoal(msg::GeographicGoal::ConstSharedPtr message);
	void onGeographicRoute(msg::GeographicRoute::ConstSharedPtr message);
	bool enqueueRoute(const agi::hardware::OnlineRoute& route, const std::string& frame, bool multi = true);
	void onOrigin(msg::NavigationOrigin::ConstSharedPtr message);
	bool enqueueGoal(const agi::Vector<3>& target, const std::string& frame);
	void clearPendingGoal(const char* reason);
	void beginGoalRequest(const char* source, const std::string& frame);
	void publishGoalStatus();
	void updateGoalStatus(const agi::hardware::ControlDecision& decision, const std::optional<agi::Vector<3>>& goal, bool pause,
	                      bool route, const std::string& trajectory);
	void tick();
	void dispatchFcState();
	void runCycle(bool computation_requested);
	void publishDecision(const agi::hardware::ControlDecision& decision, const agi::QuadState& state);

	const std::string _clock_id;
	const double _session_start;
	double _state_receive_time = NAN;
	double _cycle_start_time = NAN;
	std::string _mode;
	bool _shadow_only = false;
	bool _simulation_time = false;
	bool _timing_checks = true;
	bool _fc_event_control = false;
	bool _mavlink_receiver = false;
	FcControlSchedule _fc_schedule;
	double _cycle_end_time = NAN;
	double _sample_age_before = NAN;
	bool _computation_requested = false;
	uint64_t _warm_resets = 0;
	bool _fc_fault_reported = false;
	double _last_fault_publication = NAN;
	agi::hardware::NavigationPolicy _navigation_policy = agi::hardware::NavigationPolicy::Rtk;
	double _cycle_seconds = 0.0;
	double _observation_delay = 0.0;
	std::vector<double> _geofence_min;
	std::vector<double> _geofence_max;
	std::unique_ptr<agi::PilotParams> _params;
	std::unique_ptr<agi::hardware::HardwarePilot> _pilot;
	std::optional<ControlDisturbance> _disturbance;
	bool _disturbance_valid = false;
	agi::Vector<3> _injected_disturbance = agi::Vector<3>::Zero();
	double _control_time = 0.0;
	double _previous_clock;
	double _authority_receive_time;
	double _health_receive_time;
	double _output_receive_time;
	bool _output_fault = false;
	bool _observed_disarmed = false;
	double _arm_observed_time = NAN;
	uint64_t _sequence = 0;
	msg::FusedState _state;
	msg::Authority _authority;
	msg::Health _health;
	msg::OutputStatus _output;
	msg::NavigationOrigin _origin;
	rclcpp::Subscription<msg::NavigationOrigin>::SharedPtr _origin_sub;
	rclcpp::Subscription<msg::GeographicGoal>::SharedPtr _geographic_goal_sub;
	rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr _pause_sub;
	rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr _land_sub;
	rclcpp::Subscription<msg::GeographicRoute>::SharedPtr _route_sub;
	std::optional<agi::hardware::OnlineRoute> _pending_route;
	bool _pending_pause = false;
	bool _pending_landing = false;
	uint64_t _pending_pause_sequence = 0;
	std::optional<agi::Vector<3>> _pending_goal;
	uint64_t _pending_goal_sequence = 0;
	msg::GoalStatus _goal_status;
	rclcpp::Publisher<msg::GoalStatus>::SharedPtr _goal_status_pub;
	std::string _goal_rejection{"AUTO reference inactive"};
	rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr _goal_sub;
	rclcpp::Subscription<msg::FusedState>::SharedPtr _state_sub;
	rclcpp::Subscription<msg::Authority>::SharedPtr _authority_sub;
	rclcpp::Subscription<msg::Health>::SharedPtr _health_sub;
	rclcpp::Subscription<msg::OutputStatus>::SharedPtr _output_sub;
	rclcpp::Subscription<msg::OutputTiming>::SharedPtr _output_timing_sub;
	rclcpp::Publisher<msg::ControlCommand>::SharedPtr _command_pub;
	rclcpp::Publisher<msg::ComputationStatus>::SharedPtr _computation_pub;
	rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr _reference_pub;
	rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr _diagnostic_pub;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _status_pub;
	rclcpp::TimerBase::SharedPtr _timer;
};

}  // namespace agi_ros2

#endif  // AGI_ROS2_CONTROL_NODE_H_
