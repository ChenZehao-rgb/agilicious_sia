#pragma once
#include <optional>
#include <thread>
#include <utility>

#include "agilib/bridge/betaflight/hardware_safety.hpp"
#include "agilib/controller/mpc/controller_mpc.hpp"
#include "agilib/pilot/pilot.hpp"
#include "agilib/reference/captured_reference.h"

namespace agi::hardware {
enum class OnlineGoalPhase : uint8_t { None, Moving, Settling, Stable };
enum class ArmRelativeManeuver : uint8_t { None, Takeoff, Landing };
struct ArmRelativeRequest {
	ArmRelativeManeuver maneuver = ArmRelativeManeuver::None;
	std::optional<Vector<3>> target;
};
struct OnlineRoute {
	std::vector<Vector<3>> points;
	bool smooth = false;
	bool landing = false;
};
struct ControlDecision {
	Command command;
	QuadState reference;
	Evidence evidence;
	Mode mode{Mode::Boot};
	std::string reason{"boot"};
	bool permit_override{false};
	bool state_valid{false};
	bool trajectory_active{false};
	double reference_elapsed{0};
	// Empty only while the current state is ready for another online target.
	std::string goal_rejection{"AUTO reference inactive"};
	std::string goal_event;
	bool goal_accepted{false};
	bool pause_active{false};
	bool route_preparing{false};
	bool route_request_result{false};
	bool goal_pending{false};
	ArmRelativeManeuver maneuver{ArmRelativeManeuver::None};
	size_t waypoint_index{0};
	Vector<3> active_endpoint{Vector<3>::Zero()};
	OnlineGoalPhase online_goal_phase{OnlineGoalPhase::None};
};

// Single-owner 100 Hz coordination, without device I/O.
class HardwarePilot {
public:
	explicit HardwarePilot(const PilotParams& params, TimeFunction clock, TimeFunction steady_clock = {},
	                       NavigationPolicy policy = NavigationPolicy::Rtk, double observation_delay = 0.0,
	                       ReceiverPolicy receiver_policy = ReceiverPolicy::FreshSamples);
	bool setTrajectory(const SetpointVector& relative_setpoints);
	ControlDecision tick(const QuadState& fused_state, Evidence evidence, bool shadow_only = false, bool navigation_valid = false,
	                     bool computation_requested = true, const Vector<3>* go_to_position = nullptr, bool pause_hover = false,
	                     const Vector<3>& fence_min = Vector<3>::Constant(-INF), const Vector<3>& fence_max = Vector<3>::Constant(INF),
	                     const OnlineRoute* route = nullptr, std::shared_ptr<SampledTrajectory> trajectory = nullptr,
	                     const ArmRelativeRequest& arm_relative = {});
	const OnlineRoute& activeRoute() const { return _route; }
	std::pair<double, double> getTrajectoryParameters() const;
	bool setTrajectoryParameters(double max_velocity, double max_acceleration);
	std::shared_ptr<MpcController> getMpcController();
	void reportOutputFault();
	Mode mode() const { return _gate.mode(); }
	unsigned warmCycles() const { return _warm_cycles; }

private:
	void checkOwner() const;
	std::string goalRejection(const QuadState& state, double now, bool internal = false);
	void clearRoute();
	bool startRouteLeg(const OnlineRoute& route, size_t index, double now, double velocity, double acceleration);
	OnlineRoute _route;
	OnlineRoute _preparing_route;
	size_t _route_index = 0;
	bool _route_running = false;
	double _route_velocity = 0;
	double _route_acceleration = 0;
	// Actual speed and tracking error; no dwell time or additional navigation gate.
	static constexpr double kHoverSpeed = 0.2;          // m/s, Euclidean norm
	static constexpr double kHoverPositionError = 0.3;  // m, Euclidean norm
	const TimeFunction _clock;
	const TimeFunction _steady_clock;
	const NavigationPolicy _navigation_policy;
	const double _observation_delay;
	const ReceiverPolicy _receiver_policy;
	double _go_to_pose_max_vel;
	double _go_to_pose_max_acc;
	const double _yaw_rate_max;
	const double _brake_deceleration;
	const double _start_land_speed;
	const std::thread::id _owner;
	std::unique_ptr<Pilot> _pilot;
	std::shared_ptr<BridgeBase> _sink;
	std::shared_ptr<CapturedReference> _reference;
	SafetyGate _gate;
	unsigned _warm_cycles{0};
	bool _reference_registered{false};
	bool _reference_active{false};
	bool _online_moving{false};
	bool _previous_auto{true};
	bool _shadow_low_seen{false};
	double _previous_tick{NAN};
	double _previous_fc_sample{NAN};
	std::string _fc_session;
	uint64_t _fc_generation{0};
	uint32_t _fc_reset_counter{0};
	double _reference_start{NAN};
};
}  // namespace agi::hardware
