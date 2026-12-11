#ifndef AGI_ROS2_CONTROL_DISTURBANCE_H_
#define AGI_ROS2_CONTROL_DISTURBANCE_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>

#include "agilib/bridge/betaflight/hardware_safety.hpp"
#include "agilib/controller/mpc/disturbance_observer.hpp"
#include "agilib/math/gravity.hpp"
#include "agilib/types/quadrotor.hpp"

namespace agi_ros2 {

// Single control executor. All sample, issue and receipt times must use the same clock.
class ControlDisturbance {
public:
	explicit ControlDisturbance(const agi::Quadrotor& quad) : _quad(quad) {}

	void reset() {
		_issued.clear();
		_applied.clear();
		clearEstimate();
	}

	void issued(uint64_t sequence, double time, double collective) {
		if (!std::isfinite(time) || !std::isfinite(collective) || collective < 0.0) {
			reset();
			return;
		}
		// Bound history even if the output process stops responding.
		if (_issued.size() >= 100) reset();
		_issued.push_back({sequence, time, collective});
	}

	void confirm(uint64_t sequence, double time, bool active) {
		if (!std::isfinite(time)) {
			reset();
			return;
		}
		if (!active) {
			while (!_issued.empty() && _issued.front().sequence <= sequence) _issued.pop_front();
			_applied.clear();
			clearEstimate();
			return;
		}
		const auto found =
		        std::find_if(_issued.begin(), _issued.end(), [sequence](const Command& c) { return c.sequence == sequence; });
		// A delayed receipt from before a reset cannot reestablish the input history.
		if (found == _issued.end()) return;
		const Command command = *found;
		const bool missed = found != _issued.begin();
		_issued.erase(_issued.begin(), std::next(found));
		if (time < command.time || (!_applied.empty() && time < _applied.back().time)) {
			reset();
			return;
		}
		if (missed) {
			_applied.clear();
			clearEstimate();
		}
		_applied.push_back({sequence, time, command.collective});
		// Retain one predecessor for piecewise integration over the next sample interval.
		while (_applied.size() > 1 && _applied[1].time <= time - kMaxGap) _applied.pop_front();
	}

	bool update(double time, const agi::Vector<3>& position, const agi::Vector<3>& velocity, const agi::Quaternion& attitude,
	            const agi::Vector<3>& position_variance, const agi::Vector<3>& velocity_variance) {
		if (!std::isfinite(time) || !position.allFinite() || !velocity.allFinite() || !attitude.coeffs().allFinite() ||
		    std::abs(attitude.norm() - 1.0) > 1e-3 || !position_variance.allFinite() || !velocity_variance.allFinite() ||
		    (position_variance.array() < 0).any() || (velocity_variance.array() < 0).any() || time < _sample_time) {
			reset();
			return false;
		}
		if (time - _sample_time > kMaxGap) clearEstimate();
		if (time == _sample_time) return _valid;
		// Its application time is unknown until the output process returns the receipt.
		if (!_issued.empty() && _issued.front().time < time) return _valid;
		const agi::Vector<3> rp = position_variance.cwiseMax(0.0025);  // m^2
		const agi::Vector<3> rv = velocity_variance.cwiseMax(0.01);    // (m/s)^2
		const auto orientation = attitude.normalized();
		if (!std::isfinite(_sample_time)) {
			agi::Vector<9> initial_variance;
			initial_variance << rp, rv, agi::Vector<3>::Ones();
			if (!_observer.reset(position, velocity, initial_variance, agi::Vector<3>::Constant(0.20))) return false;
		} else if (predictTo(time, orientation, velocity) && _observer.correct(position, velocity, rp, rv)) {
			_valid = true;
		} else {
			clearEstimate();
			return false;
		}
		_sample_time = time;
		_attitude = orientation;
		_velocity = velocity;
		return _valid;
	}

	agi::Vector<3> disturbance() const { return _valid ? _observer.disturbance() : agi::Vector<3>::Zero(); }

private:
	struct Command {
		uint64_t sequence;
		double time;
		double collective;
	};

	void clearEstimate() {
		_observer.invalidate();
		_sample_time = NAN;
		_valid = false;
	}

	bool predictTo(double time, const agi::Quaternion& orientation, const agi::Vector<3>& velocity) {
		double start = _sample_time;
		while (start < time) {
			while (_applied.size() > 1 && _applied[1].time <= start) _applied.pop_front();
			if (_applied.empty() || _applied.front().time > start) return false;
			const double end = _applied.size() > 1 ? std::min(time, _applied[1].time) : time;
			if (end - _applied.front().time > kMaxGap) return false;
			const double fraction = ((start - _sample_time) + 0.5 * (end - start)) / (time - _sample_time);
			const agi::Quaternion q = _attitude.slerp(fraction, orientation);
			const agi::Vector<3> velocity_body = q.conjugate() * (_velocity + fraction * (velocity - _velocity));
			const agi::Vector<3> nominal = q * (agi::Vector<3>::UnitZ() * _applied.front().collective -
			                                    _quad.aeroForceBody(velocity_body) / _quad.m_) +
			                               agi::GVEC;
			if (!_observer.predict(nominal, end - start)) return false;
			start = end;
		}
		return true;
	}

	static constexpr double kMaxGap = agi::hardware::SafetyGate::kFcHoldMaxAge;
	agi::Quadrotor _quad;
	agi::DisturbanceObserver _observer;
	std::deque<Command> _issued;
	std::deque<Command> _applied;
	double _sample_time = NAN;
	agi::Quaternion _attitude = agi::Quaternion::Identity();
	agi::Vector<3> _velocity = agi::Vector<3>::Zero();
	bool _valid = false;
};

}  // namespace agi_ros2

#endif  // AGI_ROS2_CONTROL_DISTURBANCE_H_
