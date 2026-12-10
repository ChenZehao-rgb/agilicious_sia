#pragma once

#include <cmath>
#include <limits>

#include <Eigen/Cholesky>

#include "agilib/math/types.hpp"

namespace agi {

// Estimates an additive acceleration disturbance with state [p_ENU, v_ENU, d_ENU].
class DisturbanceObserver {
public:
	// Initial variances follow state order. Disturbance spectral density is in (m/s^2)^2/s per axis.
	// A failed reset, prediction, or correction preserves the previous estimate.
	bool reset(const Vector<3>& position, const Vector<3>& velocity, const Vector<9>& initial_variance,
	           const Vector<3>& disturbance_spectral_density) {
		if (!position.allFinite() || !velocity.allFinite() || !initial_variance.allFinite() ||
		    !disturbance_spectral_density.allFinite() || (initial_variance.array() < 0.0).any() ||
		    (disturbance_spectral_density.array() < 0.0).any()) {
			return false;
		}
		_state << position, velocity, Vector<3>::Zero();
		_covariance = initial_variance.asDiagonal();
		_disturbance_spectral_density = disturbance_spectral_density;
		_valid = true;
		return true;
	}

	void invalidate() {
		_valid = false;
		_state.setConstant(kNaN);
		_covariance.setConstant(kNaN);
	}

	// The net nominal world-frame acceleration in m/s^2 is held constant over dt seconds.
	bool predict(const Vector<3>& nominal_acceleration, Scalar dt) {
		if (!_valid || !nominal_acceleration.allFinite() || !std::isfinite(dt) || dt <= 0.0) {
			return false;
		}

		const Scalar half_dt_squared = 0.5 * dt * dt;
		Matrix<9> transition = Matrix<9>::Identity();
		transition.block<3, 3>(0, 3).diagonal().setConstant(dt);
		transition.block<3, 3>(0, 6).diagonal().setConstant(half_dt_squared);
		transition.block<3, 3>(3, 6).diagonal().setConstant(dt);
		Vector<9> input;
		input << half_dt_squared * nominal_acceleration, dt * nominal_acceleration, Vector<3>::Zero();

		// Integrate the disturbance noise through both acceleration integrators.
		const Vector<3> dt_q = dt * _disturbance_spectral_density;
		const Vector<3> dt2_q = dt * dt_q;
		const Vector<3> dt3_q = dt * dt2_q;
		const Vector<3> dt4_q = dt * dt3_q;
		Matrix<9> process_covariance = Matrix<9>::Zero();
		process_covariance.block<3, 3>(0, 0).diagonal() = (dt / 20.0) * dt4_q;
		process_covariance.block<3, 3>(0, 3).diagonal() = dt4_q / 8.0;
		process_covariance.block<3, 3>(0, 6).diagonal() = dt3_q / 6.0;
		process_covariance.block<3, 3>(3, 3).diagonal() = dt3_q / 3.0;
		process_covariance.block<3, 3>(3, 6).diagonal() = dt2_q / 2.0;
		process_covariance.block<3, 3>(6, 6).diagonal() = dt_q;
		process_covariance.triangularView<Eigen::StrictlyLower>() = process_covariance.transpose();

		return commitEstimate(transition * _state + input, transition * _covariance * transition.transpose() + process_covariance);
	}

	// Position and velocity measurements use strictly positive diagonal variances in ENU.
	bool correct(const Vector<3>& position, const Vector<3>& velocity, const Vector<3>& position_variance,
	             const Vector<3>& velocity_variance) {
		if (!_valid || !position.allFinite() || !velocity.allFinite() ||
		    !position_variance.allFinite() || !velocity_variance.allFinite() ||
		    (position_variance.array() <= 0.0).any() || (velocity_variance.array() <= 0.0).any()) {
			return false;
		}

		// H = [I_6 0]. The measured state and its covariance occupy the leading blocks.
		Vector<6> measurement_variance;
		measurement_variance << position_variance, velocity_variance;
		Matrix<6> innovation_covariance = _covariance.topLeftCorner<6, 6>();
		innovation_covariance.diagonal() += measurement_variance;
		if (!innovation_covariance.allFinite()) {
			return false;
		}
		const Eigen::LDLT<Matrix<6>> factor(innovation_covariance);
		if (factor.info() != Eigen::Success || !factor.vectorD().allFinite() || (factor.vectorD().array() <= 0.0).any()) {
			return false;
		}
		const Matrix<9, 6> gain = factor.solve(_covariance.leftCols<6>().transpose()).transpose();
		if (!gain.allFinite()) {
			return false;
		}

		Vector<6> measurement;
		measurement << position, velocity;
		// Joseph covariance update with A = I - K H.
		Matrix<9> correction = Matrix<9>::Identity();
		correction.leftCols<6>() -= gain;
		const Matrix<9> corrected_covariance =
		        correction * _covariance * correction.transpose() + gain * measurement_variance.asDiagonal() * gain.transpose();
		return commitEstimate(_state + gain * (measurement - _state.head<6>()), corrected_covariance);
	}

	// Both accessors expose NaNs before a successful reset and after invalidation.
	Vector<3> disturbance() const { return _state.tail<3>(); }
	const Matrix<9>& covariance() const { return _covariance; }

private:
	bool commitEstimate(const Vector<9>& state, const Matrix<9>& covariance) {
		const Matrix<9> symmetric_covariance = 0.5 * covariance + 0.5 * covariance.transpose();
		if (!state.allFinite() || !symmetric_covariance.allFinite()) {
			return false;
		}
		_state = state;
		_covariance = symmetric_covariance;
		return true;
	}

	static constexpr Scalar kNaN = std::numeric_limits<Scalar>::quiet_NaN();
	bool _valid = false;
	Vector<9> _state = Vector<9>::Constant(kNaN);
	Matrix<9> _covariance = Matrix<9>::Constant(kNaN);
	Vector<3> _disturbance_spectral_density = Vector<3>::Zero();
};

}  // namespace agi
