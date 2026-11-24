#include "agilib/estimator/ekf_imu/ekf_imu.hpp"

#include <array>
#include <iostream>

#include "agilib/math/gravity.hpp"

namespace agi {

EkfImu::EkfImu(const std::shared_ptr<EkfImuParameters>& params)
  : EstimatorBase("EKF"), imu_last_(NAN, -GVEC, Vector<3>::Zero()) {
  if (!params) {
    params_ = std::make_shared<EkfImuParameters>();
  } else {
    params_ = params;
  }

  if (!updateParameters(params_)) logger_.error("Could not load parameters!");
}


EkfImu::~EkfImu() { printTimings(); }

bool EkfImu::getAt(const Scalar time, QuadState* const state) { return getAt(time, state, nullptr); }

bool EkfImu::getAt(const Scalar time, QuadState* const state, NavigationQuality* const quality) {
	if (state == nullptr || !std::isfinite(time)) return false;
	if (quality) *quality = NavigationQuality{};
	const Vector<4> motor_des = state->motdes;
	state->setZero();
	state->t = time;

	std::lock_guard<std::mutex> lock(mutex_);
	if (!std::isfinite(t_posterior_)) return false;
	if (params_->update_on_get) process();
	if (time <= t_posterior_) {
		if (quality) *quality = qualityAt(t_posterior_, posterior_, P_);
		return vectorToState(t_posterior_, posterior_, state);
	}

	// Quality queries predict state and covariance together. Legacy state-only queries retain their cheaper propagation.
	const Scalar saved_time = t_prior_;
	const StateVector saved_prior = prior_;
	const StateMatrix saved_covariance = P_;
	const bool reuse = std::isfinite(_prediction_time) && _prediction_time >= t_posterior_ && _prediction_time <= time &&
	                   (!quality || _prediction_has_covariance);
	t_prior_ = reuse ? _prediction_time : t_posterior_;
	prior_ = reuse ? _prediction : posterior_;
	P_ = reuse && quality ? _prediction_covariance : saved_covariance;
	bool success = quality ? propagatePriorAndCovariance(time) : propagatePrior(time);
	if (success) success = vectorToState(t_prior_, prior_, state);
	if (success && quality) *quality = qualityAt(t_prior_, prior_, P_);
	if (success && !imus_.empty() && time <= imus_.back().t) {
		_prediction_time = t_prior_;
		_prediction = prior_;
		_prediction_has_covariance = quality != nullptr;
		if (quality) _prediction_covariance = P_;
	}
	t_prior_ = saved_time;
	prior_ = saved_prior;
	P_ = saved_covariance;
	if (motor_des.allFinite()) state->motdes = motor_des;
	return success;
}

void EkfImu::setNavigationDiagnosticsEnabled(const bool enabled) {
	std::lock_guard<std::mutex> lock(mutex_);
	if (enabled) {
		_navigation_diagnostics = std::make_unique<NavigationDiagnostics>();
		_barometer_diagnostics = std::make_unique<NavigationDiagnostics>();
	} else {
		_navigation_diagnostics.reset();
		_barometer_diagnostics.reset();
	}
}

EkfImu::NavigationDiagnostics EkfImu::navigationDiagnostics() {
	std::lock_guard<std::mutex> lock(mutex_);
	return _navigation_diagnostics ? *_navigation_diagnostics : NavigationDiagnostics{};
}

EkfImu::NavigationDiagnostics EkfImu::barometerDiagnostics() {
	std::lock_guard<std::mutex> lock(mutex_);
	return _barometer_diagnostics ? *_barometer_diagnostics : NavigationDiagnostics{};
}

bool EkfImu::initialize(const QuadState& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state.valid()) return false;
  poses_.clear();
  imus_.clear();
  imu_last_ = ImuSample(NAN, state.R().transpose() * (state.a - GVEC) + state.ba,
                        state.w + state.bw);
  return init(state);
}

bool EkfImu::init(const QuadState& state) {
	if (!state.valid()) return false;

	if (!poses_.empty()) {
		const auto first_valid_pose = std::lower_bound(poses_.begin(), poses_.end(), state.t,
		                                               [](const Pose& pose, const Scalar t) { return pose.t < t; });

		poses_.erase(poses_.begin(), first_valid_pose);
	}

	if (!imus_.empty()) {
		const auto first_valid_imu = std::lower_bound(imus_.begin(), imus_.end(), state.t,
		                                              [](const ImuSample& imu, const Scalar t) { return imu.t < t; });

		imus_.erase(imus_.begin(), first_valid_imu);
	}

	P_ = Q_init_;
	_prediction_time = NAN;
	_navigation_quality = NavigationQuality{};
	if (_navigation_diagnostics) *_navigation_diagnostics = NavigationDiagnostics{};
	if (_barometer_diagnostics) *_barometer_diagnostics = NavigationDiagnostics{};
	_barometer_quality = BarometerQuality{};
	_last_rtk_time = NAN;
	_last_navigation_attempt_time = NAN;
	_barometer_reference_valid = false;
	_relative_reference_active = false;
	stateToVector(state, &t_posterior_, &posterior_);
	t_prior_ = t_posterior_;
	prior_ = posterior_;

	return true;
}

bool EkfImu::addPose(const Pose& pose) {
  if (!pose.valid()) return false;

  std::lock_guard<std::mutex> lock(mutex_);

  if (!std::isfinite(t_posterior_)) {
    QuadState state;
    state.setZero();
    state.t = pose.t;
    state.p = pose.position;
    state.q(pose.attitude);
    return init(state);
  }

  if (pose.t <= t_posterior_) return false;

  poses_.push_back(pose);

  while ((int)poses_.size() > MAX_QUEUE_SIZE) poses_.pop_front();

  process();
  return true;
}

bool EkfImu::addState(const QuadState& state) {
  return addPose({state.t, state.p, state.q()});
}

bool EkfImu::addImu(const ImuSample& imu) {
  if (!imu.valid()) return false;

  std::lock_guard<std::mutex> lock(mutex_);

  if (imu.t < t_posterior_ ||
      (std::isfinite(imu_last_.t) && imu.t <= imu_last_.t)) return false;

  imu_last_ = imu;
  imus_.push_back(imu);
  while ((int)imus_.size() > MAX_QUEUE_SIZE) imus_.pop_front();

  process();
  return true;
}

bool EkfImu::addRtk(const Scalar t, const Vector<3>& position, const Vector<3>& velocity, const Scalar heading, const bool heading_valid,
                    const Vector<3>& position_variance, const Vector<3>& velocity_variance, const Scalar heading_variance,
                    const Scalar max_innovation_squared, const NavigationMeasurementMode mode) {
	if (!std::isfinite(t) || !position.allFinite() || !velocity.allFinite() || !position_variance.allFinite() ||
	    !velocity_variance.allFinite() || (position_variance.array() <= 0).any() || (velocity_variance.array() <= 0).any() ||
	    !(max_innovation_squared > 0) ||
	    (mode != NavigationMeasurementMode::kFull3d && mode != NavigationMeasurementMode::kHorizontal) ||
	    (heading_valid && (!std::isfinite(heading) || !std::isfinite(heading_variance) || heading_variance <= 0)))
		return false;
	std::lock_guard<std::mutex> lock(mutex_);
	if (!std::isfinite(t_posterior_) || t < t_posterior_ || (std::isfinite(_last_rtk_time) && t <= _last_rtk_time) || imus_.empty() ||
	    t > imus_.back().t)
		return false;
	const StateMatrix saved_covariance = P_;
	const StateVector saved_prior = prior_;
	const Scalar saved_time = t_prior_;
	const auto reject = [&]() {
		P_ = saved_covariance;
		t_prior_ = saved_time;
		prior_ = saved_prior;
		++_navigation_quality.rejected_updates;
		return false;
	};
	t_prior_ = t_posterior_;
	prior_ = posterior_;
	if (!propagatePriorAndCovariance(t)) {
		return reject();
	}
	Vector<7> residual = Vector<7>::Zero();
	Matrix<7, IDX::SIZE> H = Matrix<7, IDX::SIZE>::Zero();
	residual.head<3>() = prior_.segment<3>(IDX::POS) - position;
	residual.segment<3>(3) = prior_.segment<3>(IDX::VEL) - velocity;
	H.block<3, 3>(0, IDX::POS).setIdentity();
	H.block<3, 3>(3, IDX::VEL).setIdentity();
	if (mode == NavigationMeasurementMode::kHorizontal) {
		// Zero rows with independent unit noise are algebraically absent from both NIS and the correction.
		residual(2) = residual(5) = 0;
		H.row(2).setZero();
		H.row(5).setZero();
	}
	if (heading_valid) {
		const Scalar w = prior_(ATTW), x = prior_(ATTX), y = prior_(ATTY), z = prior_(ATTZ);
		const Scalar a = 2 * (w * z + x * y), b = 1 - 2 * (y * y + z * z);
		const Scalar d = a * a + b * b;
		// Yaw is undefined when the body x axis is vertical.
		if (d > 1e-8) {
			residual(6) = std::atan2(std::sin(std::atan2(a, b) - heading), std::cos(std::atan2(a, b) - heading));
			H.block<1, 4>(6, ATT) << 2 * z * b / d, 2 * y * b / d, (2 * x * b + 4 * y * a) / d, (2 * w * b + 4 * z * a) / d;
		} else {
			return reject();
		}
	}
	Vector<7> variances;
	variances << position_variance, velocity_variance, heading_valid ? heading_variance : 1.0;
	if (mode == NavigationMeasurementMode::kHorizontal) variances(2) = variances(5) = 1.0;
	const Matrix<7, 7> R = variances.asDiagonal();
	const Matrix<7, 7> S = H * P_ * H.transpose() + R;
	const auto factor = S.ldlt();
	if (factor.info() != Eigen::Success || !factor.vectorD().allFinite() || (factor.vectorD().array() <= 0).any()) return reject();
	_navigation_quality.innovation_squared = residual.dot(factor.solve(residual));
	_navigation_quality.observation_dimensions = (mode == NavigationMeasurementMode::kHorizontal ? 4 : 6) + heading_valid;
	if (!std::isfinite(_navigation_quality.innovation_squared) || _navigation_quality.innovation_squared < 0 ||
	    _navigation_quality.innovation_squared > max_innovation_squared)
		return reject();
	Matrix<IDX::SIZE, 7> K = P_ * H.transpose() * factor.solve(Matrix<7, 7>::Identity());
	constrainReferenceGain(&K);
	StateVector corrected = prior_ - K * residual;
	// Joseph form followed by the quaternion normalization Jacobian.
	const StateMatrix A = StateMatrix::Identity() - K * H;
	StateMatrix covariance = A * P_ * A.transpose() + K * R * K.transpose();
	if (!normalizeCorrection(&corrected, &covariance)) return reject();
	P_ = covariance;
	posterior_ = prior_ = corrected;
	t_posterior_ = t_prior_ = t;
	_last_rtk_time = t;
	_prediction_time = NAN;
	++_navigation_quality.accepted_updates;
	while (imus_.size() > 1 && imus_[1].t <= t) imus_.pop_front();
	return true;
}

EkfImu::NavigationUpdateResult EkfImu::addNavigation(const Scalar time, const Vector<3>& position, const Vector<3>& velocity,
                                                     const Scalar heading, const bool heading_valid, const Vector<3>& position_variance,
                                                     const Vector<3>& velocity_variance, const Scalar heading_variance,
                                                     const Scalar horizontal_nis_limit, const Scalar height_nis_limit,
                                                     const Scalar vertical_velocity_nis_limit, const Scalar position_nis_limit,
                                                     const Scalar velocity_nis_limit, const Scalar heading_nis_limit,
                                                     const bool use_velocity) {
	NavigationUpdateResult result;
	std::lock_guard<std::mutex> lock(mutex_);
	const uint8_t horizontal_groups = use_velocity ? kHorizontalGroup : kPositionGroup;
	const uint8_t all_groups = horizontal_groups | kHeadingGroup | kHeightGroup | (use_velocity ? kVerticalVelocityGroup : 0);
	const std::array<uint8_t, 5> masks{kPositionGroup, kVelocityGroup, kHeadingGroup, kHeightGroup, kVerticalVelocityGroup};
	const std::array<Scalar, 5> limits{position_nis_limit, velocity_nis_limit, heading_nis_limit, height_nis_limit,
	                                   vertical_velocity_nis_limit};
	std::array<NavigationGroupQuality, 5> groups{_navigation_quality.position, _navigation_quality.velocity,
	                                             _navigation_quality.heading, _navigation_quality.height,
	                                             _navigation_quality.vertical_velocity};
	for (size_t index = 0; index < groups.size(); ++index) {
		auto& group = groups[index];
		group.observation_stamp = time;
		group.innovation_squared = NAN;
		group.innovation_limit = limits[index];
		group.measurement_variance.setConstant(NAN);
		group.accepted = false;
		group.reason = NavigationUpdateReason::kNotAttempted;
		group.observation_dimensions = (all_groups & masks[index]) ? (index < 2 ? 2 : 1) : 0;
	}
	groups[0].measurement_variance.head<2>() = position_variance.head<2>();
	groups[1].measurement_variance.head<2>() = velocity_variance.head<2>();
	groups[2].measurement_variance(0) = heading_variance;
	groups[3].measurement_variance(0) = position_variance.z();
	groups[4].measurement_variance(0) = velocity_variance.z();
	Scalar horizontal_nis = NAN;
	if (_navigation_diagnostics) {
		*_navigation_diagnostics = NavigationDiagnostics{};
		_navigation_diagnostics->stamp = time;
	}
	const auto finish = [&](const uint8_t accepted, const bool numerical_failure, const bool count_attempt) {
		result.accepted_groups = accepted;
		result.rejected_groups = all_groups & ~accepted;
		result.numerical_failure = numerical_failure;
		for (size_t index = 0; index < groups.size(); ++index) {
			if (!(all_groups & masks[index])) continue;
			auto& group = groups[index];
			group.accepted = (accepted & masks[index]) != 0;
			if (group.accepted) {
				group.stamp = time;
				group.reason = NavigationUpdateReason::kAccepted;
				if (count_attempt) ++group.accepted_updates;
			} else {
				if (numerical_failure) group.reason = NavigationUpdateReason::kNumericalFailure;
				if (count_attempt) ++group.rejected_updates;
			}
		}
		_navigation_quality.position = groups[0];
		_navigation_quality.velocity = groups[1];
		_navigation_quality.heading = groups[2];
		_navigation_quality.height = groups[3];
		_navigation_quality.vertical_velocity = groups[4];
		auto& horizontal = _navigation_quality.horizontal;
		horizontal.observation_stamp = time;
		horizontal.observation_dimensions = use_velocity ? 4 : 2;
		horizontal.innovation_squared = use_velocity ? horizontal_nis : groups[0].innovation_squared;
		horizontal.innovation_limit = use_velocity ? horizontal_nis_limit : position_nis_limit;
		horizontal.measurement_variance << position_variance.head<2>(), velocity_variance.head<2>(), NAN;
		horizontal.accepted = (accepted & horizontal_groups) == horizontal_groups;
		horizontal.reason = horizontal.accepted ? NavigationUpdateReason::kAccepted
		                                        : (groups[0].accepted ? groups[1].reason : groups[0].reason);
		if (horizontal.accepted) horizontal.stamp = time;
		if (count_attempt) {
			if (horizontal.accepted)
				++horizontal.accepted_updates;
			else
				++horizontal.rejected_updates;
		}
		_navigation_quality.innovation_squared = horizontal.innovation_squared;
		_navigation_quality.observation_dimensions = horizontal.observation_dimensions;
		_navigation_quality.accepted_updates = horizontal.accepted_updates;
		_navigation_quality.rejected_updates = horizontal.rejected_updates;
		result.reason = numerical_failure ? NavigationUpdateReason::kNumericalFailure
		                                  : (accepted ? NavigationUpdateReason::kAccepted : horizontal.reason);
		if (_navigation_diagnostics) {
			_navigation_diagnostics->groups = groups;
			_navigation_diagnostics->result = result;
		}
		return result;
	};
	if (!std::isfinite(time) || !std::isfinite(t_posterior_) || time < t_posterior_ ||
	    (std::isfinite(_last_rtk_time) && time <= _last_rtk_time) ||
	    (std::isfinite(_last_navigation_attempt_time) && time <= _last_navigation_attempt_time) || imus_.empty() ||
	    time > imus_.back().t) {
		for (size_t index = 0; index < groups.size(); ++index)
			if (all_groups & masks[index]) groups[index].reason = NavigationUpdateReason::kTimestamp;
		return finish(0, false, false);
	}
	_last_navigation_attempt_time = time;
	const StateMatrix saved_covariance = P_;
	const StateVector saved_prior = prior_;
	const Scalar saved_time = t_prior_;
	const auto reject = [&](const bool numerical_failure) {
		// A rejected update's posterior at the attempted epoch equals its propagated prior.
		if (_navigation_diagnostics && _navigation_diagnostics->valid) {
			_navigation_diagnostics->posterior_state = prior_;
			_navigation_diagnostics->posterior_covariance = P_;
		}
		P_ = saved_covariance;
		prior_ = saved_prior;
		t_prior_ = saved_time;
		return finish(0, numerical_failure, true);
	};
	prior_ = posterior_;
	t_prior_ = t_posterior_;
	if (!propagatePriorAndCovariance(time) || !prior_.allFinite() || !P_.allFinite()) return reject(true);

	Vector<7> measurement, prediction;
	measurement << position, velocity, heading;
	prediction << prior_.segment<3>(POS), prior_.segment<3>(VEL), NAN;
	Vector<7> residual = Vector<7>::Zero();
	Matrix<7, IDX::SIZE> observation = Matrix<7, IDX::SIZE>::Zero();
	residual.head<3>() = prior_.segment<3>(POS) - position;
	residual.segment<3>(3) = prior_.segment<3>(VEL) - velocity;
	observation.block<3, 3>(0, POS).setIdentity();
	observation.block<3, 3>(3, VEL).setIdentity();
	std::array<bool, 5> input_valid{position.head<2>().allFinite() && position_variance.head<2>().allFinite() &&
	                                        (position_variance.head<2>().array() > 0).all(),
	                                velocity.head<2>().allFinite() && velocity_variance.head<2>().allFinite() &&
	                                        (velocity_variance.head<2>().array() > 0).all(),
	                                false,
	                                std::isfinite(position.z()) && std::isfinite(position_variance.z()) && position_variance.z() > 0,
	                                std::isfinite(velocity.z()) && std::isfinite(velocity_variance.z()) && velocity_variance.z() > 0};
	const Scalar w = prior_(ATTW), x = prior_(ATTX), y = prior_(ATTY), z = prior_(ATTZ);
	const Scalar a = 2 * (w * z + x * y), b = 1 - 2 * (y * y + z * z), d = a * a + b * b;
	if (d > 1e-8) {
		prediction(6) = std::atan2(a, b);
		residual(6) = std::remainder(prediction(6) - heading, 2 * M_PI);
		observation.block<1, 4>(6, ATT) << 2 * z * b / d, 2 * y * b / d, (2 * x * b + 4 * y * a) / d, (2 * w * b + 4 * z * a) / d;
		input_valid[2] = heading_valid && std::isfinite(heading) && std::isfinite(heading_variance) && heading_variance > 0;
	}
	Vector<7> variances;
	variances << position_variance, velocity_variance, heading_variance;
	const std::array<uint8_t, 7> row_groups{kPositionGroup, kPositionGroup,         kHeightGroup, kVelocityGroup,
	                                        kVelocityGroup, kVerticalVelocityGroup, kHeadingGroup};
	const auto selectRows = [&](const uint8_t selected, Matrix<7, IDX::SIZE>* h, Vector<7>* r, Matrix<7, 7>* noise) {
		*h = observation;
		*r = residual;
		noise->setIdentity();
		for (int row = 0; row < 7; ++row) {
			if (selected & row_groups[row]) {
				(*noise)(row, row) = variances(row);
			} else {
				h->row(row).setZero();
				(*r)(row) = 0;
			}
		}
	};
	if (_navigation_diagnostics) {
		auto& diagnostics = *_navigation_diagnostics;
		diagnostics.valid = true;
		diagnostics.prior_state = prior_;
		diagnostics.prior_covariance = P_;
		diagnostics.measurement = measurement;
		diagnostics.prediction = prediction;
		diagnostics.residual = residual;
		diagnostics.observation = observation;
		diagnostics.measurement_covariance = variances.asDiagonal();
		diagnostics.innovation_covariance = observation * P_ * observation.transpose() + diagnostics.measurement_covariance;
	}
	uint8_t selected = 0;
	for (size_t index = 0; index < groups.size(); ++index) {
		if (!(all_groups & masks[index])) continue;
		if (!input_valid[index] || !(limits[index] > 0)) {
			groups[index].reason = NavigationUpdateReason::kInvalidInput;
			continue;
		}
		Matrix<7, IDX::SIZE> h;
		Vector<7> r;
		Matrix<7, 7> noise;
		selectRows(masks[index], &h, &r, &noise);
		const Matrix<7, 7> innovation_covariance = h * P_ * h.transpose() + noise;
		const auto factor = innovation_covariance.llt();
		if (factor.info() != Eigen::Success) return reject(true);
		const Vector<7> whitened = factor.matrixL().solve(r);
		groups[index].innovation_squared = whitened.squaredNorm();
		if (_navigation_diagnostics) _navigation_diagnostics->whitened_innovation.col(index) = whitened;
		if (!std::isfinite(groups[index].innovation_squared)) return reject(true);
		if (groups[index].innovation_squared <= limits[index])
			selected |= masks[index];
		else
			groups[index].reason = NavigationUpdateReason::kInnovation;
	}
	if (use_velocity && input_valid[0] && input_valid[1]) {
		Matrix<7, IDX::SIZE> h;
		Vector<7> r;
		Matrix<7, 7> noise;
		selectRows(kHorizontalGroup, &h, &r, &noise);
		const Matrix<7, 7> covariance = h * P_ * h.transpose() + noise;
		const auto factor = covariance.llt();
		if (factor.info() != Eigen::Success) return reject(true);
		horizontal_nis = factor.matrixL().solve(r).squaredNorm();
	}
	if (selected == 0) return reject(false);

	Matrix<7, IDX::SIZE> h;
	Vector<7> r;
	Matrix<7, 7> noise;
	selectRows(selected, &h, &r, &noise);
	const Matrix<7, 7> innovation_covariance = h * P_ * h.transpose() + noise;
	const auto factor = innovation_covariance.llt();
	if (factor.info() != Eigen::Success) return reject(true);
	Matrix<IDX::SIZE, 7> gain = P_ * h.transpose() * factor.solve(Matrix<7, 7>::Identity());
	constrainReferenceGain(&gain);
	StateVector corrected = prior_ - gain * r;
	const StateMatrix correction = StateMatrix::Identity() - gain * h;
	StateMatrix covariance = correction * P_ * correction.transpose() + gain * noise * gain.transpose();
	if (!normalizeCorrection(&corrected, &covariance)) return reject(true);
	if (_navigation_diagnostics) {
		_navigation_diagnostics->posterior_state = corrected;
		_navigation_diagnostics->posterior_covariance = covariance;
		_navigation_diagnostics->correction_contributions = -gain * r.asDiagonal();
	}
	P_ = covariance;
	posterior_ = prior_ = corrected;
	t_posterior_ = t_prior_ = time;
	_last_rtk_time = time;
	_prediction_time = NAN;
	while (imus_.size() > 1 && imus_[1].t <= time) imus_.pop_front();
	result.committed = true;
	return finish(selected, false, true);
}

EkfImu::NavigationQuality EkfImu::navigationQuality() {
	std::lock_guard<std::mutex> lock(mutex_);
	return qualityAt(t_posterior_, posterior_, P_);
}

EkfImu::NavigationQuality EkfImu::qualityAt(const Scalar time, const StateVector& state, const StateMatrix& covariance) const {
	NavigationQuality result = _navigation_quality;
	result.stamp = time;
	result.position_variance = covariance.diagonal().segment<3>(POS);
	result.velocity_variance = covariance.diagonal().segment<3>(VEL);
	const Scalar w = state(ATTW), x = state(ATTX), y = state(ATTY), z = state(ATTZ);
	const Scalar a = 2 * (w * z + x * y), b = 1 - 2 * (y * y + z * z), d = a * a + b * b;
	if (d > 1e-8) {
		Vector<4> jacobian;
		jacobian << 2 * z * b / d, 2 * y * b / d, (2 * x * b + 4 * y * a) / d, (2 * w * b + 4 * z * a) / d;
		result.heading_variance = jacobian.dot(covariance.block<4, 4>(ATT, ATT) * jacobian);
	}
	result.valid = std::isfinite(result.stamp) && state.allFinite() && covariance.allFinite() &&
	               (result.position_variance.array() >= 0).all() && (result.velocity_variance.array() >= 0).all() &&
	               std::isfinite(result.heading_variance) && result.heading_variance >= 0;
	return result;
}

bool EkfImu::normalizeCorrection(StateVector* state, StateMatrix* covariance) const {
	if (!state->allFinite() || !covariance->allFinite()) return false;
	const Scalar norm = state->segment<4>(ATT).norm();
	if (!std::isfinite(norm) || norm < 1e-8) return false;
	const Vector<4> q = state->segment<4>(ATT) / norm;
	StateMatrix jacobian = StateMatrix::Identity();
	jacobian.block<4, 4>(ATT, ATT) = (Matrix<4, 4>::Identity() - q * q.transpose()) / norm;
	*covariance = (jacobian * *covariance * jacobian.transpose()).eval();
	*covariance = (0.5 * (*covariance + covariance->transpose())).eval();
	state->segment<4>(ATT) = q;
	return covariance->allFinite();
}

bool EkfImu::addBaro(const Scalar time, const Scalar height, const Scalar variance, const Scalar nis_limit) {
	std::lock_guard<std::mutex> lock(mutex_);
	if (_barometer_diagnostics) {
		*_barometer_diagnostics = NavigationDiagnostics{};
		_barometer_diagnostics->stamp = time;
		_barometer_diagnostics->measurement(2) = height;
		_barometer_diagnostics->measurement_covariance(2, 2) = variance;
		auto& group = _barometer_diagnostics->groups[3];
		group.observation_stamp = time;
		group.observation_dimensions = 1;
		group.innovation_limit = nis_limit;
		group.measurement_variance(0) = variance;
	}
	const auto finish = [&](const NavigationUpdateReason reason) {
		const bool accepted = reason == NavigationUpdateReason::kAccepted;
		if (_barometer_diagnostics) {
			auto& diagnostics = *_barometer_diagnostics;
			diagnostics.result.reason = reason;
			diagnostics.result.committed = accepted;
			diagnostics.result.accepted_groups = accepted ? kHeightGroup : 0;
			diagnostics.result.rejected_groups = accepted ? 0 : kHeightGroup;
			diagnostics.result.numerical_failure = reason == NavigationUpdateReason::kNumericalFailure;
			auto& group = diagnostics.groups[3];
			group.accepted = accepted;
			group.reason = reason;
			group.stamp = _barometer_quality.stamp;
			group.accepted_updates = _barometer_quality.accepted_updates;
			group.rejected_updates = _barometer_quality.rejected_updates;
		}
		return accepted;
	};
	if (!std::isfinite(time) || !std::isfinite(height) || !std::isfinite(variance) || variance <= 0 || !(nis_limit > 0) ||
	    (params_->baro_relative_reference && !_barometer_reference_valid))
		return finish(NavigationUpdateReason::kInvalidInput);
	if (!std::isfinite(t_posterior_) || time < t_posterior_ ||
	    (std::isfinite(_barometer_quality.stamp) && time <= _barometer_quality.stamp) || imus_.empty() || time > imus_.back().t)
		return finish(NavigationUpdateReason::kTimestamp);
	const StateMatrix saved_covariance = P_;
	const StateVector saved_prior = prior_;
	const Scalar saved_time = t_prior_;
	const auto reject = [&](const NavigationUpdateReason reason) {
		if (_barometer_diagnostics && _barometer_diagnostics->valid) {
			_barometer_diagnostics->posterior_state = prior_;
			_barometer_diagnostics->posterior_covariance = P_;
		}
		P_ = saved_covariance;
		prior_ = saved_prior;
		t_prior_ = saved_time;
		++_barometer_quality.rejected_updates;
		return finish(reason);
	};
	prior_ = posterior_;
	t_prior_ = t_posterior_;
	if (!propagatePriorAndCovariance(time)) return reject(NavigationUpdateReason::kNumericalFailure);
	Matrix<1, IDX::SIZE> observation = Matrix<1, IDX::SIZE>::Zero();
	observation(POSZ) = 1;
	observation(BARO_BIAS) = 1;
	const Scalar prediction = prior_(POSZ) + prior_(BARO_BIAS);
	const Scalar residual = prediction - height;
	const Scalar innovation_variance = (observation * P_ * observation.transpose())(0, 0) + variance;
	_barometer_quality.innovation = residual;
	_barometer_quality.innovation_squared = NAN;
	if (_barometer_diagnostics) {
		auto& diagnostics = *_barometer_diagnostics;
		diagnostics.valid = true;
		diagnostics.prior_state = prior_;
		diagnostics.prior_covariance = P_;
		diagnostics.prediction(2) = prediction;
		diagnostics.residual(2) = residual;
		diagnostics.observation.row(2) = observation;
		diagnostics.innovation_covariance(2, 2) = innovation_variance;
	}
	if (!std::isfinite(innovation_variance) || innovation_variance <= 0) return reject(NavigationUpdateReason::kNumericalFailure);
	_barometer_quality.innovation_squared = residual * residual / innovation_variance;
	if (_barometer_diagnostics) {
		_barometer_diagnostics->groups[3].innovation_squared = _barometer_quality.innovation_squared;
		_barometer_diagnostics->whitened_innovation.col(3).setZero();
		_barometer_diagnostics->whitened_innovation(2, 3) = residual / std::sqrt(innovation_variance);
	}
	if (!std::isfinite(_barometer_quality.innovation_squared)) return reject(NavigationUpdateReason::kNumericalFailure);
	if (_barometer_quality.innovation_squared > nis_limit) return reject(NavigationUpdateReason::kInnovation);
	StateVector gain = P_ * observation.transpose() / innovation_variance;
	constrainReferenceGain(&gain);
	StateVector corrected = prior_ - gain * residual;
	const StateMatrix correction = StateMatrix::Identity() - gain * observation;
	StateMatrix covariance = correction * P_ * correction.transpose() + variance * gain * gain.transpose();
	if (!normalizeCorrection(&corrected, &covariance)) return reject(NavigationUpdateReason::kNumericalFailure);
	if (_barometer_diagnostics) {
		_barometer_diagnostics->posterior_state = corrected;
		_barometer_diagnostics->posterior_covariance = covariance;
		_barometer_diagnostics->correction_contributions.col(2) = -gain * residual;
	}
	P_ = covariance;
	posterior_ = prior_ = corrected;
	t_posterior_ = t_prior_ = time;
	_prediction_time = NAN;
	_barometer_quality.stamp = time;
	++_barometer_quality.accepted_updates;
	while (imus_.size() > 1 && imus_[1].t <= time) imus_.pop_front();
	return finish(NavigationUpdateReason::kAccepted);
}

bool EkfImu::resetBaroBias(const Scalar variance) {
	if (!std::isfinite(variance) || variance <= 0) return false;
	std::lock_guard<std::mutex> lock(mutex_);
	if (!std::isfinite(t_posterior_) || _relative_reference_active) return false;
	posterior_(BARO_BIAS) = 0;
	P_.row(BARO_BIAS).setZero();
	P_.col(BARO_BIAS).setZero();
	P_(BARO_BIAS, BARO_BIAS) = variance;
	prior_ = posterior_;
	t_prior_ = t_posterior_;
	_prediction_time = NAN;
	// Counters remain cumulative within this EKF session; the new reference has no accepted sample yet.
	_barometer_quality.stamp = NAN;
	_barometer_quality.innovation = NAN;
	_barometer_quality.innovation_squared = NAN;
	return true;
}

bool EkfImu::alignBarometerReference(const Scalar time, const Scalar independent_variance, Scalar* height) {
	if (!std::isfinite(time) || !std::isfinite(independent_variance) || independent_variance <= 0 || height == nullptr) return false;
	std::lock_guard<std::mutex> lock(mutex_);
	if (!std::isfinite(t_posterior_) || time < t_posterior_ || imus_.empty() || time > imus_.back().t) return false;
	const StateMatrix saved_covariance = P_;
	const StateVector saved_prior = prior_;
	const Scalar saved_time = t_prior_;
	const auto reject = [&]() {
		P_ = saved_covariance;
		prior_ = saved_prior;
		t_prior_ = saved_time;
		return false;
	};
	prior_ = posterior_;
	t_prior_ = t_posterior_;
	if (!propagatePriorAndCovariance(time) || !prior_.allFinite() || !P_.allFinite() || P_(POSZ, POSZ) < 0) return reject();
	// The shared navigation-height error belongs to the reference, not to every pressure sample's white noise.
	// With b = reference_height - true_height, Cov(x, b) = -Cov(x, z).
	const StateVector height_covariance = P_.col(POSZ);
	const Scalar bias_variance = P_(POSZ, POSZ) + independent_variance;
	if (!std::isfinite(bias_variance)) return reject();
	P_.col(BARO_BIAS) = -height_covariance;
	P_.row(BARO_BIAS) = -height_covariance.transpose();
	P_(BARO_BIAS, BARO_BIAS) = bias_variance;
	prior_(BARO_BIAS) = 0;
	posterior_ = prior_;
	t_posterior_ = t_prior_ = time;
	_prediction_time = NAN;
	_barometer_quality.stamp = NAN;
	_barometer_quality.innovation = NAN;
	_barometer_quality.innovation_squared = NAN;
	_barometer_reference_valid = true;
	_relative_reference_active = params_->baro_relative_reference;
	*height = posterior_(POSZ);
	while (imus_.size() > 1 && imus_[1].t <= time) imus_.pop_front();
	return true;
}

void EkfImu::clearBarometerReference() {
	std::lock_guard<std::mutex> lock(mutex_);
	_barometer_reference_valid = false;
	_barometer_quality.stamp = NAN;
	_barometer_quality.innovation = NAN;
	_barometer_quality.innovation_squared = NAN;
}

EkfImu::BarometerQuality EkfImu::barometerQuality() {
	std::lock_guard<std::mutex> lock(mutex_);
	BarometerQuality result = _barometer_quality;
	result.bias = posterior_(BARO_BIAS);
	result.bias_variance = P_(BARO_BIAS, BARO_BIAS);
	result.relative_height_variance = P_(POSZ, POSZ) + 2 * P_(POSZ, BARO_BIAS) + P_(BARO_BIAS, BARO_BIAS);
	result.reference_valid = _barometer_reference_valid;
	result.relative_reference_active = _relative_reference_active;
	result.valid = std::isfinite(result.stamp) && std::isfinite(result.bias) && std::isfinite(result.bias_variance) &&
	               result.bias_variance >= 0;
	return result;
}

bool EkfImu::addMotorSpeeds(const Vector<4>& speeds) {
  motor_speeds_ = speeds;
  return true;
}

bool EkfImu::healthy() const {
  return std::isfinite(t_posterior_) && std::isfinite(t_prior_) &&
         posterior_.allFinite() && prior_.allFinite() && P_.allFinite();
}

void EkfImu::logTiming() const {
  logger_.addPublishingVariable(
    "timer_process_ms",
    1000.0 * Vector<3>(timer_process_.mean(), timer_process_.min(),
                       timer_process_.max()));
}

void EkfImu::printTimings(const bool all) const {
  logger_ << timer_process_;
  if (all) {
    logger_ << timer_update_pose_;
    logger_ << timer_compute_gain_;
    logger_ << timer_propagation_;
    logger_ << timer_jacobian_;
  }
}

bool EkfImu::process() {
  if (imus_.empty()) return true;
  ScopedTicToc timer_process_tictoc(timer_process_);
  while (!poses_.empty() && poses_.front().t <= imus_.back().t) {
    const Pose pose = poses_.front();
    poses_.pop_front();
    if (pose.t <= t_posterior_) continue;
    const StateMatrix saved_covariance = P_;
    const bool updated = updatePose(pose);
    // A rejected jump must not leave covariance ahead of the posterior.
    if (!updated || t_posterior_ < pose.t) {
      P_ = saved_covariance;
      t_prior_ = t_posterior_;
      prior_ = posterior_;
    }
    if (!updated) return false;
    while (imus_.size() > 1 && imus_[1].t <= t_posterior_) imus_.pop_front();
  }
  return true;
}

bool EkfImu::updatePose(const Pose& pose) {
  ScopedTicToc timer_update_tictoc(timer_update_pose_);

  if (!propagatePriorAndCovariance(pose.t)) {
    logger_.error("Could not propagate to %1.6gs", pose.t);
    logger_.error("Prior at %1.6gs", t_prior_);
    logger_.error("Posterior at %1.6gs", t_posterior_);
    logger_.error("IMU queue has %zu samples from %1.6gs to %1.6gs",
                  imus_.size(), imus_.front().t, imus_.back().t);
    return false;
  }

  const Vector<3> p = prior_.segment<IDX::NPOS>(IDX::POS);
  const Quaternion q{prior_(IDX::ATTW), prior_(IDX::ATTX), prior_(IDX::ATTY),
                     prior_(IDX::ATTZ)};

  if (params_->jump_pos_threshold > 0.0 || params_->jump_att_threshold > 0.0) {
    const Vector<3> d_pos = pose.position - p;
    const Quaternion d_q = pose.attitude * q.conjugate();
    const Quaternion d_q_corrected =
      d_q.w() > 0.0 ? d_q : Quaternion(-d_q.w(), -d_q.x(), -d_q.y(), -d_q.z());
    const Scalar d_angle =
      d_q_corrected.w() < 0.99 ? 2.0 * acos(d_q_corrected.w()) : 0.0;
    const bool pos_jump = params_->jump_pos_threshold > 0.0 &&
                          d_pos.norm() > params_->jump_pos_threshold;
    const bool att_jump = params_->jump_att_threshold > 0.0 &&
                          d_angle > params_->jump_att_threshold;
    if (pos_jump || att_jump) {
      logger_.warn(
        "Detected jump in pose measurement!\n"
        "Time: %1.3f\n"
        "Position:  %1.1f m\n"
        "Angle:     %1.1f rad\n",
        pose.t, d_pos.norm(), d_angle);
      if (pos_jump) {
        logger_ << "Prior Pos: " << p.transpose() << std::endl;
        logger_ << "Meas Pos:  " << pose.position.transpose() << std::endl;
      }
      if (att_jump) {
        logger_ << "Prior Att: " << q.coeffs().transpose() << std::endl;
        logger_ << "Meas Att:  " << pose.attitude.coeffs().transpose()
                << std::endl;
      }
      static int n_jumps = 0;
      ++n_jumps;
      if (n_jumps < 10) {
        return true;
      } else {
        n_jumps = 0;
        logger_.warn("Reset state due to too many jumps!");
        QuadState state;
        state.setZero();
        state.t = pose.t;
        state.p = pose.position;
        state.q(pose.attitude);
        return init(state);
      }
    }
  }

  // Pose update residual and jacobian.
	Vector<SRPOSE> y;
	y.head<3>() = p - pose.position;
	y.tail<3>() = (pose.attitude.conjugate() * q).vec();

  Matrix<SRPOSE, IDX::SIZE> H = Matrix<SRPOSE, IDX::SIZE>::Zero();
  H.block<3, 3>(0, IDX::POS) = Matrix<3, 3>::Identity();
  H.block<3, 4>(3, IDX::ATT) =
    Q_left(pose.attitude.conjugate()).bottomRows<3>();

  // Compute Gain
  ScopedTicToc timer_gain_tictoc(timer_compute_gain_);

  const StateMatrix P = 0.5 * (P_ + P_.transpose());
  const Matrix<SRPOSE, IDX::SIZE> HP = H * P;
  const Matrix<SRPOSE, SRPOSE> S = HP * H.transpose() + R_pose_;
  const Matrix<SRPOSE, SRPOSE> S_inv = S.inverse();

  if (!S_inv.allFinite()) return false;

	Matrix<IDX::SIZE, SRPOSE> K = P * H.transpose() * S_inv;
	constrainReferenceGain(&K);
	StateVector new_posterior = prior_ - K * y;
	StateMatrix P_new;
	if (_relative_reference_active) {
		const StateMatrix correction = StateMatrix::Identity() - K * H;
		P_new = correction * P * correction.transpose() + K * R_pose_ * K.transpose();
		if (!normalizeCorrection(&new_posterior, &P_new)) return false;
	} else {
		new_posterior.segment<IDX::NATT>(IDX::ATT).normalize();
		P_new = P - K * HP;
	}

  if (!new_posterior.allFinite()) return false;

  t_posterior_ = t_prior_;
  posterior_ = new_posterior;
  prior_ = new_posterior;
	_prediction_time = NAN;
  P_ = 0.5 * (P_new + P_new.transpose());

  return true;
}

bool EkfImu::propagatePrior(const Scalar t) {
  if (!std::isfinite(t)) return false;

  if (!std::isfinite(t_posterior_) || t < t_posterior_) return false;
  if (!imus_.empty() && imus_.front().t > t_posterior_ &&
      imus_.size() == MAX_QUEUE_SIZE) return false;
  ScopedTicToc timer_propagation_tictoc(timer_propagation_);

  if (t < t_prior_) {
    if (t < t_posterior_) return false;
    t_prior_ = t_posterior_;
    prior_ = posterior_;
  }

  auto imu_ptr = std::lower_bound(
    imus_.begin(), imus_.end(), t_prior_,
    [](const ImuSample& imu, const Scalar tt) { return imu.t < tt; });

  Vector<SRIMU> imu_data = Vector<SRIMU>::Zero();
  Scalar t_target = t;

  if (imu_ptr < imus_.end()) {
    t_target = std::min(imu_ptr->t, t);
		imu_data.head<3>() = imu_ptr->omega;
		imu_data.tail<3>() = imu_ptr->acc;
  } else {
		imu_data.head<3>() = imu_last_.omega;
		imu_data.tail<3>() = imu_last_.acc;
  }

	const Scalar dt_max = params_->integration_step;
	while (t_prior_ < t) {
		if (imu_ptr < imus_.end()) {
			if (imu_ptr->t <= t_prior_) ++imu_ptr;
			if (imu_ptr < imus_.end()) {
				t_target = std::min(imu_ptr->t, t);
				imu_data.head<3>() = imu_ptr->omega;
				imu_data.tail<3>() = imu_ptr->acc;
      } else {
        t_target = t;
      }
    }

    while (t_prior_ < t_target) {
			// Integrate the representable interval, not a nominal dt rounded differently by a large absolute epoch.
			const Scalar next_time = std::min(t_target, t_prior_ + dt_max);
			const Scalar dt = next_time - t_prior_;
			if (!(dt > 0)) return false;

      const Quaternion q{prior_(IDX::ATTW), prior_(IDX::ATTX),
                         prior_(IDX::ATTY), prior_(IDX::ATTZ)};
      const Vector<3> omega =
        imu_data.head(3) - prior_.segment<IDX::NBOME>(IDX::BOME);
      const Vector<3> acc =
        imu_data.tail(3) - prior_.segment<IDX::NBACC>(IDX::BACC);

      prior_.segment<IDX::NPOS>(IDX::POS) +=
        0.5 * dt * prior_.segment<IDX::NVEL>(IDX::VEL);
      prior_.segment<IDX::NVEL>(IDX::VEL) +=
        dt * (GVEC + q.toRotationMatrix() * acc);
      prior_.segment<IDX::NPOS>(IDX::POS) +=
        0.5 * dt * prior_.segment<IDX::NVEL>(IDX::VEL);

      prior_.segment<IDX::NATT>(IDX::ATT) +=
        0.5 * dt * Q_left(q) * Vector<4>(0, omega.x(), omega.y(), omega.z());
      prior_.segment<IDX::NATT>(IDX::ATT).normalize();

			t_prior_ = next_time;
    }
    t_prior_ = t_target;
  }

  return true;
}

bool EkfImu::propagatePriorAndCovariance(const Scalar t) {
  if (!std::isfinite(t)) return false;

  if (!std::isfinite(t_posterior_) || t < t_posterior_) return false;
  if (!imus_.empty() && imus_.front().t > t_posterior_ &&
      imus_.size() == MAX_QUEUE_SIZE) return false;
  ScopedTicToc timer_propagation_tictoc(timer_propagation_);

  if (t < t_prior_) {
    if (t < t_posterior_) return false;
    t_prior_ = t_posterior_;
    prior_ = posterior_;
  }

  auto imu_ptr = std::lower_bound(
    imus_.begin(), imus_.end(), t_prior_,
    [](const ImuSample& imu, const Scalar tt) { return imu.t < tt; });

  Vector<SRIMU> imu_data = Vector<SRIMU>::Zero();
  Scalar t_target = t;

  if (imu_ptr < imus_.end()) {
    t_target = std::min(imu_ptr->t, t);
		imu_data.head<3>() = imu_ptr->omega;
		imu_data.tail<3>() = imu_ptr->acc;
  } else {
		imu_data.head<3>() = imu_last_.omega;
		imu_data.tail<3>() = imu_last_.acc;
  }

	const Scalar dt_max = params_->integration_step;

  while (t_prior_ < t) {
    if (imu_ptr < imus_.end()) {
      if (imu_ptr->t <= t_prior_) ++imu_ptr;
      if (imu_ptr < imus_.end()) {
        t_target = std::min(imu_ptr->t, t);
				imu_data.head<3>() = imu_ptr->omega;
				imu_data.tail<3>() = imu_ptr->acc;
      } else {
        t_target = t;
      }
    }

    while (t_prior_ < t_target) {
			// Integrate the representable interval, not a nominal dt rounded differently by a large absolute epoch.
			const Scalar next_time = std::min(t_target, t_prior_ + dt_max);
			const Scalar dt = next_time - t_prior_;
			if (!(dt > 0)) return false;

      const Quaternion q{prior_(IDX::ATTW), prior_(IDX::ATTX),
                         prior_(IDX::ATTY), prior_(IDX::ATTZ)};
      const Vector<3> omega =
        imu_data.head(3) - prior_.segment<IDX::NBOME>(IDX::BOME);
      const Vector<3> acc =
        imu_data.tail(3) - prior_.segment<IDX::NBACC>(IDX::BACC);

      const Matrix<4, 4> Qleftq = Q_left(q);
      const Matrix<3, 3> R = q.toRotationMatrix();

      StateMatrix F = StateMatrix::Zero();
      Matrix<IDX::SIZE, SRIMU> G = Matrix<IDX::SIZE, SRIMU>::Zero();

      // d/dv p_dot
      F.block<IDX::NPOS, IDX::NVEL>(IDX::POS, IDX::VEL) =
        Matrix<3, 3>::Identity();

      // d/dq q_dot
      const Quaternion qomega{0, omega.x(), omega.y(), omega.z()};
      F.block<IDX::NATT, IDX::NATT>(IDX::ATT, IDX::ATT) = 0.5 * Q_right(qomega);

      // d/dbw q_dot
      F.block<IDX::NATT, IDX::NBOME>(IDX::ATT, IDX::BOME) =
        -0.5 * Qleftq.rightCols(3);

      // d/dw q_dot
      G.block<IDX::NATT, 3>(IDX::ATT, 0) = 0.5 * Qleftq.rightCols(3);

      // d/dq v_dot
      const Quaternion qacc{0, acc.x(), acc.y(), acc.z()};
      const Vector<4> v_QrTqa =
        Q_right(q).transpose() * Vector<4>(0, acc.x(), acc.y(), acc.z());
      F.block<IDX::NVEL, IDX::NATT>(IDX::VEL, IDX::ATT) =
        (Q_right(Quaternion(v_QrTqa(0), v_QrTqa(1), v_QrTqa(2), v_QrTqa(3))) +
         Qleftq * Q_left(qacc) * qConjugateJacobian())
          .bottomRows(3);

      // d/dba v_dot
      F.block<IDX::NVEL, IDX::NBACC>(IDX::VEL, IDX::BACC) = -R;

      // d/da v_dot
      G.block<IDX::NVEL, 3>(IDX::VEL, 3) = R;

			const bool continuous = params_->process_noise_model == "continuous_psd";
			StateMatrix transition = StateMatrix::Identity() + dt * F;
			if (continuous) transition.noalias() += (0.5 * dt * dt) * F * F;

			prior_.segment<IDX::NPOS>(IDX::POS) += 0.5 * dt * prior_.segment<IDX::NVEL>(IDX::VEL);
			prior_.segment<IDX::NVEL>(IDX::VEL) += dt * (GVEC + R * acc);
			prior_.segment<IDX::NPOS>(IDX::POS) += 0.5 * dt * prior_.segment<IDX::NVEL>(IDX::VEL);
			prior_.segment<IDX::NATT>(IDX::ATT) += 0.5 * dt * Qleftq * Vector<4>(0, omega.x(), omega.y(), omega.z());

			// Bias rows of the transition are identity. Keep both cross-covariance blocks
			// while avoiding dense products for these unchanged rows and columns.
			StateMatrix transported = P_;
			transported.topRows<IDX::BOME>().noalias() = transition.topRows<IDX::BOME>() * P_;
			StateMatrix covariance = transported;
			covariance.leftCols<IDX::BOME>().noalias() = transported * transition.topRows<IDX::BOME>().transpose();
			if (continuous) {
				// W is continuous covariance per second, independent of IMU or numerical integration frequency.
				// Integrate (I+sF) W (I+sF)' exactly on [0,dt] in a sum-of-PSD form.
				// The dt^3 term retains position/velocity and bias random-walk cross covariances.
				const StateMatrix spectral_density = G * R_imu_ * G.transpose() + Q_;
				const StateMatrix midpoint = StateMatrix::Identity() + 0.5 * dt * F;
				covariance.noalias() += dt * midpoint * spectral_density * midpoint.transpose();
				covariance.noalias() += (dt * dt * dt / 12) * F * spectral_density * F.transpose();
			} else {
				// IMU noise drives only attitude/velocity; both configured noise matrices are diagonal.
				constexpr int kDrivenStates = IDX::NATT + IDX::NVEL;
				const Matrix<kDrivenStates, SRIMU> dt_g = dt * G.middleRows<kDrivenStates>(IDX::ATT);
				covariance.block<kDrivenStates, kDrivenStates>(IDX::ATT, IDX::ATT).noalias() +=
				        dt_g * R_imu_.diagonal().asDiagonal() * dt_g.transpose();
				covariance.diagonal() += (dt * dt) * Q_.diagonal();
			}
			if (!_relative_reference_active) covariance(BARO_BIAS, BARO_BIAS) += params_->baro_bias_random_walk * dt;
			if (continuous) {
				// The state normalization is a coordinate transformation; apply its Jacobian to P as well.
				if (!normalizeCorrection(&prior_, &covariance)) return false;
			} else {
				prior_.segment<IDX::NATT>(IDX::ATT).normalize();
			}
			P_ = (0.5 * (covariance + covariance.transpose())).eval();

			t_prior_ = next_time;
    }
    t_prior_ = t_target;
  }

  return true;
}

bool EkfImu::updateParameters(const std::shared_ptr<EkfImuParameters>& params) {
  if (!params || !params->valid()) return false;

  std::lock_guard<std::mutex> lock(mutex_);

	if (_relative_reference_active && (!params->baro_relative_reference || params->baro_bias_random_walk != 0)) return false;
  params_ = params;
	_prediction_time = NAN;

	Q_ = (StateVector() << params_->Q_pos, params_->Q_att, params_->Q_vel, params_->Q_bome, params_->Q_bacc, 0.0)
	             .finished()
	             .asDiagonal();
	Q_init_ = (StateVector() << params_->Q_init_pos, params_->Q_init_att, params_->Q_init_vel, params_->Q_init_bome,
	           params_->Q_init_bacc, params_->Q_init_baro_bias)
	                  .finished()
	                  .asDiagonal();

	R_pose_ = (Vector<SRPOSE>() << params_->R_pos, params_->R_att).finished().asDiagonal();
	R_imu_ = (Vector<SRIMU>() << params_->R_omega, params_->R_acc).finished().asDiagonal();

	return true;
}

bool EkfImu::vectorToState(const Scalar t, const StateVector& x,
                           QuadState* const state) const {
  if (!std::isfinite(t) || !x.allFinite() || state == nullptr) return false;
  state->t = t;
  state->p = x.segment<IDX::NPOS>(IDX::POS);
  state->qx = x.segment<IDX::NATT>(IDX::ATT);
  state->v = x.segment<IDX::NVEL>(IDX::VEL);

  state->bw = x.segment<IDX::NBOME>(IDX::BOME);
  state->ba = x.segment<IDX::NBACC>(IDX::BACC);
  state->qx.normalize();
  state->w = imu_last_.omega - state->bw;
  state->a = GVEC + state->R() * (imu_last_.acc - state->ba);
  state->mot = motor_speeds_;

  return true;
}

bool EkfImu::stateToVector(const QuadState& state, Scalar* const t,
                           StateVector* const x) const {
  if (!state.valid() || t == nullptr || x == nullptr) return false;

  *t = state.t;
  x->segment<IDX::NPOS>(IDX::POS) = state.p;
  x->segment<IDX::NATT>(IDX::ATT) = state.qx;
  x->segment<IDX::NVEL>(IDX::VEL) = state.v;
  x->segment<IDX::NBOME>(IDX::BOME) = state.bw;
  x->segment<IDX::NBACC>(IDX::BACC) = state.ba;
	(*x)(BARO_BIAS) = 0;

  return true;
}

}  // namespace agi
