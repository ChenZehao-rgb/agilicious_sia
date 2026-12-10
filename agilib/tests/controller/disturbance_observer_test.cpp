#include "agilib/controller/mpc/disturbance_observer.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>

namespace agi {
namespace {

constexpr Scalar kDt = 0.02;
const Vector<3> kDisturbance(0.8, -0.5, 1.2);
const Vector<3> kDisturbanceSpectralDensity(0.12, 0.20, 0.28);
const Vector<3> kPositionVariance = Vector<3>::Constant(0.0025);
const Vector<3> kVelocityVariance = Vector<3>::Constant(0.01);

class DisturbanceObserverTest : public ::testing::Test {
protected:
	void SetUp() override {
		initial_variance << kPositionVariance, kVelocityVariance, Vector<3>::Ones();
		ASSERT_TRUE(observer.reset(position, velocity, initial_variance, kDisturbanceSpectralDensity));
	}

	bool advance(int step, Scalar dt, const Vector<3>& disturbance, const Vector<3>& position_noise = Vector<3>::Zero(),
	             const Vector<3>& velocity_noise = Vector<3>::Zero()) {
		const Vector<3> nominal_acceleration(0.4 * std::sin(0.03 * step), 0.2 * std::cos(0.05 * step), -0.3);
		const Vector<3> actual_acceleration = nominal_acceleration + disturbance;
		position += dt * velocity + (0.5 * dt * dt) * actual_acceleration;
		velocity += dt * actual_acceleration;
		return observer.predict(nominal_acceleration, dt) &&
		       observer.correct(position + position_noise, velocity + velocity_noise, kPositionVariance, kVelocityVariance);
	}

	DisturbanceObserver observer;
	Vector<3> position{1.0, -2.0, 3.0};
	Vector<3> velocity{-0.3, 0.5, 0.9};
	Vector<9> initial_variance;
};

TEST_F(DisturbanceObserverTest, EstimatesConstantDisturbanceOnAllAxes) {
	for (int step = 0; step < 200; ++step) {
		ASSERT_TRUE(advance(step, kDt, kDisturbance)) << step;
	}
	EXPECT_LT((observer.disturbance() - kDisturbance).cwiseAbs().maxCoeff(), 0.005);
}

TEST_F(DisturbanceObserverTest, TracksStepDisturbance) {
	for (int step = 0; step < 100; ++step) {
		ASSERT_TRUE(advance(step, kDt, Vector<3>::Zero())) << step;
	}
	EXPECT_LT(observer.disturbance().cwiseAbs().maxCoeff(), 1e-10);
	for (int step = 100; step < 250; ++step) {
		ASSERT_TRUE(advance(step, kDt, kDisturbance)) << step;
	}
	EXPECT_LT((observer.disturbance() - kDisturbance).cwiseAbs().maxCoeff(), 0.01);
}

TEST_F(DisturbanceObserverTest, NominalAccelerationProducesNoDisturbance) {
	for (int step = 0; step < 200; ++step) {
		ASSERT_TRUE(advance(step, kDt, Vector<3>::Zero())) << step;
		EXPECT_LT(observer.disturbance().cwiseAbs().maxCoeff(), 1e-10) << step;
	}
}

TEST_F(DisturbanceObserverTest, FiltersNoisyMeasurementsWithSymmetricPositiveSemidefiniteCovariance) {
	std::mt19937 generator(42);
	std::normal_distribution<Scalar> position_noise_distribution(0.0, std::sqrt(kPositionVariance(0)));
	std::normal_distribution<Scalar> velocity_noise_distribution(0.0, std::sqrt(kVelocityVariance(0)));
	Vector<3> squared_error = Vector<3>::Zero();
	for (int step = 0; step < 1000; ++step) {
		Vector<3> position_noise;
		Vector<3> velocity_noise;
		for (int axis = 0; axis < 3; ++axis) {
			position_noise(axis) = position_noise_distribution(generator);
			velocity_noise(axis) = velocity_noise_distribution(generator);
		}
		ASSERT_TRUE(advance(step, kDt, kDisturbance, position_noise, velocity_noise)) << step;
		if (step >= 500) {
			squared_error += (observer.disturbance() - kDisturbance).cwiseAbs2();
		}
		const Matrix<9>& covariance = observer.covariance();
		ASSERT_TRUE(covariance.allFinite()) << step;
		EXPECT_TRUE(covariance.isApprox(covariance.transpose(), 1e-12)) << step;
		const Eigen::SelfAdjointEigenSolver<Matrix<9>> solver(covariance, Eigen::EigenvaluesOnly);
		ASSERT_EQ(solver.info(), Eigen::Success) << step;
		EXPECT_GE(solver.eigenvalues().minCoeff(), -1e-12) << step;
	}
	EXPECT_LT((squared_error / 500.0).cwiseSqrt().maxCoeff(), 0.25);
}

TEST(DisturbanceObserver, IntegratesDisturbanceNoiseIntoAllCovarianceBlocks) {
	DisturbanceObserver observer;
	ASSERT_TRUE(observer.reset(Vector<3>::Zero(), Vector<3>::Zero(), Vector<9>::Zero(), kDisturbanceSpectralDensity));
	constexpr Scalar h = 0.4;
	ASSERT_TRUE(observer.predict(Vector<3>::Zero(), h));
	Matrix<3> time_factors;
	time_factors << std::pow(h, 5) / 20.0, std::pow(h, 4) / 8.0, std::pow(h, 3) / 6.0,
	                std::pow(h, 4) / 8.0, std::pow(h, 3) / 3.0, std::pow(h, 2) / 2.0,
	                std::pow(h, 3) / 6.0, std::pow(h, 2) / 2.0, h;
	for (int row = 0; row < 9; ++row) {
		for (int col = 0; col < 9; ++col) {
			const Scalar expected =
			        row % 3 == col % 3 ? time_factors(row / 3, col / 3) * kDisturbanceSpectralDensity(row % 3) : 0.0;
			EXPECT_NEAR(observer.covariance()(row, col), expected, 1e-15) << row << ", " << col;
		}
	}
}

TEST_F(DisturbanceObserverTest, VariableDtPreservesCovarianceAndConvergence) {
	constexpr std::array<Scalar, 5> steps{0.006, 0.018, 0.033, 0.011, 0.027};
	DisturbanceObserver split = observer;
	DisturbanceObserver single = observer;
	const Vector<3> nominal_acceleration(0.2, -0.3, 0.1);
	for (const Scalar dt : steps) {
		ASSERT_TRUE(split.predict(nominal_acceleration, dt));
	}
	ASSERT_TRUE(single.predict(nominal_acceleration, std::accumulate(steps.begin(), steps.end(), 0.0)));
	EXPECT_TRUE(split.covariance().isApprox(single.covariance(), 1e-12));

	for (int step = 0; step < 250; ++step) {
		ASSERT_TRUE(advance(step, steps[step % steps.size()], kDisturbance)) << step;
	}
	EXPECT_LT((observer.disturbance() - kDisturbance).cwiseAbs().maxCoeff(), 0.005);
}

TEST_F(DisturbanceObserverTest, RejectsInvalidInputsWithoutChangingEstimate) {
	for (int step = 0; step < 20; ++step) {
		ASSERT_TRUE(advance(step, kDt, kDisturbance)) << step;
	}
	DisturbanceObserver reference = observer;
	const Scalar nan = std::numeric_limits<Scalar>::quiet_NaN();
	const Scalar largest = std::numeric_limits<Scalar>::max();
	const Vector<3> invalid_position(nan, 0.0, 0.0);
	const Vector<3> invalid_velocity(0.0, INF, 0.0);
	const Vector<3> negative_variance(-1.0, 1.0, 1.0);
	Vector<9> invalid_initial_variance = initial_variance;
	invalid_initial_variance(8) = INF;

	EXPECT_FALSE(observer.reset(invalid_position, velocity, initial_variance, kDisturbanceSpectralDensity));
	EXPECT_FALSE(observer.reset(position, invalid_velocity, initial_variance, kDisturbanceSpectralDensity));
	EXPECT_FALSE(observer.reset(position, velocity, invalid_initial_variance, kDisturbanceSpectralDensity));
	EXPECT_FALSE(observer.reset(position, velocity, initial_variance, negative_variance));
	EXPECT_FALSE(observer.predict(invalid_position, kDt));
	for (const Scalar dt : {0.0, -kDt, nan, INF, largest}) {
		EXPECT_FALSE(observer.predict(Vector<3>::Ones(), dt));
	}
	EXPECT_FALSE(observer.correct(invalid_position, velocity, kPositionVariance, kVelocityVariance));
	EXPECT_FALSE(observer.correct(position, invalid_velocity, kPositionVariance, kVelocityVariance));
	EXPECT_FALSE(observer.correct(position, velocity, Vector<3>::Zero(), kVelocityVariance));
	EXPECT_FALSE(observer.correct(position, velocity, kPositionVariance, negative_variance));
	EXPECT_FALSE(observer.correct(position, velocity, kPositionVariance, invalid_velocity));
	EXPECT_TRUE((observer.disturbance() - reference.disturbance()).isZero(0.0));
	EXPECT_TRUE((observer.covariance() - reference.covariance()).isZero(0.0));

	const Vector<3> next_position = position + Vector<3>(0.1, -0.2, 0.3);
	const Vector<3> next_velocity = velocity + Vector<3>(-0.1, 0.3, 0.2);
	ASSERT_TRUE(observer.correct(next_position, next_velocity, kPositionVariance, kVelocityVariance));
	ASSERT_TRUE(reference.correct(next_position, next_velocity, kPositionVariance, kVelocityVariance));
	EXPECT_TRUE((observer.disturbance() - reference.disturbance()).isZero(0.0));

	Vector<9> large_initial_variance = initial_variance;
	large_initial_variance(0) = largest;
	ASSERT_TRUE(observer.reset(position, velocity, large_initial_variance, kDisturbanceSpectralDensity));
	EXPECT_FALSE(observer.correct(position, velocity, Vector<3>::Constant(largest), kVelocityVariance));
	EXPECT_TRUE(observer.disturbance().isZero(0.0));
	EXPECT_TRUE((observer.covariance().diagonal() - large_initial_variance).isZero(0.0));
}

TEST_F(DisturbanceObserverTest, InvalidateAndResetRestoreInitialConditions) {
	DisturbanceObserver uninitialized;
	EXPECT_TRUE(uninitialized.disturbance().array().isNaN().all());
	EXPECT_TRUE(uninitialized.covariance().array().isNaN().all());
	EXPECT_FALSE(uninitialized.predict(Vector<3>::Zero(), kDt));
	EXPECT_FALSE(uninitialized.correct(position, velocity, kPositionVariance, kVelocityVariance));

	for (int step = 0; step < 200; ++step) {
		ASSERT_TRUE(advance(step, kDt, kDisturbance)) << step;
	}
	ASSERT_GT(observer.disturbance().norm(), 1.0);
	observer.invalidate();
	EXPECT_TRUE(observer.disturbance().array().isNaN().all());
	EXPECT_TRUE(observer.covariance().array().isNaN().all());
	EXPECT_FALSE(observer.predict(Vector<3>::Zero(), kDt));
	EXPECT_FALSE(observer.correct(position, velocity, kPositionVariance, kVelocityVariance));

	position = Vector<3>(-2.0, 1.0, 0.5);
	velocity = Vector<3>(0.4, -0.8, 1.0);
	const Vector<9> reset_variance = 2.0 * initial_variance;
	ASSERT_TRUE(observer.reset(position, velocity, reset_variance, Vector<3>::Zero()));
	EXPECT_TRUE(observer.disturbance().isZero(0.0));
	EXPECT_TRUE((observer.covariance() - reset_variance.asDiagonal().toDenseMatrix()).isZero(0.0));
	ASSERT_TRUE(advance(0, kDt, Vector<3>::Zero()));
	EXPECT_LT(observer.disturbance().cwiseAbs().maxCoeff(), 1e-12);
	EXPECT_LT(observer.covariance()(6, 6), reset_variance(6));
}

}  // namespace
}  // namespace agi
