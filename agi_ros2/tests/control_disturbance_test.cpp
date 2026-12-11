#include "agi_ros2/control_disturbance.h"

#include <gtest/gtest.h>

namespace agi_ros2 {
namespace {

const agi::Vector<3> kZero = agi::Vector<3>::Zero();
const auto kLevel = agi::Quaternion::Identity();

TEST(ControlDisturbance, IntegratesConfirmedThrustChangesAndMeasuredAttitude) {
	constexpr double dt = 0.01;
	const agi::Vector<3> d(0.8, -0.5, 0.4);
	for (double epoch : {12.0, 320000.0}) {
		// A simulated /clock and a host monotonic clock can have unrelated origins.
		ControlDisturbance filter{agi::Quadrotor()};
		const agi::Quaternion tilt(Eigen::AngleAxisd(0.25, agi::Vector<3>::UnitY()));
		agi::Vector<3> position = kZero, velocity = kZero;
		filter.issued(1, epoch, agi::G);
		filter.confirm(1, epoch, true);
		ASSERT_FALSE(filter.update(epoch, position, velocity, tilt, kZero, kZero));
		double thrust = agi::G;
		for (int i = 0; i < 400; ++i) {
			const double start = epoch + i * dt;
			const double next = agi::G + (i % 2 ? 3.0 : -3.0);
			const double split = i % 2 ? 0.002 : 0.008;
			const uint64_t sequence = i + 2;
			filter.issued(sequence, start + 0.001, next);
			filter.confirm(sequence, start + split, true);
			const agi::Vector<3> axis = tilt * agi::Vector<3>::UnitZ();
			const agi::Vector<3> a1 = thrust * axis + agi::GVEC + d;
			const agi::Vector<3> a2 = next * axis + agi::GVEC + d;
			position += velocity * split + 0.5 * split * split * a1;
			velocity += split * a1;
			const double rest = dt - split;
			position += velocity * rest + 0.5 * rest * rest * a2;
			velocity += rest * a2;
			ASSERT_TRUE(filter.update(epoch + (i + 1) * dt, position, velocity, tilt, kZero, kZero));
			thrust = next;
		}
		EXPECT_LT((filter.disturbance() - d).cwiseAbs().maxCoeff(), 0.005);
	}
}

TEST(ControlDisturbance, ModeledBodyDragIsExcludedFromEstimatedDisturbance) {
	agi::Quadrotor quad;
	quad.m_ = 2.0;
	quad.aero_coeff_1_ << 0.4, 0.6, 0.2;
	quad.aero_coeff_3_ << 0.1, 0.2, 0.3;
	quad.aero_coeff_h_ = 0.05;
	ControlDisturbance filter(quad);
	const agi::Quaternion attitude(Eigen::AngleAxisd(0.5, agi::Vector<3>::UnitZ()));
	const agi::Vector<3> velocity = attitude * agi::Vector<3>(2, -1, 0);
	// Constant velocity under an external acceleration that balances drag.
	const agi::Vector<3> disturbance = attitude * agi::Vector<3>(1.6, -0.8, -0.25) / quad.m_;
	for (int i = 0; i < 400; ++i) {
		const double time = 10.0 + i * 0.01;
		filter.issued(i, time, agi::G);
		filter.confirm(i, time, true);
		EXPECT_EQ(filter.update(time, velocity * (i * 0.01), velocity, attitude, kZero, kZero), i > 0);
	}
	EXPECT_LT((filter.disturbance() - disturbance).norm(), 0.005);
}

TEST(ControlDisturbance, MissingOrRejectedReceiptsNeverBecomeKnownInput) {
	ControlDisturbance filter{agi::Quadrotor()};
	const auto sample = [&](double time) { return filter.update(time, kZero, kZero, kLevel, kZero, kZero); };
	filter.issued(1, 1.0, agi::G);
	filter.confirm(1, 1.0, true);
	EXPECT_FALSE(sample(1.0));
	EXPECT_TRUE(sample(1.01));
	const auto estimate = filter.disturbance();
	filter.issued(2, 1.012, 20.0);
	EXPECT_TRUE(sample(1.02));
	EXPECT_TRUE(filter.disturbance().isApprox(estimate));
	EXPECT_FALSE(sample(1.04));  // No receipt within the command lease.
	EXPECT_TRUE(filter.disturbance().isZero());
	filter.issued(3, 1.045, agi::G);
	filter.confirm(3, 1.046, true);  // Sequence 2 was lost.
	EXPECT_FALSE(sample(1.05));
	EXPECT_TRUE(sample(1.06));
	filter.issued(4, 1.061, agi::G);
	filter.issued(5, 1.064, agi::G);
	filter.confirm(4, 1.062, false);
	filter.confirm(5, 1.065, true);
	EXPECT_FALSE(sample(1.07));
	EXPECT_TRUE(sample(1.08));
	filter.reset();
	filter.confirm(5, 1.09, true);
	EXPECT_FALSE(sample(1.10));
	EXPECT_FALSE(sample(1.11));
}

TEST(ControlDisturbance, RepeatedSamplesAndClockRegressionsDoNotAdvanceTheFilter) {
	ControlDisturbance filter{agi::Quadrotor()};
	filter.issued(1, 10.0, agi::G);
	filter.confirm(1, 10.0, true);
	EXPECT_FALSE(filter.update(10.0, kZero, kZero, kLevel, kZero, kZero));
	EXPECT_TRUE(filter.update(10.01, kZero, kZero, kLevel, kZero, kZero));
	EXPECT_TRUE(filter.update(10.01, agi::Vector<3>::Ones(), agi::Vector<3>::Ones(), kLevel, kZero, kZero));
	EXPECT_TRUE(filter.disturbance().isZero());
	EXPECT_FALSE(filter.update(9.0, kZero, kZero, kLevel, kZero, kZero));
	EXPECT_TRUE(filter.disturbance().isZero());
	filter.issued(2, 9.0, agi::G);
	filter.confirm(2, 8.0, true);
	EXPECT_FALSE(filter.update(9.01, kZero, kZero, kLevel, kZero, kZero));
	EXPECT_FALSE(filter.update(9.02, kZero, kZero, kLevel, kZero, kZero));
}

}  // namespace
}  // namespace agi_ros2
