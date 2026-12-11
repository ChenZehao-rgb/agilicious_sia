#pragma once

#include "agilib/base/parameter_base.hpp"

namespace agi {

struct MpcParameters : public ParameterBase {
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW

	MpcParameters();
	MpcParameters(const MpcParameters& rhs) = default;

	using ParameterBase::load;
	bool load(const Yaml& node) override;
	bool valid() const override;

	bool timing_;
	bool disturbance_compensation_ = false;
	bool disturbance_hover_equilibrium_ = false;
	Vector<3> Q_pos_;
	Vector<3> Q_att_;
	Vector<3> Q_vel_;
	Vector<3> Q_omega_;
	// Rotor-force input weights in front-right, back-left, back-right, front-left order.
	Vector<4> R_;
	Scalar exp_decay_;

	friend std::ostream& operator<<(std::ostream& os, const MpcParameters& params);
};

}  // namespace agi
