#include "agilib/controller/mpc/mpc_params.hpp"

#include <cmath>

namespace agi {

MpcParameters::MpcParameters()
        : timing_(true),
          Q_pos_(200, 200, 500),
          Q_att_(5, 5, 200),
          Q_vel_(Vector<3>::Constant(1)),
          Q_omega_(Vector<3>::Ones()),
          R_(Vector<4>::Constant(6.0)),
          exp_decay_(1.0) {}

bool MpcParameters::load(const Yaml& node) {
	if (!node.isNode()) return false;
	if (node["R_collective_thrust"].isDefined() || node["R_body_rates"].isDefined()) {
		throw ParameterException("Rotor-thrust MPC requires Q_omega_xy, Q_omega_z and rotor-force R");
	}
	for (const auto* name : {"cog_abs_velocity_limit", "cog_abs_omega_limit", "cog_rel_hover_thrust_limit", "cog_height_limit",
	                         "Q_cog_omega", "Q_cog_legnths", "Q_cog_lengths", "Q_cog_omega_init", "Q_cog_legnths_init",
	                         "Q_cog_lengths_init", "R_cog", "max_wait_time_before_preparation", "max_wait_time_after_preparation"}) {
		if (node[name].isDefined()) {
			throw ParameterException(std::string("Obsolete rotor-force MPC parameter: ") + name);
		}
	}
	for (const auto* name : {"threaded_preparation", "cog_enable"}) {
		if (node[name].isDefined() && node[name].as<bool>()) {
			throw ParameterException(std::string("Rotor-thrust MPC does not support ") + name);
		}
	}
	node["timing"].getIfDefined(timing_);
	node["disturbance_compensation"].getIfDefined(disturbance_compensation_);
	node["disturbance_hover_equilibrium"].getIfDefined(disturbance_hover_equilibrium_);
	Q_pos_(0) = node["Q_pos_x"].as<Scalar>();
	Q_pos_(1) = node["Q_pos_y"].as<Scalar>();
	Q_pos_(2) = node["Q_pos_z"].as<Scalar>();
	Q_att_(0) = node["Q_att_x"].as<Scalar>();
	Q_att_(1) = node["Q_att_y"].as<Scalar>();
	Q_att_(2) = node["Q_att_z"].as<Scalar>();
	node["Q_vel"] >> Q_vel_;
	const auto roll_pitch = node["Q_omega_xy"];
	const auto rotor_forces = node["R"];
	if (!roll_pitch.isValue() && !(roll_pitch.isSequence() && roll_pitch.size() == 2)) {
		throw ParameterException("Q_omega_xy requires a scalar or two axis weights");
	}
	if (!rotor_forces.isValue() && !(rotor_forces.isSequence() && rotor_forces.size() == 4)) {
		throw ParameterException("R requires a scalar or four rotor-force weights");
	}
	Vector<2> roll_pitch_weights;
	roll_pitch >> roll_pitch_weights;
	Q_omega_.head<2>() = roll_pitch_weights;
	Q_omega_(2) = node["Q_omega_z"].as<Scalar>();
	rotor_forces >> R_;
	exp_decay_ = node["exp_decay"].as<Scalar>();
	return valid();
}

bool MpcParameters::valid() const {
	return Q_pos_.allFinite() && (Q_pos_.array() >= 0.0).all() && Q_att_.allFinite() && (Q_att_.array() >= 0.0).all() &&
	       Q_vel_.allFinite() && (Q_vel_.array() >= 0.0).all() && Q_omega_.allFinite() && (Q_omega_.array() >= 0.0).all() &&
	       R_.allFinite() && (R_.array() >= 0.0).all() && std::isfinite(exp_decay_) && exp_decay_ > 0.0;
}

std::ostream& operator<<(std::ostream& os, const MpcParameters& params) {
	return os << "Rotor-thrust MPC Parameters\n"
	          << "timing: " << params.timing_ << '\n'
	          << "disturbance_compensation: " << params.disturbance_compensation_ << '\n'
	          << "disturbance_hover_equilibrium: " << params.disturbance_hover_equilibrium_ << '\n'
	          << "Q_pos: " << params.Q_pos_.transpose() << '\n'
	          << "Q_att: " << params.Q_att_.transpose() << '\n'
	          << "Q_vel: " << params.Q_vel_.transpose() << '\n'
	          << "Q_omega: " << params.Q_omega_.transpose() << '\n'
	          << "R: " << params.R_.transpose() << '\n'
	          << "exp_decay: " << params.exp_decay_ << '\n';
}

}  // namespace agi
