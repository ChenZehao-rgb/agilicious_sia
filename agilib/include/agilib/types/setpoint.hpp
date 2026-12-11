#pragma once

#include <memory>

#include "agilib/types/command.hpp"
#include "agilib/types/quad_state.hpp"

namespace agi {

struct Setpoint {
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW

	Setpoint() = default;
	Setpoint(const QuadState& state, const Command& input) : state(state), input(input) {}

	QuadState state;
	Command input;
	// The reference source explicitly selected its steady-hover branch for this sample.
	bool steady_hover = false;
};

using SetpointVector = std::vector<Setpoint>;

}  // namespace agi
