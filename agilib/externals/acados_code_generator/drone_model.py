"""Generate the single-rotor-thrust rigid-body MPC with an external ENU disturbance."""

import argparse

import casadi as ca
import future_fstrings
import numpy as np
import scipy.linalg

# The pinned acados checkout uses this encoding; explicit registration also
# supports dependencies installed with pip --target and exposed via PYTHONPATH.
future_fstrings.register()
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

GRAVITY = 9.8066
HORIZON_STEPS = 20
HORIZON_SECONDS = 1.0

# Generation and equation-check fixture. The controller supplies its own vehicle at runtime.
DEFAULT_PARAMETERS = np.r_[
    0.752, [1.0, 0.0, 0.0, 0.0], np.zeros(7),
    [0.075, -0.075, -0.075, 0.075], [-0.1, 0.1, -0.1, 0.1],
    0.022, [0.0025, 0.0021, 0.0043], np.zeros(3),
]
HOVER_STATE = np.r_[np.zeros(3), [1.0, 0.0, 0.0, 0.0], np.zeros(6)]
HOVER_THRUSTS = np.full(4, DEFAULT_PARAMETERS[0] * GRAVITY / 4)


def quat_mult(q1, q2):
    return ca.vertcat(
        q1[0] * q2[0] - ca.dot(q1[1:4], q2[1:4]),
        q1[0] * q2[1:4] + q2[0] * q1[1:4] + ca.cross(q1[1:4], q2[1:4]),
    )


def quat_error(q, q_ref):
    error = quat_mult(ca.vertcat(q[0], -q[1:4]), q_ref)
    # Preserve the existing tilt-prioritized nonlinear least-squares residual.
    denominator = ca.sqrt(error[0] ** 2 + error[3] ** 2 + 1e-3)
    return ca.vertcat(
        error[0] * error[1] - error[2] * error[3],
        error[0] * error[2] + error[1] * error[3],
        error[3],
    ) / denominator


def rotate_quat(q, vector):
    return quat_mult(
        quat_mult(q, ca.vertcat(0, vector)), ca.vertcat(q[0], -q[1:4])
    )[1:4]


def drone_model():
    model = AcadosModel()
    model.name = "drone_model"
    position = ca.SX.sym("position", 3)
    attitude = ca.SX.sym("attitude", 4)
    velocity = ca.SX.sym("velocity", 3)
    bodyrates = ca.SX.sym("bodyrates", 3)
    thrusts = ca.SX.sym("rotor_thrust_N", 4)
    mass = ca.SX.sym("mass")
    reference_attitude = ca.SX.sym("reference_attitude", 4)
    drag = ca.SX.sym("drag", 7)
    arm_x = ca.SX.sym("arm_x", 4)
    arm_y = ca.SX.sym("arm_y", 4)
    kappa = ca.SX.sym("kappa")
    inertia = ca.SX.sym("inertia_diagonal", 3)
    disturbance = ca.SX.sym("disturbance_enu", 3)

    velocity_body = rotate_quat(ca.vertcat(attitude[0], -attitude[1:4]), velocity)
    drag_body = drag[:3] * velocity_body + drag[3:6] * velocity_body**3
    drag_body[2] -= drag[6] * ca.dot(velocity_body[:2], velocity_body[:2])
    force_body = ca.vertcat(0, 0, ca.sum1(thrusts)) - drag_body
    # FLU motor order is front-right, back-left, back-right, front-left.
    moment = ca.vertcat(ca.dot(arm_y, thrusts), -ca.dot(arm_x, thrusts),
                        kappa * ca.dot(ca.DM([-1, -1, 1, 1]), thrusts))
    model.x = ca.vertcat(position, attitude, velocity, bodyrates)
    model.xdot = ca.SX.sym("state_derivative", 13)
    model.u = thrusts
    model.z = ca.SX.sym("algebraic", 0)
    model.p = ca.vertcat(mass, reference_attitude, drag, arm_x, arm_y, kappa, inertia, disturbance)
    model.f_expl_expr = ca.vertcat(
        velocity,
        0.5 * quat_mult(attitude, ca.vertcat(0, bodyrates)),
        rotate_quat(attitude, force_body) / mass + ca.DM([0, 0, -GRAVITY]) + disturbance,
        (moment - ca.cross(bodyrates, inertia * bodyrates)) / inertia,
    )
    model.f_impl_expr = model.xdot - model.f_expl_expr
    state_residual = ca.vertcat(position, quat_error(attitude, reference_attitude), velocity, bodyrates)
    model.cost_y_expr = ca.vertcat(state_residual, model.u)
    model.cost_y_expr_e = state_residual
    return model


def acados_settings(N=HORIZON_STEPS, Tf=HORIZON_SECONDS):
    ocp = AcadosOcp()
    ocp.model = drone_model()
    ocp.dims.N = N
    ocp.parameter_values = DEFAULT_PARAMETERS.copy()

    ocp.constraints.x0 = HOVER_STATE.copy()
    ocp.constraints.idxbx = np.arange(10, 13, dtype=np.int64)
    ocp.constraints.lbx = np.array([-10.0, -10.0, -4.0])
    ocp.constraints.ubx = -ocp.constraints.lbx
    ocp.constraints.idxbx_e = ocp.constraints.idxbx.copy()
    ocp.constraints.lbx_e = ocp.constraints.lbx.copy()
    ocp.constraints.ubx_e = ocp.constraints.ubx.copy()
    ocp.constraints.idxbu = np.arange(4, dtype=np.int64)
    ocp.constraints.lbu = np.zeros(4)
    ocp.constraints.ubu = np.full(4, 8.5)

    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"
    state_weights = np.diag([100.0] * 3 + [1.0] * 6 + [10.0] * 3)
    input_weights = np.diag([1.0, 1.0, 1.0, 1.0])
    ocp.cost.W = scipy.linalg.block_diag(state_weights, input_weights)
    ocp.cost.W_e = state_weights
    ocp.cost.yref = np.r_[np.zeros(12), HOVER_THRUSTS]
    ocp.cost.yref_e = np.zeros(12)

    ocp.solver_options.tf = Tf
    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.hessian_approx = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type = "ERK"
    return AcadosOcpSolver(ocp, json_file="acados_ocp.json"), ocp.model


def check_model(model):
    assert (model.x.size1(), model.u.size1(), model.p.size1()) == (13, 4, 27)
    assert (model.cost_y_expr.size1(), model.cost_y_expr_e.size1()) == (16, 12)
    dynamics = ca.Function("check_dynamics", [model.x, model.u, model.p], [model.f_expl_expr])
    parameters = DEFAULT_PARAMETERS.copy()
    state = HOVER_STATE.copy()
    expected = np.zeros(13)

    def check(thrusts):
        np.testing.assert_allclose(np.array(dynamics(state, thrusts, parameters)).ravel(), expected, atol=1e-12)

    check(HOVER_THRUSTS)
    # Each motor's differential tests all three moment signs and the Newton input units independently.
    for rotor, (roll, pitch, yaw) in enumerate([(-0.1, -0.075, -0.022), (0.1, 0.075, -0.022),
                                                (-0.1, 0.075, 0.022), (0.1, -0.075, 0.022)]):
        thrusts = HOVER_THRUSTS.copy()
        thrusts[rotor] += 1.0
        expected[9] = 1 / parameters[0]
        expected[10:13] = np.array([roll, pitch, yaw]) / parameters[21:24]
        check(thrusts)

    expected.fill(0)
    state[12] = 2.0
    expected[6] = 1.0
    check(HOVER_THRUSTS)
    state[12] = 0
    expected[6] = 0
    pitch = 0.2
    state[3:7] = [np.cos(pitch / 2), 0.0, np.sin(pitch / 2), 0.0]
    parameters[-3:] = [0.4, -0.6, 0.3]
    expected[7:10] = parameters[-3:] + GRAVITY * np.array([np.sin(pitch), 0.0, np.cos(pitch) - 1.0])
    check(HOVER_THRUSTS)

    state[:] = HOVER_STATE
    state[7:10] = [2.0, -1.0, 0.5]
    expected[:3] = state[7:10]
    parameters[5:12] = [0.2, 0.3, 0.4, 0.02, 0.03, 0.04, 0.1]
    expected[7:10] = parameters[-3:] - np.array([0.56, -0.33, -0.295]) / parameters[0]
    check(HOVER_THRUSTS)
    print("Model checks passed: NX=13 NU=4 NP=27 NY=16 NYN=12; hover, rotor moments, tilt, yaw, drag and ENU disturbance.")


def check_solver(solver):
    state = HOVER_STATE
    hover = HOVER_THRUSTS
    for stage in range(HORIZON_STEPS + 1):
        solver.set(stage, "x", state)
        if stage < HORIZON_STEPS:
            solver.set(stage, "u", hover)
    for _ in range(5):
        assert solver.solve() == 0, "Generated solver failed hover validation"
    np.testing.assert_allclose(solver.get(0, "u"), hover, atol=1e-7)
    np.testing.assert_allclose(solver.get(HORIZON_STEPS, "x"), state, atol=1e-7)
    print("Generated solver hover validation passed.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-model-only", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    check_model(drone_model())
    if not args.check_model_only:
        generated_solver, _ = acados_settings()
        if args.self_test:
            check_solver(generated_solver)
