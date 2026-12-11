# Single-rotor-thrust MPC generator

The solver predicts rigid-body motion over 20 intervals of 50 ms.

- The 13 states are ENU position, body-to-world quaternion (wxyz), ENU velocity and FLU body rates.
- The four controls are rotor thrusts in newtons, ordered front-right, back-left, back-right and front-left.
- Each rotor contributes a body moment through its arm and signed yaw reaction. The Euler equation uses the diagonal body inertia.
- The world acceleration combines rotor thrust, body-frame aerodynamic drag, gravity and an additive external ENU acceleration estimate in m/s².
- The 27 online parameters comprise mass, reference quaternion, seven drag coefficients, four arm X and four arm Y coordinates, yaw moment per newton, three inertias and three disturbance components.
- The stage cost tracks position, three-component attitude error, velocity, body rates and rotor thrusts (16 residuals). The terminal cost tracks the 12 state residuals.
- Per-rotor thrust limits apply at all control stages, and body-rate limits apply at predicted states 1 through 20. The initial state is fixed to the measurement.

The runtime wrapper supplies vehicle parameters from the selected profile. The controller derives collective thrust from the first four forces and sends the next predicted body rates to the Betaflight rate loop. Rotor speed dynamics and the Betaflight inner-loop response are outside this predictor.

`drone_model.py` is the source of truth. Do not edit the generated C files manually.
`acados_build_copy.sh` generates and compiles in a temporary directory, checks model equations and solver hover,
and only then copies C/header files into the repository. It does not delete the existing solver before generation.
The copy step strips generated trailing whitespace reproducibly; it never copies object files or shared libraries.
Runtime flight startup does not execute this generator or create parameter files.

## Reproduce

The generated sources were validated with Python 3.10, the versions in `requirements.txt`, and:

- Repository acados commit `78cb9a72975ce2b5616c35936c9ac504a3ed7e5a`.
- Official acados Tera renderer `0.0.34`, Linux x86_64.
- Renderer SHA-256: `390063f34a8e13620564b4a136012270168e1421dd7920a747048749e1d99718`.

Start in the repository root. The acados libraries must already be built by the normal project build.
The following installs generator dependencies in `/tmp`; it does not modify system Python packages:

```bash
python3 -m pip install --target /tmp/agi_rate_mpc_python --no-deps \
  -r agilib/externals/acados_code_generator/requirements.txt
curl --fail --location \
  https://github.com/acados/tera_renderer/releases/download/v0.0.34/t_renderer-v0.0.34-linux \
  --output /tmp/agi_rate_mpc_t_renderer
chmod u+x /tmp/agi_rate_mpc_t_renderer
PYTHONPATH=/tmp/agi_rate_mpc_python \
TERA_PATH=/tmp/agi_rate_mpc_t_renderer \
  bash agilib/externals/acados_code_generator/acados_build_copy.sh
```

For the actual generation run, SciPy 1.8.0 was already available in the local Python installation;
CasADi 3.6.7, NumPy 1.24.4 and future-fstrings 1.2.0 were installed under `/tmp`.
The old acados checkout emits a warning because its declared supported CasADi versions end at 3.5.5.
The warning remains visible. With 3.6.7, generated C compilation, equation checks and solver hover checks passed;
this does not claim support for arbitrary acados/CasADi version combinations.

An existing virtual environment can instead be selected with `GENERATOR_PYTHON=/path/to/venv/bin/python`.
`ACADOS_SOURCE_DIR` and `TERA_PATH` may point to matching existing tools. For other architectures, use the matching renderer.
Rebuild all consumers after regeneration because generated dimensions and interfaces are compile-time constants.

To check symbolic dimensions and physical equations without generating or compiling C:

```bash
PYTHONPATH=/tmp/agi_rate_mpc_python:agilib/externals/acados-src/interfaces/acados_template \
  python3 agilib/externals/acados_code_generator/drone_model.py --check-model-only
```

The model checks cover hover force units, all four single-rotor moment signs, yaw quaternion kinematics, tilted thrust, aerodynamic drag and ENU disturbance injection.
The staging solver check verifies five successful hover solves and the full-horizon steady state.
Controller/reference/bounds/quaternion-regression tests belong to `agilib/tests/controller/controller_mpc_test.cpp`.
Software checks do not establish CM5 timing, flight-controller tracking bandwidth, or flight readiness.
