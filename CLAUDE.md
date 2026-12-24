# legged-wb-mpc

Whole-body dynamics MPC for quadrupeds (Unitree Go2) on top of aligator 0.19 (ProxDDP). Code of the IROS 2026 paper
"Revisiting Whole-Body NMPC for Legged Robots: Benchmarking Dynamics Formulations for Real-Time Locomotion".
Four formulations of the same problem, chosen by `ocp_variant` in `config/parm.yaml`: `FWD` (ABA), `CFWD` (constrained
forward dynamics, KKT), `ID` (inverse dynamics), `CID` (condensed inverse dynamics).

## Build and run (readme)

- conda environment from `environment.yml`, `unitree_sdk2` in `/opt/unitree_robotics`, MuJoCo 3.3.6 in `simulate/mujoco`.
- `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release` (needed: without a build type the assertions stay on and the
  controller aborts at the start of the MPC mode), `cmake -S simulate -B simulate/build`.
- `./simulate/build/unitree_mujoco` and `./build/wbmpc` (DDS domain 1 on `lo`). Keys: 1 stand up, 4 trot, w/b vx, a/d vy,
  q/e wz, s stop, space exit.

## Architecture

- `src/main.cpp`: 1 kHz loop (estimator, planners, PD command) and an MPC thread with period `mpc_loop_period`.
- `src/mpc/ocp_base.cpp` and `*_wbd_ocp.cpp`: one stage model per contact state; `mpc.cpp`: horizon shift, warm start, one
  solver iteration (`max_iter: 1`). `num_threads` must be at least 2 (parallel Riccati solver).
- `src/mpc/*_function.cpp`, `fwd_dyn_ode.cpp`: dynamics constraints with analytic derivatives.
- `aligator_ext/`: the authors' copy of the ProxDDP solver. `include/pd_control/`: feed-forward torque per formulation.
- `simulate/`: Unitree MuJoCo bridge. `robot/go2/scene.xml` has a step of 8 cm at x = 1.25 m.

## Docker (replication files)

- `docker build -t legged-wb-mpc .`; `docker run --rm --cpus=3 legged-wb-mpc` runs `docker/run_demo.sh`.
- `docker/bench/lockstep.cpp`: the loop of `main.cpp` and the motor law of the bridge on one simulated clock, so a slow
  computer cannot make the robot fall; `replay` mode times the four formulations on the same inputs, interleaved.
- `docker/bench/check_jacobians.cpp`: finite-difference check of the inverse-dynamics constraints.
- `docker/make_cases.py`, `docker/analyze.py`: case lists and verdict. `docker/run_full.sh`: all cases (about 2 h).
- `docker/run_dds.sh <variant> <vx> <s> <threads>`: the readme pipeline with Xvfb and keys through a pseudo-terminal.
