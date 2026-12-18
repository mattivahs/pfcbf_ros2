---
venue: ICRA
year: 2024
repo: mattivahs__pfcbf_ros2
url: https://github.com/mattivahs/pfcbf_ros2
commit: 3cf0b2d
paper: Risk-aware Control for Robots with Non-Gaussian Belief Spaces
languages: C++
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/pfcbf_demo_sim.py
base_image: ros:humble-ros-base
gpu_required: "no"
data: synthetic
demo: pfcbf_node filters a goal-seeking reference velocity for a simulated single-integrator robot with a bimodal particle-cloud belief around a circular avoid region defined by two clicked points
run_command: docker build -t osrr/mattivahs__pfcbf_ros2:demo . && docker run --rm -e ROS_DOMAIN_ID=93 osrr/mattivahs__pfcbf_ros2:demo
result: partial
result_detail: "Closed loop 30 s: 918 OSQP solves, robot stays outside the region (min clearance +0.70 m, max lateral detour 1.05 m) and reaches the goal; unfiltered reference would enter it (-0.25 m); RESULT: PASS. README's TurtleBot3/Nav2 example and paper experiments not run"
fixes: OSQP v0.6.3 and osqp-eigen v0.8.1 built from source (CMakeLists hard-codes /home/matti paths, ignored by CMake); demo node started directly instead of via ros2 run so SIGTERM stops it
image_size: 794 MB
build_minutes: 2
work_minutes: 30
date: "2026-12-18"
---

## Summary

`pfcbf_ros2` is a ROS 2 safety filter that turns a reference velocity into a risk-aware
velocity using a CVaR bound of a (reciprocal stochastic) control barrier function evaluated
over a particle-filter belief, solved as a QP with OSQP. The package has no Dockerfile, no
test and no bundled example beyond the README's interactive TurtleBot3 + Nav2 + RViz workflow.
I added a ROS 2 Humble image and a headless closed-loop demo with a synthetic non-Gaussian
(bimodal) particle cloud. The node builds unchanged, solves the QP at 30 Hz, and keeps the
simulated robot outside the avoid region while still reaching the goal behind it; the
unfiltered reference would cross the region. Logged as `partial` because the README's Gazebo
example and the paper's experiments (simulation and hardware) were not reproduced, and the
demo scenario is ours, not the authors'.

## Repository

- 3 C++ sources (`pfcbf_node.cpp`, `pfcbf.cpp`, `helper_functions.cpp`), ament_cmake package
  `pfcbf`, config example `config/pfcbf_params.yaml` (not loaded by the node).
- Dependencies: Eigen3, OsqpEigen (README), nav2_msgs, tf2_geometry_msgs, visualization_msgs,
  std_srvs. `CMakeLists.txt` sets `OsqpEigen_DIR=/home/matti/lib/cmake/OsqpEigen/` and an
  install RPATH `/home/matti/lib/`.
- Node interface: subscribes `/particle_cloud` (BEST_EFFORT), `/cmd_vel_ref`, `/clicked_point`;
  publishes `/cmd_vel`, `/circle_marker`; service `/reset_safeset`. Hard-coded model
  choices: single integrator (`use_SI=true`), reciprocal stochastic CBF, no input bounds.
- No neural networks, no GPU code.

## Steps

1. Read README, CMakeLists, sources. The README needs OsqpEigen; the code uses the
   osqp-eigen 0.x API (`solver.data()->setHessianMatrix`, `OsqpEigen::ErrorExitFlag`), so I
   picked OSQP v0.6.3 + osqp-eigen v0.8.1 (both built from source into `/usr/local`).
2. `Dockerfile` on `ros:humble-ros-base` with `ros-humble-nav2-msgs`, tf2_geometry_msgs,
   visualization_msgs, std_srvs, Eigen. Build limited to 3 jobs (`MAKEFLAGS=-j3`,
   `cmake --build -j3`, `colcon build --parallel-workers 3`, `docker build --cpu-quota=300000`);
   every run used `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=93`.
   The hard-coded `OsqpEigen_DIR` points to a missing directory; CMake ignores it and finds
   the `/usr/local` install, so no upstream file had to change. First build: about 2 minutes,
   only `-Wunused-parameter` warnings.
3. Wrote `docker/pfcbf_demo_sim.py` (rclpy): single-integrator robot at 50 Hz moved by the
   node's `/cmd_vel`; particle cloud of 100 particles at 10 Hz, 70 % N(true pose, 3 cm) and
   30 % in a second mode shifted 12 cm towards -y (non-Gaussian belief); reference = P-control
   to the goal (2.2, 0.05), capped at 0.2 m/s, straight through the avoid circle centre
   (1.0, 0.0), radius 0.3 m, sent as two clicked points like in the README's RViz workflow.
   PASS needs: cmd_vel received, true robot never inside the circle, robot gets past the
   circle, and the unfiltered reference (integrated offline) would enter it.
4. First run: PASS, but the container did not exit: `kill -INT` on a background `ros2 run`
   from a non-interactive bash is ignored (SIGINT is SIG_IGN for async jobs). Fixed by starting
   the node binary directly and sending SIGTERM. Second run exits cleanly in 32 s.
5. Inspected the trajectory: the filter acts from the start (B = 1/h is large far from the
   region), the robot detours laterally up to 1.05 m (the QP cost weights x-deviation 300:1, so
   the correction goes mostly into y), keeps at least 0.70 m clearance, and converges to the
   goal.

## Result

```
[demo] avoid region: centre (1.0, 0.0), radius 0.3 m (sent as two clicked points); start (0.0, 0.05), goal (2.2, 0.05)
[demo] filtered /cmd_vel messages received: 915 (465 differ from the reference)
[demo] pfcbf closed loop: min clearance to region +0.701 m at t=0.1s, final pose (2.200, 0.050), distance to goal 0.000 m
[demo] max lateral deviation from the straight reference path: 1.049 m
[demo] unfiltered reference: min clearance -0.250 m, final pose (2.200, 0.050)
[demo] trajectory: /tmp/pfcbf_demo.FfBJYo/trajectory.csv
[demo] checks: cmd_vel received=True, stayed outside region=True, reference alone enters region=True, got past region=True
[demo] RESULT: PASS
[demo] pfcbf_node: 918 QP solves logged
[demo] pfcbf_node: Inititalized Solver!
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/mattivahs__pfcbf_ros2.git
cd mattivahs__pfcbf_ros2
docker build -t osrr/mattivahs__pfcbf_ros2:demo .
docker run --rm -e ROS_DOMAIN_ID=93 osrr/mattivahs__pfcbf_ros2:demo
# keep outputs: docker run --rm -v "$PWD/out:/out" -e DEMO_OUT=/out --user "$(id -u)" ... 
# run length: -e DEMO_DURATION=40
```

## Limitations / notes

- `partial`: the README's TurtleBot3 Gazebo + Nav2 example (interactive, RViz clicks) and the
  paper's simulation/hardware experiments were not run; no paper numbers are compared. The
  demo is a synthetic scenario that only checks the filter's closed-loop behaviour.
- CPU only; no GPU needed. The host GPU was unavailable during this run anyway.
- The node seeds its RNG from `std::random_device` (particle propagation noise), so runs are
  not bit-identical; two runs gave the same summary numbers.
- Observations on the code (not changed): `config/pfcbf_params.yaml` is not loaded and its
  first lines lack the `:` after `PFCBFNode`/`ros__parameters`; the declared parameter
  `r_robot` default (0.35) differs from the value actually used (0.1) until it is set
  dynamically; the main loop prints `defined safeset: ...` at 30 Hz to stdout.

## Reviewer note (2026-12-18)

No run log was saved, so I re-ran the demo myself (CPU only, --cpus=3, ROS_DOMAIN_ID=93). It reported min clearance +0.701 m, max lateral deviation 1.049 m and distance to goal 0.000 m. The unfiltered reference reaches -0.250 m. The node logged 918 QP solves, and the run ended in `RESULT: PASS`.

Confirmed in the source:
- `config/pfcbf_params.yaml` lines 1-2 (`PFCBFNode` / `  ros__parameters`) lack colons.
- `pfcbf_node.cpp:71` declares `r_robot` as 0.35, but `:85` sets `params->r_robot = 0.1`. Only the parameter callback (`:287-288`) changes it.
- Only untracked files were added to the repo.

The result stays partial: the scenario is our own synthetic one, the README's TurtleBot3/Nav2 example was not run, and no paper numbers were compared.
