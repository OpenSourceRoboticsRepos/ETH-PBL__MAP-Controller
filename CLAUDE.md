# CLAUDE.md

## What this is
Code for "Model- and Acceleration-based Pursuit Controller for High-Performance Autonomous Racing"
(Becker et al., ICRA 2023). The MAP controller computes a lateral acceleration with L1 guidance
(`a_lat = 2 v^2 / L_d * sin(eta)`) and converts it to a steering angle with a steady-state lookup
table generated from a single-track model (linear or Pacejka tires). A Pure Pursuit baseline and a
modified F1TENTH ROS 1 simulator (single-track dynamics with a linear tire model) are bundled.

## Layout (ROS 1 Noetic catkin packages)
- `map_controller/` - `src/MAP_controller.py`, `src/PP_controller.py` (40 Hz, subscribe
  `/car_state/pose` + `/global_waypoints`, publish `AckermannDriveStamped` on
  `/vesc/high_level/ackermann_cmd_mux/input/nav_1`), `src/time_error_tracker.py` (prints lap time and
  RMS distance to nearest waypoint), `cfg/map_params.yaml` (m_map, q_map, clip, `LU_table`),
  `cfg/pp_params.yaml`, `launch/sim_MAP.launch`, `launch/sim_PP.launch` (simulator + RViz).
- `steering_lookup/` - Python module `steering_lookup.lookup_steer_angle.LookupSteerAngle`
  (bilinear lookup in `cfg/<name>_lookup_table.csv`: `SIM_linear` for the simulator, `NUC4_pacejka`
  for the real car), `src/LUT_Generation/simulate_model.py` to generate a table from `models/<car>/`.
- `f110_msgs/` - `Wpnt`, `WpntArray` (x, y, s, d, psi, kappa, vx_mps, ax_mps2, track bounds).
- `F110_ROS_Simulator/` - package `f1tenth_simulator` (C++ `simulator`, `mux`, `behavior_controller`),
  `params.yaml` (car params, max_speed 7 m/s), `maps/{f,berlin,hangar,porto,overtake_map}` each with
  a map image/yaml and `global_wpnts.bag` (raceline waypoints with velocity profile).

## Build / run (native)
```
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src && git clone <repo>
cd .. && source /opt/ros/noetic/setup.bash && catkin build
roslaunch map_controller sim_MAP.launch [map_name:=berlin] [rviz:=False]
roslaunch map_controller sim_PP.launch
```
The controller topic is the simulator's drive topic, so the car starts driving immediately; no mux
key press is needed.

## Docker (replication)
- `Dockerfile` (FROM `ros:noetic`): apt deps, `catkin build -j3`; entrypoint
  `docker/entrypoint.sh` sets `ROS_MASTER_URI=http://localhost:11572` (`ROS_MASTER_PORT`).
- `docker/demo/` is an extra catkin package `map_demo`:
  - `demo.launch` - headless copy of the upstream launch; bag remapped to `/global_waypoints_raw`;
    `waypoint_scaler.py` scales `vx_mps` (the paper's C_glob speed scale) and republishes
    `/global_waypoints`; `lap_evaluator.py` records per-lap time, RMS/mean/max perpendicular distance
    to the waypoint polyline, detects off-track (error > track half-width) / stall, writes JSON and
    shuts the launch down (`required="true"`).
  - `run_demo.bash` - loops over `SCALES` x `CONTROLLERS`, prints a summary table and
    `[demo] RESULT: PASS|FAIL` (PASS = every controller finishes `LAPS` laps at the lowest scale).
```
docker build -t osrr/eth-pbl__map-controller:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=272 osrr/eth-pbl__map-controller:demo
docker run --rm --cpus=3 -e MAP_NAME=berlin -e SCALES="0.8 1.0" -e LAPS=2 osrr/eth-pbl__map-controller:demo
```
Timing uses wall-clock time (the simulator runs in real time), so a heavily loaded host can affect
results slightly.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/eth-pbl__map-controller:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/eth-pbl__map-controller:demo osrr/eth-pbl__map-controller:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
