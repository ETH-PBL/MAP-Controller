---
venue: ICRA
year: 2023
repo: ETH-PBL__MAP-Controller
url: https://github.com/ETH-PBL/MAP-Controller
commit: 5cce331
paper: Model- and Acceleration-based Pursuit Controller for High-Performance Autonomous Racing
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/demo/{demo.launch,run_demo.bash,waypoint_scaler.py,lap_evaluator.py,package.xml,CMakeLists.txt}
base_image: ros:noetic
gpu_required: "no"
data: bundled (F1TENTH maps + global_wpnts.bag raceline waypoints)
demo: headless F1TENTH sim on map "f", MAP (SIM_linear LUT) vs Pure Pursuit at speed scales 0.6/0.8/1.0/1.2, 3 laps each, lap time + lateral error table
run_command: docker build -t osrr/eth-pbl__map-controller:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=272 osrr/eth-pbl__map-controller:demo
result: success
result_detail: "map f, 3 laps each: mean lat. error MAP vs PP 0.027/0.025 m (x0.6), 0.064/0.078 m (x0.8), 0.130/0.169 m (x1.0); MAP 0.13-0.28 s faster per lap; at x1.2 MAP completes (0.211 m) while PP crashes; RESULT: PASS (7/8)"
fixes: none needed for build; added headless launch (no RViz), waypoint speed scaler, lap evaluator with off-track/stall detection, master on port 11572
image_size: 3.26 GB
build_minutes: 2
work_minutes: 25
date: "2026-12-06"
---

## Summary
The ROS 1 Noetic workspace (f110_msgs, steering_lookup, map_controller, F1TENTH simulator) builds
without changes in `ros:noetic`. A headless benchmark runs the bundled simulator with the MAP
controller (linear-tire lookup table `SIM_linear`, matching the simulator's linear tire model) and
the Pure Pursuit baseline at four speed scales of the bundled raceline on map `f`. It reproduces the
paper's qualitative findings: MAP has lower lateral error and faster laps once speeds get high, and
Pure Pursuit fails at the highest speed while MAP still completes. The paper's quantitative tables
come from the real 1:10 car (Pacejka LUT, different track, 100% = 8.5 m/s), so the numbers cannot be
compared directly.

## Repository
- `map_controller/src/MAP_controller.py`: L1 guidance -> lateral acceleration -> steering from LUT
  (`steering_lookup`); `PP_controller.py`: Pure Pursuit; `time_error_tracker.py`: lap time + RMS
  error printer. Launch files `sim_MAP.launch` / `sim_PP.launch` (with RViz).
- `F110_ROS_Simulator`: F1TENTH simulator (single-track dynamics with linear tires, max_speed 7 m/s),
  maps f, berlin, hangar, porto, overtake_map, each with `global_wpnts.bag`.
- `steering_lookup`: LUT lookup and LUT generation script (`SIM_linear`, `NUC4_pacejka` tables).

## Steps
1. Read README and launch files. The controller publishes straight to the simulator's drive topic,
   so no mux/keyboard activation is needed. RViz is enabled by default in upstream launch files.
2. Wrote `Dockerfile` (ros:noetic + catkin-tools, scipy, tf2_geometry_msgs, ackermann_msgs,
   map_server, joy, interactive_markers, xacro, robot_state_publisher, cv_bridge...), `catkin build -j3`.
   It built at the first attempt (6 packages, only warnings). `map_controller/CMakeLists.txt` lacks
   `catkin_package()`, but the scripts are still found via the source space.
3. Added the catkin package `map_demo` in `docker/demo/`:
   - `demo.launch`: headless copy of the upstream launch; the waypoint bag is remapped to
     `/global_waypoints_raw` and `waypoint_scaler.py` multiplies `vx_mps` by `scale` (the paper's
     C_glob) and republishes `/global_waypoints`.
   - `lap_evaluator.py`: per-lap time and RMS/mean/max perpendicular distance to the waypoint
     polyline (the upstream tracker uses the distance to the nearest waypoint; its output is shown
     too). Ends the run with off-track (error > track half-width), stall (no progress for 5 s) or
     timeout, writes JSON, and shuts roslaunch down.
   - `run_demo.bash`: loops over scales x controllers, prints a summary and the result line.
     The ROS master runs on port 11572.
4. Test run (scale 1.0, 2 laps), then the full default sweep. Container CPU use was about 12%
   (`docker stats`), well below 3 cores.

## Result
Host load at start 12.31, at end 14.36 (uptime, 1-min). Timing uses wall-clock time (the simulator runs in real time).
```
[INFO] [scaler] 770 waypoints, scale 1.00 -> vx min 3.85 max 11.39 m/s
...
[eval] PP scale=1.2 map=f STALLED at waypoint 323
[demo] Summary (means over completed laps; lateral error = distance to waypoint polyline)
scale  ctrl  status     laps     lap[s]    rms[m]   mean[m]    max[m]
0.6    MAP   ok            3     19.850     0.036     0.027     0.105
0.6    PP    ok            3     19.933     0.034     0.025     0.099
0.8    MAP   ok            3     15.403     0.083     0.064     0.200
0.8    PP    ok            3     15.530     0.092     0.078     0.250
1.0    MAP   ok            3     13.240     0.158     0.130     0.346
1.0    PP    ok            3     13.517     0.202     0.169     0.515
1.2    MAP   ok            3     12.700     0.261     0.211     0.523
1.2    PP    stalled       0
[demo] scale 0.6: MAP vs PP mean lateral error 0.027 vs 0.025 m (+8.1%), lap time 19.850 vs 19.933 s
[demo] scale 0.8: MAP vs PP mean lateral error 0.064 vs 0.078 m (-17.5%), lap time 15.403 vs 15.530 s
[demo] scale 1.0: MAP vs PP mean lateral error 0.130 vs 0.169 m (-23.1%), lap time 13.240 vs 13.517 s
[demo] RESULT: PASS (7/8 runs completed 3 laps)
```
Upstream tracker at scale 1.0: MAP "Lap 1: Lap duration: 13.225, Lateral error: 0.186", PP
"Lap 1: Lap duration: 13.450, Lateral error: 0.212".

Comparison with the paper (Table I, real car, nominal MAP with the Pacejka LUT): at C_glob 0.7,
PP 8.74 s / 0.115 m mean / 0.33 m max, MAP-Pacejka 8.29 s / 0.048 / 0.18, MAP-linear 8.10 s / 0.074 / 0.20.
At 0.8, PP crashed after one lap and MAP-linear crashed after two, while MAP-Pacejka finished (7.39 s / 0.055 / 0.23).
The real-car speed sweep reports MAP with lower error at all speeds, about 2x better at 82.5%, and on average 0.227 s faster.
In simulation we see the same trend: at low speed (x0.6) both are equal (PP is even slightly better). As speed
rises, MAP is 17-23% better in mean error, 20-33% better in max error, 0.13-0.28 s faster per lap, and
PP fails first (x1.2). The paper's four-fold improvement is not reached, because the simulator uses the
same linear tire model as the `SIM_linear` LUT and has no real tire saturation.

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ETH-PBL__MAP-Controller.git
cd ETH-PBL__MAP-Controller
docker build --progress=plain -t osrr/eth-pbl__map-controller:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=272 osrr/eth-pbl__map-controller:demo
# variants
docker run --rm --cpus=3 -e MAP_NAME=berlin -e SCALES="0.8 1.0" -e LAPS=2 osrr/eth-pbl__map-controller:demo
```
The full sweep takes about 8 minutes.

## Limitations / notes
- Simulation only. The simulator caps speed at 7 m/s (`params.yaml` max_speed), but the raceline peaks at
  11.4 m/s at x1.0, so the higher scales are partly saturated on straights. The scales are relative to
  the bundled bag, not to the paper's 8.5 m/s reference.
- The Pacejka LUT (`NUC4_pacejka`) is meant for the real car. The simulator has linear tires, so the
  paper's main real-car comparison (Pacejka MAP vs PP) cannot be reproduced. LUT generation
  (`simulate_model.py`) was not run.
- "stalled" for PP at x1.2 means the car stopped making progress (it hit the wall at waypoint 323).
  The simulator does not report crashes on its own.
- Only map `f` was run in the default sweep; the other maps are available through `MAP_NAME`.
- Results come from single runs (3 laps each), so small differences (for example at x0.6) are within run-to-run noise.
