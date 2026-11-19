# cavus_sim

Gazebo Harmonic + ROS 2 Humble simulation of the **Cavus** sewer / culvert inspection robots in a realistic German / UK style sewer network.
One robot and one world per launch.

<p align="center">
  <img src="docs/gazebo_sim.png" width="80%" alt="Cavus in the Gazebo sewer world"><br>
  <img src="docs/gazebo_sim.gif" width="80%" alt="Cavus driving through the sewer">
</p>

| | wheel robot | screw-drum robot |
|---|---|---|
| pipe | DN400 clay sewer, dry with a thin trickle | DN600, sewage filled to about one third of the diameter |
| drive | 4 conical wheels, skid steer, swing-arm suspension (torsion bushing spring + damper) | 2 helical drums, thrust applied as forces, viscous drag |
| sensors | Mid-360 lidar, Insta360 (6 cube cameras stitched to equirect), PTZ camera on the Ehle head, LED lights | same |

## The realistic sewer world

A 59 m route with 5 manholes. The centre line is stored in `worlds/paths/realistic_<robot>.json` and the robots follow it automatically.

* pipe sections of 1.25 m with socket-joint grooves, manholes (DN1000 chamber, benching and channel, step irons, cover, light)
* a 25° long-radius curve, a 40° bend through a manhole channel, an S-curve
* smooth sags and humps in the vertical profile (wheel world up to 2.9° slope)
* small hurdles: offset joint (12 mm), displaced joint, open joint, ovalised pipe, sediment mounds, protruding side connection, root intrusion, debris on the invert, rubble pile
* `world:=realistic` = glazed clay pipe, `world:=realistic_uk` = brick arch with cement invert

## Status

Developed and run on Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic.

| | status |
|---|---|
| Build (`colcon build`), C++ extension, benchmark | works on the development PC |
| Gazebo + RViz: both robots, realistic sewer world, route following | works |
| Localization (IMU + odometry + depth): ideal vs estimated path in RViz, error topics | works |
| 360° (Insta360) and PTZ camera images | works |
| FAST-LIO2 mapping (config + lidar adapter included) | integration in progress |
| CUDA stitching kernel | optional, not benchmarked |

## Install and build

```bash
# Ubuntu 22.04, ROS 2 Humble + Gazebo Harmonic
sudo apt install ros-humble-ros-gzharmonic ros-humble-rviz2 ros-humble-robot-state-publisher python3-numpy \
                 python3-gz-transport13 python3-gz-msgs10
cd ~/<your_ws>
source /opt/ros/humble/setup.bash
colcon build --packages-select cavus_sim --symlink-install
source install/setup.bash
```
What it does: installs ROS 2 + Gazebo Harmonic bindings and RViz (the two `python3-gz-*` packages are needed to apply the thrust of the screw robot), then builds the package and loads it into your shell.
Run the `source install/setup.bash` line in every new terminal.

## Run

```bash
ros2 launch cavus_sim cavus_sim.launch.py                        # wheel robot, clay sewer (default)
ros2 launch cavus_sim cavus_sim.launch.py robot:=screw           # screw robot in the same route (DN600, sewage)
ros2 launch cavus_sim cavus_sim.launch.py world:=realistic_uk    # UK look: brick arch + cement invert
ros2 launch cavus_sim cavus_sim.launch.py world:=pipes           # simple straight pipe
```
Each command starts Gazebo, RViz, the sensor bridges and the drive nodes for **one** robot. The robot drives the route up and down by itself. Stop with `Ctrl+C` before starting another launch.

### Launch arguments

| argument | default | meaning |
|---|---|---|
| `robot` | `wheel` | `wheel` or `screw` |
| `world` | `realistic` | `realistic`, `realistic_uk`, `pipes` (straight pipe); `both`, `wheel`, `screw` give the older two-robot / single-pipe worlds |
| `autonomous` | `true` | robot drives the route by itself; `false` = you drive with `cmd_vel` |
| `wheel_speed` | `0.15` | autonomous speed of the wheel robot [m/s] (screw robot: 0.12) |
| `gui` | `true` | `false` = Gazebo server only (no window, saves GPU) |
| `rviz` | `true` | `false` = do not start RViz |
| `follow` | `auto` | Gazebo chase camera: `auto`, `wheel`, `screw`, `none` |
| `follow_offset` | `"-1.0 0 0.35"` | chase camera position: metres behind / above the robot |
| `ptz_sweep` | `true` | PTZ camera scans by itself until it receives a command |
| `ptz_spin_rate` | `0.25` | PTZ roll speed [rad/s], negative = other direction |
| `insta_width` | `1024` | width of the stitched 360° image [px] |
| `gpu` | `false` | `true` = render Gazebo on the NVIDIA GPU (hybrid laptops) |
| `closed` | `false` | solid outer wall (only for the straight `pipes` / old worlds) |

Example without windows: `ros2 launch cavus_sim cavus_sim.launch.py robot:=screw world:=realistic_uk gui:=false rviz:=false`

### Drive the robot yourself

Start with `autonomous:=false`, then in a second terminal (after sourcing the workspace):
```bash
ros2 topic pub -r 10 /wheel/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"                     # forward 0.15 m/s
ros2 topic pub -r 10 /wheel/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.2}}"  # forward and turn left
ros2 topic pub -r 10 /wheel/cmd_vel geometry_msgs/msg/Twist "{}"                                      # stop
ros2 topic pub -r 10 /screw/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"                      # screw robot
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/wheel/cmd_vel            # keyboard
```
`-r 10` repeats the message at 10 Hz. The screw robot stops 0.5 s after the last message.

### Point the PTZ camera
```bash
ros2 topic pub -r 5 /wheel/ptz/cmd geometry_msgs/msg/Vector3 "{x: 1.0, y: 0.3, z: 4.0}"   # pan [rad], tilt [rad], zoom 1..8
```
Without a command the PTZ rolls slowly around the forward axis (`ptz_sweep`).

### Look at the data
```bash
ros2 topic list                                   # all topics
ros2 topic echo /wheel/odom --once                # ground-truth pose
ros2 topic hz /wheel/lidar/points                 # lidar rate
ros2 run rqt_image_view rqt_image_view            # pick a camera image
```

## Topics (`<ns>` = `wheel` or `screw`)

| topic | type | |
|---|---|---|
| `/<ns>/cmd_vel` | Twist | drive command |
| `/<ns>/odom`, TF `world -> <ns>/base_link` | Odometry | ground-truth pose from Gazebo |
| `/<ns>/lidar/points` | PointCloud2 | Mid-360 approximation, 10 Hz, 720 x 32 rays, -7 to +52 deg |
| `/<ns>/insta360/equirect` | Image | stitched 360° image (1024 x 512) |
| `/<ns>/insta/{front,back,left,right,up,down}` | Image | the six 90° cube-face cameras |
| `/<ns>/ptz/image_raw`, `/<ns>/ptz/image_zoom` | Image | PTZ camera, raw and digitally zoomed |
| `/<ns>/ptz/cmd`, `/<ns>/ptz/state` | Vector3 | pan, tilt, zoom command / state |
| `/<ns>/joint_states`, `/<ns>/robot_description` | | for the RViz robot model |
| `/<ns>/imu` | Imu | 6-axis IMU, 200 Hz, frame `<ns>/lidar_link` |
| `/<ns>/wheel_twist`, `/<ns>/pressure`, `/<ns>/loc/odom`, `/<ns>/loc/error` | | localization (see below) |

## Localization and mapping (no GPS)

Sensors added to both robots: a 6-axis IMU (200 Hz, MEMS-grade noise, at the lidar position) and a simulated pressure sensor (screw robot).
Start the simulation as usual, then in a second terminal start the localization with the **same** `robot` / `world` arguments:

```bash
ros2 launch cavus_sim localization.launch.py                    # wheel robot
ros2 launch cavus_sim localization.launch.py robot:=screw       # screw robot (adds the pressure sensor)
ros2 launch cavus_sim localization.launch.py fastlio:=true      # additionally start FAST-LIO2 (see below)
```

| node | in | out | what it does |
|---|---|---|---|
| `drive_odom` | `joint_states` | `wheel_twist` | wheel (skid steer) or drum (helix lead) odometry: speed and yaw rate |
| `depth_sensor` (screw) | `odom` (ground truth) | `pressure` | hydrostatic pressure p = p_atm + rho g depth with noise, drift and a reference offset |
| `pipe_localizer` | `imu`, `wheel_twist`, `pressure` | `loc/odom` | EKF [x y z yaw v gyro-bias]: yaw from the gyro, speed from the odometer, z from the depth sensor, roll/pitch from gyro + accelerometer |
| `loc_eval` | `odom`, `loc/odom` | `loc/error` | sim only: horizontal / z / yaw error against ground truth, logged every 10 s |
| `lidar_adapter` | `lidar/points` | `lidar/points_fastlio` | drops empty returns, adds `ring` and `time` fields (Velodyne layout) for FAST-LIO2 |

Usage notes
* Keep the robot **standing still for about 10 s** after it is lowered in: the EKF estimates the gyro bias there (`autonomous:=false`, then start driving). The wheel yaw rate is not accurate enough to do it while driving (slip).
* `init_pose` is the place where the robot was lowered in (read from the world file by the launch file).
* The wheel odometer reads about 30 % too much in the DN400 pipe (conical tyres roll on a smaller radius than the nominal one); `speed_scale` (0.77) calibrates it. Re-calibrate on a known distance (e.g. manhole to manhole) for the real robot: `speed_scale:=<true distance / odometer distance>`.
* Pressure gives the depth below the water surface. To turn it into the robot height the surface height must be known (`surface_z`); in the sim the sewage level is flat, in a real sewer it follows the pipe gradient, so there it measures the water level (depth) rather than an absolute height.
* Offline check without ROS: `tools/gz_record_sensors.py` records a run of a headless gz-sim, `tools/replay_localization.py` replays it through `cavus_sim/loc_core.py` and prints the error against ground truth.

Accuracy of the localization, measured by replaying IMU and joint-state recordings of the Gazebo simulation through `loc_core.py` against the simulator's ground truth:

| robot | run | odometer | horizontal error at end | z error (mean / max) |
|---|---|---|---|---|
| wheel | 47 m, 420 s, 10 s standing start | +30 % uncalibrated, 0 % with `speed_scale` 0.77 | 1.2 m with the calibrated odometer (13.8 m uncalibrated) | 18 / 36 cm (no depth sensor, dry pipe) |
| screw | 57 m, 300 s, 10 s standing start | +2 % | 0.9 m | 2 / 4 cm with depth, 40 / 94 cm without |

The remaining horizontal error is mostly heading drift (0.7 - 2.3 deg at the end): this is where lidar mapping (FAST-LIO2) has to take over.

### Python + C++ + CUDA (one package)

Everything is Python (rclpy) except two small C++ pieces (plus an optional CUDA kernel) that were measured to matter. Benchmark on the development PC (HP ZBook 15 G6, Python 3.10, `python3 tools/bench_fast.py`; the C++ output is identical to the Python code):

| part | Python | C++ (`cavus_sim._fast`) | speed-up |
|---|---|---|---|
| 360 stitching, 4096 px wide (real Insta360 class) | 367 ms / frame | 8.7 ms | 42x |
| 360 stitching, 2048 px | 92 ms | 5.7 ms | 16x |
| 360 stitching, 1024 px (default) | 22 ms | 6.1 ms | 3.7x |
| 360 stitching, lookup table build (4096 px) | 2.5 s | 67 ms | 37x |
| EKF predict (one IMU sample, 200 Hz) | 20.9 us | 0.61 us | 34x |

* `src/cpp/_fast.cpp` + `src/cpp/ekf_core.hpp`: pybind11 extension, built automatically by `colcon build` (needs `sudo apt install python3-pybind11`; without it the package still builds and runs in pure Python). The nodes use it automatically (`pipe_localizer` logs "EKF: C++", the stitcher logs its backend; `use_cpp:=false` / `backend:=numpy` force Python).
* `src/cuda/remap.cu`: optional CUDA gather kernel for the 360 stitching: `sudo apt install nvidia-cuda-toolkit && tools/build_cuda.sh`, then rebuild the package; `backend:=auto` picks it up. Optional: the C++ version already stitches 4096 px in under 10 ms, so the GPU kernel is only worth it for larger images (CUDA toolkit not installed on the development PC, not benchmarked yet).
* Offline EKF check without ROS: `g++ -O2 -std=c++17 -Isrc/cpp src/cpp/replay_test.cpp -o replay_test && ./replay_test events.csv` (events from `tools/export_replay_csv.py`; same result as Python to 4 decimals).

### Gazebo on the GPU

Gazebo's physics (DART) runs on the CPU only, CUDA does not apply there. The sensors (cameras, GPU lidar) and the GUI are rendered with OpenGL (ogre2) and are fast when they run on the NVIDIA GPU. On a hybrid-graphics laptop (Intel + NVIDIA) Gazebo may run on the Intel GPU; force the NVIDIA one:
```bash
ros2 launch cavus_sim cavus_sim.launch.py gpu:=true          # sets __NV_PRIME_RENDER_OFFLOAD=1, __GLX_VENDOR_LIBRARY_NAME=nvidia
nvidia-smi                                                   # while running: gz sim / ruby should be listed
```
If the simulation is slow: `gui:=false` (no window), smaller `INSTA_FACE` / `PTZ_RES` in `tools/generate_models.py`, or lower `insta_width`.

### Compare with the ideal x, y, z

`loc_eval` publishes the ground truth (ideal) next to the estimate:

| topic | content |
|---|---|
| `/<ns>/loc/path_truth`, `/<ns>/loc/path_est` | nav_msgs/Path in frame `world`: **green = ideal, red = estimated**, both shown in RViz (`rviz/cavus_*.rviz`) |
| `/<ns>/loc/truth_xyz`, `/<ns>/loc/est_xyz` | Vector3 x y z, ideal and estimated |
| `/<ns>/loc/error` | horizontal error [m], z error [m], yaw error [rad] |

```bash
ros2 run rqt_plot rqt_plot /wheel/loc/truth_xyz/x /wheel/loc/est_xyz/x      # same for y and z; or use PlotJuggler
ros2 run cavus_sim loc_eval --ros-args -r __ns:=/wheel -p use_sim_time:=true -p csv:=/tmp/loc_wheel.csv   # (instead of the launch file's loc_eval) also writes a csv
python3 tools/plot_loc_csv.py /tmp/loc_wheel.csv                              # x, y, z vs time, top view, errors, yaw
```
![ideal vs estimated](docs/loc_wheel_example.png)

(Example: wheel robot, 420 s run replayed offline from Gazebo recordings.)

### C++ nodes
`cavus_sim_cpp` (separate package, next to `cavus_sim`) has C++ versions of the localizer and the lidar adapter: `ros2 launch cavus_sim localization.launch.py cpp:=true`. Its EKF core was checked against the Python one on the recorded Gazebo runs (identical final state).

### FAST-LIO2 (mapping)
```bash
cd ~/<your_ws>/src && git clone https://github.com/Ericsii/FAST_LIO_ROS2.git --recursive      # needs ros-humble-pcl-ros, libeigen3-dev
cd .. && colcon build --packages-select fast_lio --symlink-install && source install/setup.bash
ros2 launch cavus_sim localization.launch.py fastlio:=true
```
Settings are in `config/fast_lio_<robot>.yaml` (Velodyne layout, lidar-IMU extrinsic = identity, 5 cm voxels). A long, smooth pipe is a degenerate case for lidar odometry (nothing constrains the motion along the axis), so FAST-LIO2 alone can slide along the pipe; the wheel odometry and depth from the localizer above are the reference for that direction.

## Package layout

```
cavus_sim/        ROS nodes (Python): auto_drive, screw_drive, path_follow, ptz_controller, insta360_stitcher, odom_tf, gui_follow,
                  drive_odom, pipe_localizer, loc_core, depth_sensor, loc_eval, lidar_adapter (localization)
src/cpp/          C++ extension cavus_sim._fast (EKF, 360 stitching) + replay_test
src/cuda/         optional CUDA stitching kernel
launch/           cavus_sim.launch.py, localization.launch.py
config/           FAST-LIO2 parameters
models/           cavus_wheel, cavus_screw (robots), cavus_pipes (pipe and chamber meshes, textures)
worlds/           SDF worlds, worlds/paths/ = route centre lines
rviz/ urdf/       generated RViz configs and URDFs
tools/            generators and test scripts (below)
```

## Robots

**Wheel robot.** Four wheels on swing arms (90.5 mm). A polyurethane torsion bushing acts as spring and damper (wheel rate 4000 N/m, damping ratio 0.8). Wheelbase 241 mm, track 214 mm, width 250 mm.
On a one-sided 26 mm ridge the suspension cuts roll from 8.6° to 4.0° (rigid vs. sprung). Parameters: `CFG["wheel"]["susp"]` in `tools/generate_models.py`; rigid version with `CAVUS_RIGID=1`.

**Screw robot.** Sewage is simulated with the graded Buoyancy plugin (1100 kg/m³ below z = -0.1 m) and linear drag. The robot floats on its two drums. Gazebo has no screw-thrust model, so `screw_drive` applies the thrust as a force on the base link (feed-forward on the drag plus velocity feedback) and spins the drums to match. The robot is held parallel to the pipe centre line by a heading torque.
Parameters: `CFG["screw"]` in `tools/generate_models.py`.

**Path following.** `auto_drive` (wheel) uses a Stanley-style controller with curvature feed-forward along the stored centre line; `screw_drive` uses the same path for heading and lateral alignment.

## Regenerate worlds and models

Models, worlds, URDFs and RViz files are generated; edit the parameters at the top of the tool and re-run, then rebuild with colcon.

```bash
/usr/bin/python3 tools/make_realistic_world.py wheel screw   # realistic worlds, pipe meshes, route files
/usr/bin/python3 tools/generate_models.py                    # robot models (CAVUS_RIGID=1 for the wheel robot without suspension)
python3 tools/generate_worlds.py && python3 tools/generate_rviz.py
python3 tools/plot_realistic_layout.py layout.png wheel      # plan view + longitudinal profile of the route
```
Python needs numpy, trimesh and opencv for the world generator. `make_assets.py`, `shells.py`, `make_world_assets.py` and `make_suspension_assets.py` are the mesh / texture pipeline from the STEP files.

## Sensors

* Mid-360: 360° x 32-layer ray fan (not the non-repetitive Livox pattern).
* Insta360: six rectilinear cameras stitched to an equirectangular image.
* PTZ: Ehle head with `ptz_roll_joint` + `ptz_swivel_joint`; zoom is a digital crop.
* Water is a transparent surface mesh.

## Frames

x forward, y left, z up. Link origin = wheel centres / drum axis.
