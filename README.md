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

## Package layout

```
cavus_sim/        ROS nodes: auto_drive, screw_drive, path_follow, ptz_controller, insta360_stitcher, odom_tf, gui_follow
launch/           cavus_sim.launch.py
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
