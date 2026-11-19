# cavus_sim – Gazebo Harmonic / ROS 2 Humble simulation of the Cavus sewer robots

Two robots (built from your STEP files) in detailed sewer pipes:

| | wheel robot | screw-drum robot |
|---|---|---|
| pipe | DN400, dry, brick arch + cement invert | DN600, **filled 1/3** (surface at 200 mm = 1/3 of the diameter) with viscous sewage |
| drive | 4 conical wheels, skid steer (`DiffDrive`) | 2 helical drums, thrust forces + visual drum spin, viscous drag |
| sensors | Mid-360 lidar, Insta360 (6 cube cameras stitched), PTZ camera on the Ehle head, LED lights | same |

Pipes: PBR brick (arch) and cement (invert) textures with normal/roughness maps, mortar grooves at every 1.2 m pipe joint,
dead-end walls, ~74 small pieces of garbage (bottles, cans, cups, brick/stone fragments, bags, rags, paper, fat balls, sticks – all ≤ 16 cm),
floating on the sewage or lying on the invert.

## Install / build

```bash
# Ubuntu 22.04, ROS 2 Humble + Gazebo Harmonic (the combination is NOT the Humble default, so use the Harmonic variants)
sudo apt install ros-humble-ros-gzharmonic ros-humble-rviz2 ros-humble-robot-state-publisher python3-numpy \
                 python3-gz-transport13 python3-gz-msgs10          # the last two: thrust of the screw robot
mkdir -p ~/cavus_ws/src && cp -r cavus_sim ~/cavus_ws/src/ && cd ~/cavus_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select cavus_sim --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch cavus_sim cavus_sim.launch.py                    # both robots, Gazebo GUI + RViz, robots drive by themselves
ros2 launch cavus_sim cavus_sim.launch.py world:=screw       # only the screw robot   (world:=wheel for the wheel robot)
ros2 launch cavus_sim cavus_sim.launch.py closed:=true       # solid outer pipe wall instead of the see-into cut-away
ros2 launch cavus_sim cavus_sim.launch.py gui:=false         # no Gazebo GUI (server only, saves GPU), RViz still shows everything
ros2 launch cavus_sim cavus_sim.launch.py autonomous:=false  # you drive (below)
```

Drive and point the camera yourself:
```bash
ros2 topic pub -r 10 /wheel/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.2}}'
ros2 topic pub -r 10 /screw/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.1}}'
ros2 topic pub -r 5  /wheel/ptz/cmd geometry_msgs/msg/Vector3 '{x: 1.0, y: 0.3, z: 4.0}'    # pan [rad], tilt [rad], zoom 1..8
```
`ptz_sweep:=true` (default): the PTZ rolls slowly and continuously in ONE direction (0.25 rad/s ≈ 25 s per turn, clockwise seen from behind; parameter `spin_rate` of `ptz_controller`), lens ~32° off the forward axis (looks down the pipe, not at the wall), 100° field of view, no zoom, until the first `ptz/cmd` arrives.

## Topics (`<ns>` = `wheel` or `screw`)

| topic | type | |
|---|---|---|
| `/<ns>/lidar/points` | PointCloud2 | Mid-360 approximation, frame `<ns>/lidar_link`, 10 Hz, 720×32 rays, −7…+52° |
| `/<ns>/insta360/equirect` | Image | stitched 360° image (1024×512, `insta_width:=` to change) |
| `/<ns>/insta/{front,back,left,right,up,down}` | Image | the six 90° cube-face cameras behind it |
| `/<ns>/ptz/image_raw`, `/<ns>/ptz/image_zoom` | Image | PTZ camera, raw and digitally zoomed (shown in RViz) |
| `/<ns>/ptz/cmd`, `/<ns>/ptz/state` | Vector3 | pan, tilt, zoom command / state |
| `/<ns>/cmd_vel` | Twist | drive command |
| `/<ns>/odom`, TF `world → <ns>/base_link` | Odometry | ground truth pose from Gazebo |
| `/<ns>/joint_states`, `/<ns>/robot_description` | | for RViz RobotModel |

RViz (`rviz/cavus_*.rviz`) shows both robot models, both lidar clouds, both PTZ images and both 360° images.

## How the model was built from your STEP files
* `Cavus_assembly_wheel.STEP` / `Cavus_assembly_Screw.STEP` contain surface shells without colours: the shells were classified
  (tyre, hub, drum core, flights, hull, lidar, Insta360, …), split into links (base, 4 wheels / 2 drums, `ptz_rot`, `ptz_head`),
  coloured and exported as COLLADA (`models/*/meshes`). Origins and sensor positions are in `tools/*_layout.json`.
* Frames: x forward, y left, z up (STEP file: X fwd, Y up, Z right). Link origin = wheel centres / drum axis.
* Ehle PTZ: `ptz_roll_joint` (about x, continuous) + `ptz_swivel_joint` (about z, ±90°), lens along the head's +x axis.
  `ptz_controller` converts pan/tilt to these two joint angles.
* Everything under `models/*/model.sdf`, `worlds/*.sdf`, `urdf/*.urdf`, `rviz/*.rviz` is **generated**; edit the parameters at the top of
  `tools/generate_models.py` / `tools/generate_worlds.py` / `tools/generate_rviz.py` and re-run them
  (`python3 tools/generate_models.py && python3 tools/generate_worlds.py && python3 tools/generate_rviz.py`).
  `tools/make_assets.py` + `shells.py` + `make_world_assets.py` are the mesh/texture pipeline (need the STEP files / OCP, kept for reference).

## Physics of the screw robot – read this
* Sewage: graded `Buoyancy` plugin, ρ = 1100 kg/m³ below the surface z = −0.1 m (pipe axis = 0), air above; `Hydrodynamics` adds heavy linear drag
  (xU = −12 N·s/m, yV = −20, zW = −35, rotational −0.8…−1). Change in `tools/generate_models.py` (`CFG["screw"]["drag"]`).
* Buoyancy is computed from the collision shapes: drum cylinders r = 62 mm × 356 mm (+ the hull box if it ever dips in). Both drums fully submerged would displace
  8.6 L = 9.5 kg vs. robot mass 8.05 kg, so the robot **floats on its drums** (85 % submerged, hull and sensors ~2 cm above the surface, metacentric height ≈ +3 cm).
  The mass is kept low: heavy drums/motors plus a visible 1.2 kg ballast keel (bar between the drums, part of `m_base`) pull the centre of gravity down to ~1.5 cm above the drum axis, so it is stable; it is tuned in `CFG["screw"]` of `tools/generate_models.py`.
* The robot is held parallel to the pipe by `screw_drive` (heading torque, `align_yaw`, `kp_align`) when no turn is commanded.
* Thrust: no flight/water interaction is simulated. `screw_drive` applies forces to both drum links (`ApplyLinkWrench`) from `cmd_vel`
  (feed-forward on the drag + velocity feedback, differential for turning) and spins the drums with the matching speed/direction
  (left/right helices are opposite-handed, pitch 0.24 m/rev measured from the mesh).

## Known limitations (be honest with the client)
* Written without access to Gazebo/ROS in the authoring sandbox: all files are syntax/URI/maths-checked, but **the first real launch may need small fixes**
  (SDF warnings, plugin parameter names, GUI layout).
* Mid-360 is a plain 360° × 32-layer ray fan; the real Livox non-repetitive scan pattern and noise model are not simulated.
* Insta360 = 6 rectilinear cameras stitched to equirect (no fisheye optics/stitching seams of the real camera). The camera is mounted low at the
  rear: the robot's own body is visible in part of the image; on the screw robot it sits at the water line.
* PTZ zoom is digital (crop); optical zoom/focus are not modelled. The lens axis is the head +x axis (from the STEP geometry).
* Water is a transparent surface mesh; cameras and lidar see through it as through a thin glass layer (no refraction, turbidity or splashes).
* DART physics with mesh pipe collision: expect ~real-time with both robots on a mid-range GPU (6+1 cameras and a lidar per robot).
  Use `gui:=false`, smaller `INSTA_FACE` / `PTZ_RES` in `tools/generate_models.py`, or run `world:=wheel` / `world:=screw` if slow.

## GUI camera
`follow:=wheel|screw|auto|none` – a chase camera (`gui_follow` node, Gazebo service `/gui/move_to/pose`) stays `follow_offset:="-1.0 0 0.35"` (|x| behind, z above) the robot and looks at it.

## Troubleshooting: `TypeError: Descriptors cannot be created directly`
The apt `gz.msgs10` python files need protobuf <= 3.20; a newer pip protobuf in `~/.local` breaks them. The launch file works around it
(`PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python` for `screw_drive` and `gui_follow`). For your own scripts either export that variable or
`pip3 install --user "protobuf==3.20.3"`.

## Checked in real Gazebo (gz-sim 8.10, headless, no ROS)
The physics of both robots was run in an actual gz-sim 8.10 server (`gz sim -s -r`), not only on paper. This found and fixed a real bug:
Gazebo's graded Buoyancy plugin only supports `<box>`/`<sphere>` collisions (`[Buoyancy.cc:616] Only <box> and <sphere> collisions are supported`),
so the cylinder drums had **no buoyancy** and the screw robot sank to the pipe floor. Each drum now has a volume-equivalent, non-colliding box on the base link
(`buoy_drum_left/right`). The remaining `Buoyancy.cc:616` warning at start-up is expected (Gazebo skips the cylinder contact shapes).

Results (screw robot, `sewer_screw.sdf`):
* floats with the drum axis at z = -0.155 (5.5 cm under the surface, ~7 cm above the pipe floor); roll 0.00 deg, pitch -0.07 deg at rest, stable for minutes
* 1.5 N forward wrench at the base link gives 0.126 m/s terminal speed (matches the 12 N s/m drag) with pitch and yaw unchanged
* pitch is passively stable: nose-up kicks recover within seconds, nose-down kicks of 24 deg recover at about 0.5 deg/s (weak passive righting),
  `screw_drive` level torque handles this actively
* wheel robot: drives straight at 0.037 m/s for cmd 0.05 m/s (slip), level; `sewer_both.sdf` loads without errors

Not checked: anything needing ROS (bridges, RViz, `screw_drive`, `gui_follow`, PTZ controller) and any rendering (cameras, lidar, GUI).
Helper scripts used for this are `tools/gz_pose.py`, `tools/gz_set_pitch.py`, `tools/gz_parse_odom.py` (they call the `gz` CLI).
`tools/float_sim.py` is an older hand-written numpy model that counted the cylinders as buoyant, so it does **not** match Gazebo; ignore it.

## Wheel robot: swing-arm suspension (concept)

Each wheel hangs on a swing arm (90.5 mm, pivots at x = +/-30 mm on a central drive housing per side). A polyurethane torsion bushing is spring and damper.
Wheelbase 241 mm, track 214 mm, width 250 mm unchanged. Added mass about 0.5 kg (estimate). Seals, bearings, belt sizing, bump stops are NOT designed.

Sim parameters (`CFG["wheel"]["susp"]` in tools/generate_models.py): wheel rate 4000 N/m, zeta 0.8, stops +0.28 / -0.16 rad, arm mass 0.25 kg.
Tyre collision is a stack of 6 coaxial cylinders (the cone mesh gives noisy ODE contact on light sprung wheels).

Gazebo (gz-sim 8.10, headless), 26 mm ridge in DN400, 0.15 m/s, heading hold:
- full-width ridge: roll 4.6 -> 1.5 deg, pitch 6.2 -> 5.7, body rise 13.5 -> 14.2 mm (rigid -> sprung)
- one-sided ridge: roll 8.6 -> 4.0 deg, pitch 6.2 -> 3.0, body rise 13.4 -> 7.3 mm

Regenerate:
- `python3 tools/make_suspension_assets.py` (needs wheel.pkl from the STEP) then `/usr/bin/python3 tools/generate_models.py`
- rigid version: `CAVUS_RIGID=1 python3 tools/generate_models.py`
- renders: `tools/render_suspension.py <dir>` then `tools/make_design_sheet.py <dir>`
Not tested: ROS nodes, RViz, cameras/lidar rendering.

## Realistic sewer world (German / UK style) - one robot, one world per launch

```
ros2 launch cavus_sim cavus_sim.launch.py                         # wheel robot, DN400 clay sewer (default)
ros2 launch cavus_sim cavus_sim.launch.py robot:=screw            # screw robot, same route as DN600 with standing sewage
ros2 launch cavus_sim cavus_sim.launch.py world:=realistic_uk     # UK look: brick arch + cement invert instead of glazed clay
ros2 launch cavus_sim cavus_sim.launch.py world:=pipes            # the old straight 30 m pipe (still one robot: robot:=wheel|screw)
```
(`world:=both|wheel|screw` still start the old straight-pipe worlds.)  `wheel_speed` default is now 0.15 m/s (the route is 59 m).

Route (generated by `tools/make_realistic_world.py`, centre line in `worlds/paths/realistic_<robot>.json`):
* 59 m, 5 manholes (DN1000 chambers with benching/channel, step irons, cover, a dim light each), pipes 1.25 m with socket-joint grooves
* straight runs, 25 deg long-radius curve (R 8 m), 40 deg bend through a manhole channel (R 1 m), S-curve (R 7 m)
* smooth sags and humps (vertical profile, max slope 2.9 deg for the wheel world; 0.7 deg for the screw world because its water level is flat)
* hurdles: 12 mm offset joint, displaced joint (12 mm side / 5 mm down), open joint, 4 % ovalised pipe, two sediment mounds (3 and 4.5 cm for DN400),
  protruding lateral connection (DN100, 3 cm into the pipe), root intrusion (visual only), debris on the invert, rubble pile
* wheel: dry with a 12 mm trickle (visual).  screw: DN600, sewage level fixed at z = -0.1 (graded buoyancy has one global level), so the pipe profile
  only varies by +/-4 cm there; floating litter is visual only (real floaters get pushed aside)
* `closed:=true` (solid outer wall) is not available for the realistic worlds: they are cut-away (single sided walls) so you can look into them from above

Checked in real gz-sim 8.10 (headless, no ROS), same closed-loop path following as `auto_drive` / `screw_drive`:
* wheel robot 0.25 m/s: whole route forward (s 3 -> 56.6 m), reversed back to s = 11 m, no stuck / flip; lateral error < 1.3 cm on straights, < 5 cm in the
  tightest bends; peak roll 10 deg in the 40 deg manhole bend (19 deg before the curvature feed-forward was added), 8 deg at the offset joint / mound
* screw robot 0.2 m/s: whole route forward and back to s = 47 m, roll/pitch < 5 deg, lateral error up to 9 cm in the manhole bend (open chamber), 12 cm at the end manhole
* found and fixed: Gazebo's ApplyLinkWrench applies a message for ONE physics step, so `screw_drive` delivered only ~10 % of the commanded thrust.
  It now scales the amplitude by (time between messages) / `step_dt` (default 0.002 s = world step). Re-check this once on your machine (cmd_vel 0.1 -> about 0.1 m/s).
* not checked: ROS nodes themselves, RViz, cameras/lidar, GUI rendering, textures (previews in the repo docs are flat colour)

Regenerate: `/usr/bin/python3 tools/make_realistic_world.py [wheel|screw]` (needs numpy, trimesh, opencv; textures `clay_*` are generated once if missing).
Layout plot: `tools/plot_realistic_layout.py out.png wheel`; previews: `tools/render_realistic.py <dir> wheel` (needs three.js + playwright as for the suspension renders).
