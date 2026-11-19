#!/usr/bin/env python3
"""Generate the SDF models (Gazebo Harmonic) and URDFs (RViz / robot_state_publisher) of both Cavus robots.

Run from anywhere:  python3 tools/generate_models.py
Inputs : tools/{wheel,screw}_layout.json  (link origins / sensor positions measured from the STEP files)
         models/cavus_*/meshes/*.dae       (visual meshes written by make_assets.py)
Outputs: models/cavus_wheel/{model.sdf,model.config,meshes/wheel_cone_*.obj}
         models/cavus_screw/{model.sdf,model.config}
         urdf/cavus_wheel.urdf, urdf/cavus_screw.urdf

All numbers that matter for the physics are in the CONFIG block below - edit and re-run.
"""
import json
import math
import os

import numpy as np
import trimesh

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# ----------------------------------------------------------------------------- CONFIG
CFG = dict(
    wheel=dict(ns="wheel", model="cavus_wheel",
               m_base=12.0, m_wheel=0.6, m_rot=0.10, m_head=0.15,
               base_com=(-0.03, 0.0, 0.065), wheel_sep_eff=0.30,
               # swing-arm suspension (set enabled=False, or env CAVUS_RIGID=1, for the old rigid gearboxes)
               susp=dict(enabled=True, m_arm=0.25,        # one swing arm with belt + pulleys + PU bushing [kg]
                         k_wheel=4000.0,                  # spring rate at the wheel [N/m]
                         zeta=0.8,                        # damping ratio of the PU bushing / belt-case friction
                         lim_up=0.28, lim_dn=0.16)),      # bump / droop stops [rad] around the loaded ride position
    screw=dict(ns="screw", model="cavus_screw",
               m_base=4.00, m_drum=2.40, m_rot=0.10, m_head=0.15,
               # CoM trimmed in REAL gz-sim 8.10 (headless): pitch -0.07 deg, roll 0.00 at rest, ~0.58 deg per mm of x shift
               base_com=(-0.0160, 0.0, -0.010),
               drum_col_r=0.062,                 # drum outer radius incl. flights = displacing radius [m]
               pitch=0.24,                       # screw lead [m / rev]  (measured from the drum mesh)
               rho_sewage=1100.0,
               # linear / angular viscous drag of the whole vehicle in sewage [N s/m], [N m s/rad]
               drag=dict(xU=-12.0, yV=-20.0, zW=-35.0, kP=-6.0, mQ=-10.0, nR=-4.0)),
)
LIDAR_RANGE = (0.1, 40.0)
LIDAR_SAMPLES = (720, 32)                       # horizontal x vertical rays of the Mid-360 approximation
INSTA_FACE = 256                                # px of each of the 6 cube-face cameras
INSTA_HZ = 10
PTZ_RES = (640, 360)
PTZ_HZ = 15
PTZ_HFOV = 1.75                                 # rad at zoom 1.0 (~100 deg, wide so the pipe wall is visible)
PTZ_SWIVEL_LIM = math.radians(90)


# ----------------------------------------------------------------------------- helpers
def f(v):
    return " ".join(f"{x:.6g}" for x in v)


def box_inertia(m, sx, sy, sz):
    return (m / 12 * (sy * sy + sz * sz), m / 12 * (sx * sx + sz * sz), m / 12 * (sx * sx + sy * sy))


def cyl_inertia(m, r, L, axis):
    ia = 0.5 * m * r * r
    it = m / 12 * (3 * r * r + L * L)
    d = {"x": (ia, it, it), "y": (it, ia, it), "z": (it, it, ia)}
    return d[axis]


def inertial(m, com, I, indent="      "):
    ixx, iyy, izz = [max(x, 2e-5) for x in I]
    return (f"{indent}<inertial>\n{indent}  <pose>{f(com)} 0 0 0</pose>\n{indent}  <mass>{m:.5g}</mass>\n"
            f"{indent}  <inertia><ixx>{ixx:.6g}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.6g}</iyy><iyz>0</iyz><izz>{izz:.6g}</izz></inertia>\n"
            f"{indent}</inertial>\n")


def visual(name, mesh, indent="      "):
    # no <material> tag: the colours are baked into the DAE (phong), gz uses them as they are
    return (f"{indent}<visual name=\"{name}\">\n{indent}  <geometry><mesh><uri>model://{mesh}</uri></mesh></geometry>\n"
            f"{indent}</visual>\n")


def write_obj_vn(path, V, F):
    """OBJ with per-vertex normals (the dartsim/ODE mesh loader drops meshes that have none)"""
    m = trimesh.Trimesh(np.asarray(V, float), np.asarray(F), process=False)
    N = m.vertex_normals
    with open(path, "w") as fh:
        for v in m.vertices:
            fh.write("v %.6f %.6f %.6f\n" % tuple(v))
        for n in N:
            fh.write("vn %.5f %.5f %.5f\n" % tuple(n))
        for a, b, c in m.faces + 1:
            fh.write(f"f {a}//{a} {b}//{b} {c}//{c}\n")


def frustum_obj(path, r_big, r_small, length, big_at_negative_y):
    """convex cone frustum, axis = y, centred on the origin (wheel collision)"""
    n = 32
    ang = np.linspace(0, 2 * math.pi, n, endpoint=False)
    y0, y1 = -length / 2, length / 2
    r0, r1 = (r_big, r_small) if big_at_negative_y else (r_small, r_big)
    V = [(r0 * math.cos(a), y0, r0 * math.sin(a)) for a in ang] + [(r1 * math.cos(a), y1, r1 * math.sin(a)) for a in ang]
    V += [(0, y0, 0), (0, y1, 0)]
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [(i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j)]
    write_obj_vn(path, V, F)


# ----------------------------------------------------------------------------- sensors (shared)
# 6-axis IMU at the lidar position (so the lidar-IMU extrinsic for FAST-LIO is identity). Noise: MEMS-grade (e.g. BMI088 / ICM-42688 class)
IMU_HZ = 200
IMU_GYRO_STD, IMU_GYRO_BIAS = 0.002, 0.0005       # rad/s noise per sample, constant turn-on bias (1 sigma)
IMU_ACC_STD, IMU_ACC_BIAS = 0.03, 0.02            # m/s^2


def sensors_sdf(ns, L, cfg_ptz_link="ptz_head"):
    """sensors that live on the base link: Mid-360 approximation + 6 cube cameras for the Insta360"""
    lx, ly, lz = L["lidar"]
    ix, iy, iz = L["insta"]
    h, v = LIDAR_SAMPLES
    s = f"""      <sensor name="lidar" type="gpu_lidar">
        <pose>{f((lx, ly, lz))} 0 0 0</pose>
        <topic>/{ns}/lidar</topic>
        <gz_frame_id>{ns}/lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal><samples>{h}</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
            <vertical><samples>{v}</samples><resolution>1</resolution><min_angle>-0.1222</min_angle><max_angle>0.9076</max_angle></vertical>
          </scan>
          <range><min>{LIDAR_RANGE[0]}</min><max>{LIDAR_RANGE[1]}</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
        </lidar>
      </sensor>
"""
    s += f"""      <sensor name="imu" type="imu">
        <pose>{f((lx, ly, lz))} 0 0 0</pose>
        <topic>/{ns}/imu</topic>
        <gz_frame_id>{ns}/lidar_link</gz_frame_id>
        <update_rate>{IMU_HZ}</update_rate>
        <always_on>true</always_on>
        <imu>
          <angular_velocity>
{"".join(f'            <{a}><noise type="gaussian"><mean>0</mean><stddev>{IMU_GYRO_STD}</stddev><bias_mean>{IMU_GYRO_BIAS}</bias_mean><bias_stddev>{IMU_GYRO_BIAS}</bias_stddev></noise></{a}>' + chr(10) for a in "xyz")}          </angular_velocity>
          <linear_acceleration>
{"".join(f'            <{a}><noise type="gaussian"><mean>0</mean><stddev>{IMU_ACC_STD}</stddev><bias_mean>{IMU_ACC_BIAS}</bias_mean><bias_stddev>{IMU_ACC_BIAS}</bias_stddev></noise></{a}>' + chr(10) for a in "xyz")}          </linear_acceleration>
        </imu>
      </sensor>
"""
    faces = {"front": (0, 0), "back": (0, math.pi), "left": (0, math.pi / 2), "right": (0, -math.pi / 2),
             "up": (-math.pi / 2, 0), "down": (math.pi / 2, 0)}          # (pitch, yaw)
    for nm, (pitch, yaw) in faces.items():
        s += f"""      <sensor name="insta_{nm}" type="camera">
        <pose>{f((ix, iy, iz))} 0 {pitch:.6f} {yaw:.6f}</pose>
        <topic>/{ns}/insta/{nm}</topic>
        <gz_frame_id>{ns}/insta_link</gz_frame_id>
        <update_rate>{INSTA_HZ}</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>1.5708</horizontal_fov>
          <image><width>{INSTA_FACE}</width><height>{INSTA_FACE}</height><format>R8G8B8</format></image>
          <clip><near>0.02</near><far>30</far></clip>
        </camera>
      </sensor>
"""
    return s


def led_lights(ns, y=0.07, x=0.20, z=0.10):
    out = ""
    for nm, yy in (("led_l", y), ("led_r", -y)):
        out += f"""      <light type="spot" name="{nm}">
        <pose>{f((x, yy, z))} 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <diffuse>0.7 0.68 0.62 1</diffuse><specular>0.1 0.1 0.1 1</specular>
        <attenuation><range>12</range><constant>0.8</constant><linear>0.3</linear><quadratic>0.05</quadratic></attenuation>
        <direction>1 0 0</direction>
        <spot><inner_angle>0.5</inner_angle><outer_angle>1.1</outer_angle><falloff>1.0</falloff></spot>
      </light>
"""
    return out


def ptz_sdf(ns, L, cfg):
    """ptz_rot + ptz_head links, the two joints and the camera"""
    o_rot = np.array(L["links"]["ptz_rot"]["origin"])
    o_head = np.array(L["links"]["ptz_head"]["origin"])
    mod = cfg["model"]
    rel = o_head - o_rot
    s = f"""    <link name="ptz_rot">
      <pose>{f(o_rot)} 0 0 0</pose>
{inertial(cfg["m_rot"], (0.05, 0, 0), box_inertia(cfg["m_rot"], 0.1, 0.09, 0.07))}{visual("v", mod + "/meshes/ptz_rot.dae")}    </link>
    <link name="ptz_head">
      <pose>{f(o_head)} 0 0 0</pose>
{inertial(cfg["m_head"], (0.0, 0, 0), box_inertia(cfg["m_head"], 0.06, 0.06, 0.05))}{visual("v", mod + "/meshes/ptz_head.dae")}      <sensor name="ptz_camera" type="camera">
        <pose>0.034 0 0 0 0 0</pose>
        <topic>/{ns}/ptz/image_raw</topic>
        <gz_frame_id>{ns}/ptz_camera_link</gz_frame_id>
        <update_rate>{PTZ_HZ}</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>{PTZ_HFOV}</horizontal_fov>
          <image><width>{PTZ_RES[0]}</width><height>{PTZ_RES[1]}</height><format>R8G8B8</format></image>
          <clip><near>0.03</near><far>40</far></clip>
        </camera>
      </sensor>
      <light type="spot" name="ptz_led">
        <pose>0.036 0 0 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <diffuse>0.55 0.55 0.52 1</diffuse><specular>0.1 0.1 0.1 1</specular>
        <attenuation><range>15</range><constant>1.0</constant><linear>0.3</linear><quadratic>0.05</quadratic></attenuation>
        <direction>1 0 0</direction>
        <spot><inner_angle>0.6</inner_angle><outer_angle>1.4</outer_angle><falloff>0.5</falloff></spot>
      </light>
    </link>
    <joint name="ptz_roll_joint" type="revolute">
      <parent>base</parent><child>ptz_rot</child>
      <axis><xyz>1 0 0</xyz><limit><effort>5</effort><velocity>6</velocity></limit><dynamics><damping>0.02</damping></dynamics></axis>
    </joint>
    <joint name="ptz_swivel_joint" type="revolute">
      <parent>ptz_rot</parent><child>ptz_head</child>
      <axis><xyz>0 0 1</xyz><limit><lower>{-PTZ_SWIVEL_LIM:.5f}</lower><upper>{PTZ_SWIVEL_LIM:.5f}</upper><effort>5</effort><velocity>6</velocity></limit><dynamics><damping>0.02</damping></dynamics></axis>
    </joint>
"""
    return s, rel


def ptz_plugins(ns):
    out = ""
    for j, t in (("ptz_roll_joint", "roll_cmd"), ("ptz_swivel_joint", "swivel_cmd")):
        out += f"""    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>{j}</joint_name>
      <topic>/{ns}/ptz/{t}</topic>
      <p_gain>0.6</p_gain><i_gain>0.02</i_gain><d_gain>0.03</d_gain>
      <i_max>1</i_max><i_min>-1</i_min><cmd_max>5</cmd_max><cmd_min>-5</cmd_min>
    </plugin>
"""
    return out


def common_plugins(ns, base):
    return f"""    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/{ns}/joint_states</topic>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{ns}/base_link</robot_base_frame>
      <odom_topic>/{ns}/odom</odom_topic>
      <tf_topic>/{ns}/odom_gz_tf</tf_topic>
      <odom_publish_frequency>30</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>
"""


# ----------------------------------------------------------------------------- WHEEL robot
def tyre_collision(mod, side, R, W, r_small, kind, n=6):
    """Tyre contact shape. 'mesh' = conical trimesh (ODE trimesh-vs-trimesh contact is noisy: a light suspended wheel chatters on it),
    'stack' = n thin coaxial cylinders of decreasing radius (a stepped cone), which ODE handles robustly against the pipe mesh."""
    surf = ('<surface><friction><ode><mu>1.1</mu><mu2>0.45</mu2><fdir1>1 0 0</fdir1></ode></friction>'
            '<contact><ode><kp>200000</kp><kd>200</kd></ode></contact></surface>')
    if kind == "mesh":
        return (f'      <collision name="tyre">\n        <geometry><mesh><uri>model://{mod}/meshes/wheel_cone_{side}.obj</uri></mesh></geometry>\n        {surf}\n      </collision>\n')
    out, w = "", W / n
    for i in range(n):
        tpos = (i + 0.5) / n                                   # 0 .. 1 along local +y
        # left wheel (y>0): big radius at local -y (inner side); right wheel: big radius at local +y
        r = R - (R - r_small) * (tpos if side == "l" else 1.0 - tpos)
        y = -W / 2 + tpos * W
        out += (f'      <collision name="tyre{i}">\n        <pose>0 {y:.5f} 0 1.570796 0 0</pose>\n'
                f'        <geometry><cylinder><radius>{r:.5f}</radius><length>{w:.5f}</length></cylinder></geometry>\n        {surf}\n      </collision>\n')
    return out


def susp_params(cfg, L_susp, L=None):
    """Spring / damper of the swing arms from the corner loads (front and rear differ because the CoM is not centred)."""
    sp = cfg["susp"]; la = L_susp["la"]
    M = cfg["m_base"] + 4 * cfg["m_wheel"] + 4 * sp["m_arm"] + cfg["m_rot"] + cfg["m_head"]
    xr = xh = 0.10
    if L is not None:
        xr, xh = L["links"]["ptz_rot"]["origin"][0], L["links"]["ptz_head"]["origin"][0]
    x_com = (cfg["m_base"] * cfg["base_com"][0] + cfg["m_rot"] * xr + cfg["m_head"] * xh) / M        # wheels and arms are symmetric
    xw = L_susp["arms"]["arm_fl"]["wheel_rel"][0] + L_susp["arms"]["arm_fl"]["origin"][0]             # wheel x (front)
    fr_front = (xw + x_com) / (2 * xw)                                                                # share of the weight on the front axle
    N_f, N_r = M * 9.81 * fr_front / 2.0, M * 9.81 * (1 - fr_front) / 2.0                             # load per front / rear wheel
    kw = sp["k_wheel"]
    k_t = kw * la * la                                     # torsional rate at the pivot [N m/rad]
    c_w = 2.0 * sp["zeta"] * math.sqrt(kw * M / 4.0)       # damping at the wheel [N s/m]
    ref = lambda N: -math.asin(min(0.99, (N / kw) / la))   # spring rest angle: wheel hangs this far below the loaded position
    return dict(k_t=k_t, c_t=c_w * la * la, ref_f=ref(N_f), ref_r=ref(N_r), la=la, lim_up=sp["lim_up"], lim_dn=sp["lim_dn"],
                sag_f=N_f / kw, sag_r=N_r / kw, M=M, N_f=N_f, N_r=N_r, c_w=c_w, x_com=x_com)


def build_wheel():
    cfg = CFG["wheel"]
    use_susp = cfg["susp"]["enabled"] and not os.environ.get("CAVUS_RIGID")
    L0 = json.load(open(os.path.join(PKG, "tools", "wheel_layout.json")))
    Ls = json.load(open(os.path.join(PKG, "tools", "wheel_susp.json"))) if use_susp else None
    sp = susp_params(cfg, Ls, L0) if use_susp else None
    ns, mod = cfg["ns"], cfg["model"]
    L = json.load(open(os.path.join(PKG, "tools", "wheel_layout.json")))
    R, W = L["wheel_radius"], L["wheel_width"]
    mdir = os.path.join(PKG, "models", mod)
    # tapered wheel collision (big radius on the inner side = matches the invert curvature)
    r_small = 0.0458
    frustum_obj(os.path.join(mdir, "meshes", "wheel_cone_l.obj"), R, r_small, W, big_at_negative_y=True)   # left wheels sit at +y, outer = +y
    frustum_obj(os.path.join(mdir, "meshes", "wheel_cone_r.obj"), R, r_small, W, big_at_negative_y=False)
    sole = L["sole_box"]
    sc = [(a + b) / 2 for a, b in zip(*sole)]
    ss = [b - a for a, b in zip(*sole)]
    base_I = box_inertia(cfg["m_base"], 0.44, 0.25, 0.2)

    s = f"""<?xml version="1.0" ?>
<!-- GENERATED by tools/generate_models.py - do not edit by hand -->
<sdf version="1.9">
  <model name="{mod}">
    <self_collide>false</self_collide>
    <link name="base">
{inertial(cfg["m_base"], cfg["base_com"], base_I)}{visual("v", mod + ("/meshes/base_susp.dae" if use_susp else "/meshes/base.dae"))}      <collision name="sole">
        <pose>{f(sc)} 0 0 0</pose>
        <geometry><box><size>{f(ss)}</size></box></geometry>
        <surface><friction><ode><mu>0.3</mu><mu2>0.3</mu2></ode></friction></surface>
      </collision>
{sensors_sdf(ns, L)}{led_lights(ns, x=L["body_bbox"][1][0] - 0.01)}    </link>
"""
    if use_susp:
        for an, a in Ls["arms"].items():
            fb = 1 if an[4] == "f" else -1
            ax = "0 -1 0" if fb > 0 else "0 1 0"            # positive angle = wheel moves UP for front and rear arms
            Ia = box_inertia(cfg["susp"]["m_arm"], 0.14, 0.028, 0.052)
            s += f"""    <link name="{an}">
      <pose>{f(a["origin"])} 0 0 0</pose>
{inertial(cfg["susp"]["m_arm"], (fb * 0.045, (1 if an[5] == "l" else -1) * Ls["y_arm"], 0), Ia)}{visual("v", mod + f"/meshes/{an}.dae")}    </link>
    <joint name="{an}_joint" type="revolute">
      <parent>base</parent><child>{an}</child>
      <axis><xyz>{ax}</xyz><limit><lower>{-sp["lim_dn"]:.4f}</lower><upper>{sp["lim_up"]:.4f}</upper></limit>
        <dynamics><damping>{sp["c_t"]:.4f}</damping><spring_reference>{(sp["ref_f"] if fb > 0 else sp["ref_r"]):.5f}</spring_reference><spring_stiffness>{sp["k_t"]:.3f}</spring_stiffness></dynamics></axis>
    </joint>
"""
    for nm, d in L["links"].items():
        if not nm.startswith("wheel_"):
            continue
        side = d["joint"][1]                     # 'l' / 'r'
        I = cyl_inertia(cfg["m_wheel"], R, W, "y")
        s += f"""    <link name="{nm}">
      <pose>{f(d["origin"])} 0 0 0</pose>
{inertial(cfg["m_wheel"], (0, 0, 0), I)}{visual("v", mod + f"/meshes/{nm}.dae")}{tyre_collision(mod, side, R, W, r_small, cfg.get("tyre_collision", "stack"))}    </link>
    <joint name="{nm}_joint" type="revolute">
      <parent>{("arm_" + nm[6:]) if use_susp else "base"}</parent><child>{nm}</child>
      <axis><xyz>0 1 0</xyz><dynamics><damping>0.02</damping></dynamics></axis>
    </joint>
"""
    ptz, _ = ptz_sdf(ns, L, cfg)
    s += ptz
    s += common_plugins(ns, "base")
    s += ptz_plugins(ns)
    s += f"""    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>wheel_fl_joint</left_joint><left_joint>wheel_rl_joint</left_joint>
      <right_joint>wheel_fr_joint</right_joint><right_joint>wheel_rr_joint</right_joint>
      <wheel_separation>{cfg["wheel_sep_eff"]}</wheel_separation>
      <wheel_radius>{R * 0.97:.5f}</wheel_radius>
      <topic>/{ns}/cmd_vel</topic>
      <odom_topic>/{ns}/diffdrive_odom</odom_topic>
      <tf_topic>/{ns}/diffdrive_tf</tf_topic>
      <frame_id>{ns}/odom</frame_id><child_frame_id>{ns}/base_link</child_frame_id>
      <odom_publish_frequency>10</odom_publish_frequency>
      <max_linear_velocity>1.0</max_linear_velocity><min_linear_velocity>-1.0</min_linear_velocity>
      <max_angular_velocity>2.0</max_angular_velocity><min_angular_velocity>-2.0</min_angular_velocity>
      <max_linear_acceleration>0.5</max_linear_acceleration><min_linear_acceleration>-0.5</min_linear_acceleration>
    </plugin>
  </model>
</sdf>
"""
    open(os.path.join(mdir, "model.sdf"), "w").write(s)
    write_config(mdir, mod, "Cavus wheel robot (4x conical wheels, DN400-600 sewer inspection)")
    write_urdf(cfg, L, "wheel", Ls if use_susp else None)
    if use_susp:
        print(f"wheel suspension: M={sp['M']:.2f} kg, CoM x {sp['x_com']*1000:+.1f} mm, load front/rear wheel {sp['N_f']:.1f}/{sp['N_r']:.1f} N, "
              f"k_wheel {cfg['susp']['k_wheel']:.0f} N/m, sag {sp['sag_f']*1000:.1f}/{sp['sag_r']*1000:.1f} mm, k_t {sp['k_t']:.1f} N m/rad, "
              f"c_t {sp['c_t']:.2f} N m s/rad (c_wheel {sp['c_w']:.0f} N s/m), rest {sp['ref_f']:.3f}/{sp['ref_r']:.3f} rad")
    return L


# ----------------------------------------------------------------------------- SCREW robot
def build_screw():
    cfg = CFG["screw"]
    ns, mod = cfg["ns"], cfg["model"]
    L = json.load(open(os.path.join(PKG, "tools", "screw_layout.json")))
    mdir = os.path.join(PKG, "models", mod)
    Ld = L["drum_length"]
    rc = cfg["drum_col_r"]
    tub, lid = L["tub_box"], L["lid_box"]
    hull_min = [tub[0][0], tub[0][1], tub[0][2]]
    hull_max = [lid[1][0], lid[1][1], lid[1][2]]
    hc = [(a + b) / 2 for a, b in zip(hull_min, hull_max)]
    hs = [b - a for a, b in zip(hull_min, hull_max)]
    base_I = box_inertia(cfg["m_base"], 0.45, 0.28, 0.2)
    # Gazebo's graded Buoyancy plugin only supports <box>/<sphere> collisions (it
    # ignores cylinders and meshes), so every drum gets a volume-equivalent box
    # that is fixed to the BASE link (a box on the spinning drum would make the
    # buoyancy centre oscillate). Found by running real gz-sim 8.10:
    #   "[Buoyancy.cc:616] Only <box> and <sphere> collisions are supported".
    side = math.sqrt(math.pi) * rc
    buoy_boxes = ""
    for nm, d in L["links"].items():
        if nm.startswith("drum_"):
            buoy_boxes += f"""      <!-- buoyancy-only volume of {nm} (equal volume to the cylinder, never touches anything) -->
      <collision name="buoy_{nm}">
        <pose>{f(d["origin"])} 0 0 0</pose>
        <geometry><box><size>{Ld:.5f} {side:.5f} {side:.5f}</size></box></geometry>
        <surface><contact><collide_bitmask>0x00</collide_bitmask></contact></surface>
      </collision>
"""

    s = f"""<?xml version="1.0" ?>
<!-- GENERATED by tools/generate_models.py - do not edit by hand -->
<sdf version="1.9">
  <model name="{mod}">
    <self_collide>false</self_collide>
    <link name="base">
{inertial(cfg["m_base"], cfg["base_com"], base_I)}{visual("v", mod + "/meshes/base.dae")}      <!-- ballast keel: 1.2 kg lead/steel bar between the drums (its mass is part of m_base, it lowers the centre of gravity) -->
      <visual name="ballast_keel">
        <pose>-0.02 0 -0.005 0 0 0</pose>
        <geometry><box><size>0.20 0.024 0.07</size></box></geometry>
        <material><ambient>0.18 0.18 0.2 1</ambient><diffuse>0.22 0.22 0.25 1</diffuse><specular>0.5 0.5 0.5 1</specular></material>
      </visual>
      <!-- collision = sealed electronics hull; this volume is what the Buoyancy plugin displaces -->
      <collision name="hull">
        <pose>{f(hc)} 0 0 0</pose>
        <geometry><box><size>{f(hs)}</size></box></geometry>
        <surface><friction><ode><mu>0.2</mu><mu2>0.2</mu2></ode></friction></surface>
      </collision>
{buoy_boxes}{sensors_sdf(ns, L)}{led_lights(ns, x=L["body_bbox"][1][0] - 0.01)}    </link>
"""
    for nm, d in L["links"].items():
        if not nm.startswith("drum_"):
            continue
        I = cyl_inertia(cfg["m_drum"], rc, Ld, "x")
        axis = "1 0 0"
        s += f"""    <link name="{nm}">
      <pose>{f(d["origin"])} 0 0 0</pose>
{inertial(cfg["m_drum"], (0, 0, 0), I)}{visual("v", mod + f"/meshes/{nm}.dae")}      <collision name="core">
        <pose>0 0 0 0 1.570796 0</pose>
        <geometry><cylinder><radius>{rc}</radius><length>{Ld:.5f}</length></cylinder></geometry>
        <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface>
      </collision>
    </link>
    <joint name="{nm}_joint" type="revolute">
      <parent>base</parent><child>{nm}</child>
      <axis><xyz>{axis}</xyz><dynamics><damping>0.05</damping></dynamics></axis>
    </joint>
"""
    ptz, _ = ptz_sdf(ns, L, cfg)
    s += ptz
    s += common_plugins(ns, "base")
    s += ptz_plugins(ns)
    for side in ("left", "right"):
        s += f"""    <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
      <joint_name>drum_{side}_joint</joint_name>
      <topic>/{ns}/drum_{side}/cmd_vel</topic>
    </plugin>
"""
    dr = cfg["drag"]
    s += f"""    <!-- very viscous sewage: strong linear drag on the whole vehicle -->
    <plugin filename="gz-sim-hydrodynamics-system" name="gz::sim::systems::Hydrodynamics">
      <link_name>base</link_name>
      <water_density>{cfg["rho_sewage"]}</water_density>
      <xU>{dr["xU"]}</xU><yV>{dr["yV"]}</yV><zW>{dr["zW"]}</zW>
      <kP>{dr["kP"]}</kP><mQ>{dr["mQ"]}</mQ><nR>{dr["nR"]}</nR>
    </plugin>
  </model>
</sdf>
"""
    open(os.path.join(mdir, "model.sdf"), "w").write(s)
    write_config(mdir, mod, "Cavus screw-drum robot (amphibious crawler for sewage)")
    write_urdf(cfg, L, "screw")
    # displaced volume / buoyancy sanity numbers
    V = 2 * math.pi * rc ** 2 * Ld + hs[0] * hs[1] * hs[2]
    m = cfg["m_base"] + 2 * cfg["m_drum"] + cfg["m_rot"] + cfg["m_head"]
    print(f"screw: mass {m:.2f} kg, displaced volume {V * 1000:.2f} L -> buoyancy {V * cfg['rho_sewage']:.2f} kg "
          f"(net {m - V * cfg['rho_sewage']:+.2f} kg, - = floats)")
    return L


def write_config(mdir, name, desc):
    open(os.path.join(mdir, "model.config"), "w").write(
        f"""<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<author><name>Cavus</name><email>none@example.com</email></author><description>{desc}</description></model>
""")


# ----------------------------------------------------------------------------- URDF (RViz / robot_state_publisher)
def write_urdf(cfg, L, kind, Ls=None):
    mod = cfg["model"]
    pk = f"package://cavus_sim/models/{mod}/meshes"
    u = [f'<?xml version="1.0"?>\n<!-- GENERATED by tools/generate_models.py -->\n<robot name="{mod}">']

    def link(name, mesh=None, mass=0.1):
        v = (f'<visual><geometry><mesh filename="{pk}/{mesh}"/></geometry></visual>' if mesh else "")
        return (f'  <link name="{name}">{v}{"<inertial><mass value=%s/><inertia ixx=%s iyy=%s izz=%s ixy=%s ixz=%s iyz=%s/></inertial>" % tuple(f'"{x}"' for x in (mass, 1e-4, 1e-4, 1e-4, 0, 0, 0)) if mass else ""}</link>')

    def joint(name, typ, parent, child, xyz, axis=None, lim=None):
        a = f'<axis xyz="{axis}"/>' if axis else ""
        l = f'<limit lower="{lim[0]}" upper="{lim[1]}" effort="5" velocity="6"/>' if lim else ('<limit effort="5" velocity="20"/>' if typ == "revolute" else "")
        return f'  <joint name="{name}" type="{typ}"><parent link="{parent}"/><child link="{child}"/><origin xyz="{f(xyz)}" rpy="0 0 0"/>{a}{l}</joint>'

    u.append(link("base_link", "base_susp.dae" if Ls else "base.dae", None))
    if kind == "screw":
        u[-1] = u[-1].replace("</visual>", '</visual><visual><origin xyz="-0.02 0 -0.005"/><geometry><box size="0.20 0.024 0.07"/></geometry>'
                              '<material name="ballast"><color rgba="0.22 0.22 0.25 1"/></material></visual>')
    u.append(link("lidar_link")); u.append(joint("lidar_joint", "fixed", "base_link", "lidar_link", L["lidar"]))
    u.append(link("insta_link")); u.append(joint("insta_joint", "fixed", "base_link", "insta_link", L["insta"]))
    if Ls:
        sp = susp_params(cfg, Ls, L)
        for an, a in Ls["arms"].items():
            fb = 1 if an[4] == "f" else -1
            u.append(link(an, an + ".dae"))
            u.append(joint(an + "_joint", "revolute", "base_link", an, a["origin"], axis="0 -1 0" if fb > 0 else "0 1 0", lim=(-sp["lim_dn"], sp["lim_up"])))
    for nm, d in L["links"].items():
        if nm.startswith("wheel_") or nm.startswith("drum_"):
            u.append(link(nm, nm + ".dae"))
            if Ls and nm.startswith("wheel_"):
                a = Ls["arms"]["arm_" + nm[6:]]
                u.append(joint(nm + "_joint", "continuous", "arm_" + nm[6:], nm, a["wheel_rel"], axis="0 1 0"))
            else:
                u.append(joint(nm + "_joint", "continuous", "base_link", nm, d["origin"], axis="0 1 0" if nm.startswith("wheel_") else "1 0 0"))
    o_rot = np.array(L["links"]["ptz_rot"]["origin"]); o_head = np.array(L["links"]["ptz_head"]["origin"])
    u.append(link("ptz_rot", "ptz_rot.dae")); u.append(link("ptz_head", "ptz_head.dae"))
    u.append(joint("ptz_roll_joint", "continuous", "base_link", "ptz_rot", o_rot, axis="1 0 0"))
    u.append(joint("ptz_swivel_joint", "revolute", "ptz_rot", "ptz_head", o_head - o_rot, axis="0 0 1", lim=(-PTZ_SWIVEL_LIM, PTZ_SWIVEL_LIM)))
    u.append(link("ptz_camera_link")); u.append(joint("ptz_camera_joint", "fixed", "ptz_head", "ptz_camera_link", (0.034, 0, 0)))
    u.append("</robot>")
    os.makedirs(os.path.join(PKG, "urdf"), exist_ok=True)
    open(os.path.join(PKG, "urdf", f"{mod}.urdf"), "w").write("\n".join(u) + "\n")


if __name__ == "__main__":
    build_wheel()
    build_screw()
    print("models + urdf written")
