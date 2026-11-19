#!/usr/bin/env python3
"""Generate the Gazebo Harmonic worlds.   python3 tools/generate_worlds.py

worlds/sewer_both.sdf   wheel robot in a DN400 pipe (dry) + screw robot in a DN600 pipe filled 1/3 with sewage
worlds/sewer_wheel.sdf  only the DN400 pipe + wheel robot
worlds/sewer_screw.sdf  only the DN600 pipe + screw robot
(each also as *_closed.sdf with a solid outer pipe wall, i.e. no cut-away view from outside)
"""
import json
import math
import os

import numpy as np

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WORLD = "cavus_sewer"
L = 30.0
PIPES = {   # name: (R_inner, wall, y position in world, material set)
    "dn400": dict(R=0.20, wall=0.115, y=+1.2),
    "dn600": dict(R=0.30, wall=0.15, y=-1.2),
}
WATER_Z = -0.1                       # 1/3 of the DN600 diameter: -R + 2R/3
SPAWN_X = -12.0
WHEEL_SPAWN = (SPAWN_X, PIPES["dn400"]["y"], -0.112, 0, 0, 0)
SCREW_SPAWN = (SPAWN_X, PIPES["dn600"]["y"], -0.14, 0, 0, 0)       # floating: drum axis ~3.6 cm below the surface line
TEX = "model://cavus_pipes/textures"
MSH = "model://cavus_pipes/meshes"

GARBAGE_COLOR = {
    "bottle": ((0.35, 0.65, 0.55, 1), 0.2), "can": ((0.55, 0.55, 0.58, 1), 0.8), "cup": ((0.85, 0.85, 0.8, 1), 0.0),
    "brick0": ((0.45, 0.2, 0.15, 1), 0.0), "brick1": ((0.4, 0.18, 0.13, 1), 0.0), "brick2": ((0.5, 0.25, 0.18, 1), 0.0),
    "stone0": ((0.4, 0.4, 0.38, 1), 0.0), "stone1": ((0.35, 0.35, 0.33, 1), 0.0), "stone2": ((0.45, 0.44, 0.4, 1), 0.0),
    "bag": ((0.85, 0.85, 0.8, 1), 0.0), "rag": ((0.35, 0.28, 0.2, 1), 0.0), "paper": ((0.75, 0.7, 0.55, 1), 0.0),
    "grease": ((0.8, 0.75, 0.55, 1), 0.0), "stick": ((0.35, 0.22, 0.1, 1), 0.0),
}
FLOATERS = ["bag", "paper", "rag", "cup", "bottle", "stick", "grease", "bag", "paper"]
SINKERS = ["brick0", "brick1", "brick2", "stone0", "stone1", "stone2", "can", "stone1", "brick1"]
DRY = FLOATERS + SINKERS


def f(v):
    return " ".join(f"{x:.5g}" for x in v)


def pbr(albedo, normal, rough, metal=0.0):
    return (f"<material><diffuse>1 1 1 1</diffuse><specular>0.1 0.1 0.1 1</specular><pbr><metal>"
            f"<albedo_map>{TEX}/{albedo}</albedo_map><normal_map>{TEX}/{normal}</normal_map>"
            f"<roughness_map>{TEX}/{rough}</roughness_map><metalness>{metal}</metalness></metal></pbr></material>")


BRICK = pbr("brick_albedo.png", "brick_normal.png", "brick_roughness.png")
CEMENT = pbr("cement_albedo.png", "cement_normal.png", "cement_roughness.png")
SOIL = (f"<material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>{TEX}/soil_albedo.png</albedo_map>"
        f"<roughness>0.95</roughness><metalness>0</metalness></metal></pbr></material>")
WATER = (f"<material><diffuse>0.25 0.19 0.09 1</diffuse><ambient>0.25 0.19 0.09 1</ambient><specular>0.15 0.15 0.12 1</specular>"
         f"<pbr><metal><albedo_map>{TEX}/water_albedo.png</albedo_map><normal_map>{TEX}/water_normal.png</normal_map>"
         f"<roughness>0.35</roughness><metalness>0.0</metalness></metal></pbr></material>")


def mesh_vis(name, uri, material, extra="", pose=None):
    p = f"<pose>{f(pose)}</pose>" if pose else ""
    return (f"      <visual name=\"{name}\">{p}<geometry><mesh><uri>{uri}</uri></mesh></geometry>{material}{extra}</visual>\n")


def pipe_link(name, closed):
    p = PIPES[name]
    y = p["y"]; R = p["R"]; w = p["wall"]
    s = f"    <link name=\"{name}\">\n      <pose>0 {y} 0 0 0 0</pose>\n"
    s += mesh_vis("cement", f"{MSH}/pipe_{name}_cement.obj", CEMENT)
    s += mesh_vis("brick_l", f"{MSH}/pipe_{name}_brick_l.obj", BRICK)
    s += mesh_vis("brick_r", f"{MSH}/pipe_{name}_brick_r.obj", BRICK)
    s += mesh_vis("caps", f"{MSH}/pipe_{name}_caps.obj", CEMENT)
    if closed:
        s += mesh_vis("outer", f"{MSH}/pipe_{name}_outer.obj", SOIL)
    s += (f"      <collision name=\"tube\"><geometry><mesh><uri>{MSH}/pipe_{name}_collision.obj</uri></mesh></geometry>"
          f"<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>\n")
    # dead-end walls so the robots cannot leave the pipe
    for sgn in (-1, 1):
        s += (f"      <collision name=\"end{'AB'[sgn > 0]}\"><pose>{sgn * (L / 2 + 0.05)} 0 0 0 0 0</pose>"
              f"<geometry><box><size>0.1 {2 * (R + w):.3f} {2 * (R + w):.3f}</size></box></geometry></collision>\n")
    s += "    </link>\n"
    return s


def garbage_model(pipes, seed=7):
    """small garbage items (all <= ~16 cm): dry in DN400, floating or sunk in the DN600 sewage"""
    b = json.load(open(os.path.join(PKG, "tools", "garbage_bounds.json")))
    rng = np.random.default_rng(seed)
    out = "  <model name=\"garbage\">\n    <static>true</static>\n"
    idx = 0

    def add(kind, x, y, z, yaw, rollpitch=(0, 0)):
        nonlocal idx
        (x0, y0, z0), (x1, y1, z1) = b[kind]
        col, met = GARBAGE_COLOR[kind]
        mat = (f"<material><diffuse>{f(col)}</diffuse><ambient>{f([c * 0.6 for c in col[:3]])} 1</ambient><specular>0.2 0.2 0.2 1</specular>"
               f"<pbr><metal><roughness>0.75</roughness><metalness>{met}</metalness></metal></pbr></material>")
        c = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); sz = (x1 - x0, y1 - y0, max(z1 - z0, 0.004))
        out_ = (f"    <link name=\"g{idx:03d}_{kind}\">\n      <pose>{f((x, y, z, rollpitch[0], rollpitch[1], yaw))}</pose>\n"
                f"      <visual name=\"v\"><geometry><mesh><uri>{MSH}/garbage/{kind}.obj</uri></mesh></geometry>{mat}</visual>\n"
                f"      <collision name=\"c\"><pose>{f(c)} 0 0 0</pose><geometry><box><size>{f(sz)}</size></box></geometry></collision>\n    </link>\n")
        idx += 1
        return out_

    # ---- DN400, dry pipe: debris on the invert, lying roughly in the wheel lane
    R = PIPES["dn400"]["R"]; y0 = PIPES["dn400"]["y"]
    xs = np.sort(rng.uniform(SPAWN_X + 2.0, 13.0, 34)) if "dn400" in pipes else []
    for x in xs:
        k = DRY[rng.integers(len(DRY))]
        yy = rng.uniform(-0.13, 0.13)
        z = -math.sqrt(R * R - yy * yy) - 0.002
        out += add(k, x, y0 + yy, z, rng.uniform(0, 2 * math.pi))
    # ---- DN600 sewage
    R = PIPES["dn600"]["R"]; y0 = PIPES["dn600"]["y"]
    xs = np.sort(rng.uniform(SPAWN_X + 2.0, 13.0, 40)) if "dn600" in pipes else []
    for x in xs:
        if rng.random() < 0.55:                       # floating
            k = FLOATERS[rng.integers(len(FLOATERS))]
            yy = rng.uniform(-0.22, 0.22)
            out += add(k, x, y0 + yy, WATER_Z - 0.004, rng.uniform(0, 2 * math.pi))
        else:                                          # sunk on the invert
            k = SINKERS[rng.integers(len(SINKERS))]
            yy = rng.uniform(-0.17, 0.17)
            z = -math.sqrt(R * R - yy * yy) - 0.002
            out += add(k, x, y0 + yy, z, rng.uniform(0, 2 * math.pi))
    out += "  </model>\n"
    return out


def build(which, closed):
    pipes = {"both": ["dn400", "dn600"], "wheel": ["dn400"], "screw": ["dn600"]}[which]
    buoy = (f"""    <plugin filename="gz-sim-buoyancy-system" name="gz::sim::systems::Buoyancy">
      <graded_buoyancy>
        <default_density>1100</default_density>
        <density_change><above_depth>{WATER_Z}</above_depth><density>1.2</density></density_change>
      </graded_buoyancy>
      <enable>cavus_screw</enable>
    </plugin>
""" if "dn600" in pipes else "")
    w = f"""<?xml version="1.0" ?>
<!-- GENERATED by tools/generate_worlds.py - do not edit by hand -->
<sdf version="1.9">
  <world name="{WORLD}">
    <physics name="1ms" type="dart"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <gravity>0 0 -9.81</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>
{buoy}    <scene>
      <ambient>0.32 0.32 0.34 1</ambient><background>0.05 0.05 0.06 1</background><shadows>false</shadows><grid>false</grid>
    </scene>
    <light type="directional" name="dim_sun">
      <cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.3 0.3 0.32 1</diffuse><specular>0.05 0.05 0.05 1</specular><direction>0.3 0.2 -1</direction>
    </light>
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View"><gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property>
        <property type="string" key="state">docked</property></gz-gui>
        <engine>ogre2</engine><scene>scene</scene><ambient_light>0.2 0.2 0.2</ambient_light><background_color>0.05 0.05 0.06</background_color>
        <camera_pose>-10.5 0 1.6 0 0.5 0</camera_pose></plugin>
      <plugin filename="GzSceneManager" name="Scene Manager"><gz-gui><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="state" type="string">floating</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
      <plugin filename="InteractiveViewControl" name="Interactive view control"><gz-gui><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="state" type="string">floating</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
      <plugin filename="CameraTracking" name="Camera Tracking"><gz-gui><property key="resizable" type="bool">false</property><property key="width" type="double">5</property><property key="height" type="double">5</property><property key="state" type="string">floating</property><property key="showTitleBar" type="bool">false</property></gz-gui></plugin>
      <plugin filename="WorldControl" name="World control"><gz-gui><title>World control</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property><property type="double" key="height">72</property><property type="double" key="width">121</property><property type="double" key="z">1</property><property type="string" key="state">floating</property><anchors target="3D View"><line own="left" target="left"/><line own="bottom" target="bottom"/></anchors></gz-gui><play_pause>true</play_pause><step>true</step><start_paused>false</start_paused></plugin>
      <plugin filename="WorldStats" name="World stats"><gz-gui><title>World stats</title><property type="bool" key="showTitleBar">false</property><property type="bool" key="resizable">false</property><property type="double" key="height">110</property><property type="double" key="width">290</property><property type="double" key="z">1</property><property type="string" key="state">floating</property><anchors target="3D View"><line own="right" target="right"/><line own="bottom" target="bottom"/></anchors></gz-gui><sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor><iterations>true</iterations></plugin>
      <plugin filename="EntityTree" name="Entity tree"/>
    </gui>

    <model name="ground">
      <static>true</static>
      <link name="l">
        <visual name="v"><pose>0 0 -0.47 0 0 0</pose><geometry><box><size>60 8 0.02</size></box></geometry>{SOIL}</visual>
        <collision name="c"><pose>0 0 -0.48 0 0 0</pose><geometry><box><size>60 8 0.02</size></box></geometry></collision>
      </link>
    </model>
    <model name="pipes">
      <static>true</static>
"""
    for p in pipes:
        w += pipe_link(p, closed)
    if "dn600" in pipes:
        y = PIPES["dn600"]["y"]
        w += (f"    <link name=\"sewage_surface\">\n      <pose>0 {y} 0 0 0 0</pose>\n"
              f"      <visual name=\"water\"><geometry><mesh><uri>{MSH}/pipe_dn600_water.obj</uri></mesh></geometry>{WATER}<transparency>0.65</transparency></visual>\n    </link>\n")
    w += "    </model>\n"
    w += garbage_model(pipes)
    if "dn400" in pipes:
        w += f"    <include><uri>model://cavus_wheel</uri><name>cavus_wheel</name><pose>{f(WHEEL_SPAWN)}</pose></include>\n"
    if "dn600" in pipes:
        w += f"    <include><uri>model://cavus_screw</uri><name>cavus_screw</name><pose>{f(SCREW_SPAWN)}</pose></include>\n"
    w += "  </world>\n</sdf>\n"
    return w


if __name__ == "__main__":
    os.makedirs(os.path.join(PKG, "worlds"), exist_ok=True)
    for which in ("both", "wheel", "screw"):
        for closed in (False, True):
            name = f"sewer_{which}{'_closed' if closed else ''}.sdf"
            open(os.path.join(PKG, "worlds", name), "w").write(build(which, closed))
            print("wrote", name)
