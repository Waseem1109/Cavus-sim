#!/usr/bin/env python3
"""writes rviz/cavus_{both,wheel,screw}.rviz"""
import os

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
COL = {"wheel": ("255; 170; 0", -12.0, 1.2), "screw": ("0; 200; 255", -12.0, -1.2)}


def topic(v, durability="Volatile"):
    return (f"        Depth: 5\n        Durability Policy: {durability}\n        History Policy: Keep Last\n"
            f"        Reliability Policy: Reliable\n        Value: {v}\n")


def robot(r):
    return f"""    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Collision Enabled: false
      Description File: ""
      Description Source: Topic
      Description Topic:
{topic(f"/{r}/robot_description", "Transient Local")}      Enabled: true
      Name: {r} robot
      TF Prefix: {r}
      Update Interval: 0
      Value: true
      Visual Enabled: true
"""


def cloud(r):
    return f"""    - Alpha: 1
      Autocompute Intensity Bounds: true
      Autocompute Value Bounds: {{Max Value: 0.3, Min Value: -0.3, Value: true}}
      Axis: Z
      Channel Name: intensity
      Class: rviz_default_plugins/PointCloud2
      Color: 255; 255; 255
      Color Transformer: AxisColor
      Decay Time: 0.25
      Enabled: true
      Invert Rainbow: false
      Max Color: 255; 255; 255
      Min Color: 0; 0; 0
      Name: {r} Mid-360 lidar
      Position Transformer: XYZ
      Selectable: false
      Size (Pixels): 3
      Size (m): 0.012
      Style: Flat Squares
      Topic:
{topic(f"/{r}/lidar/points")}      Use Fixed Frame: true
      Use rainbow: true
      Value: true
"""


def path(r, name, t, color):
    return f"""    - Class: rviz_default_plugins/Path
      Alpha: 1
      Buffer Length: 1
      Color: {color}
      Enabled: true
      Head Diameter: 0.3
      Head Length: 0.2
      Length: 0.3
      Line Style: Lines
      Line Width: 0.03
      Name: {r} {name}
      Offset: {{X: 0, Y: 0, Z: 0}}
      Pose Color: {color}
      Pose Style: None
      Radius: 0.03
      Shaft Diameter: 0.1
      Shaft Length: 0.1
      Topic:
{topic(t)}      Value: true
"""


def image(r, name, t):
    return f"""    - Class: rviz_default_plugins/Image
      Enabled: true
      Max Value: 1
      Median window: 5
      Min Value: 0
      Name: {r} {name}
      Normalize Range: true
      Topic:
{topic(t)}      Value: true
"""


def build(which):
    robots = {"both": ["wheel", "screw"], "wheel": ["wheel"], "screw": ["screw"]}[which]
    fy = {"both": 0.0, "wheel": 1.2, "screw": -1.2}[which]
    d = """    - Alpha: 0.4
      Cell Size: 1
      Class: rviz_default_plugins/Grid
      Color: 120; 120; 120
      Enabled: true
      Line Style: {Line Width: 0.03, Value: Lines}
      Name: Grid
      Normal Cell Count: 0
      Offset: {X: 0, Y: 0, Z: -0.5}
      Plane: XY
      Plane Cell Count: 40
      Value: true
    - Class: rviz_default_plugins/TF
      Enabled: true
      Frame Timeout: 15
      Frames: {All Enabled: false}
      Marker Scale: 0.15
      Name: TF
      Show Arrows: false
      Show Axes: true
      Show Names: false
      Tree: {}
      Update Interval: 0
      Value: true
"""
    for r in robots:
        d += robot(r)
    for r in robots:
        d += cloud(r)
    for r in robots:
        d += path(r, "path ideal (ground truth)", f"/{r}/loc/path_truth", "0; 255; 0")
        d += path(r, "path estimated (IMU+odometry+depth)", f"/{r}/loc/path_est", "255; 60; 60")
    for r in robots:
        d += image(r, "PTZ camera (zoom)", f"/{r}/ptz/image_zoom")
        d += image(r, "Insta360 equirect", f"/{r}/insta360/equirect")
    return f"""Panels:
  - Class: rviz_common/Displays
    Help Height: 0
    Name: Displays
    Property Tree Widget:
      Expanded: ~
      Splitter Ratio: 0.5
    Tree Height: 500
  - Class: rviz_common/Views
    Name: Views
    Expanded: [/Current View1]
    Splitter Ratio: 0.5
Visualization Manager:
  Class: ""
  Displays:
{d}  Enabled: true
  Global Options:
    Background Color: 20; 20; 24
    Fixed Frame: world
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
  Transformation:
    Current: {{Class: rviz_default_plugins/TF}}
  Value: true
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 1.4
      Enable Stereo Rendering: {{Stereo Eye Separation: 0.06, Stereo Focal Distance: 1, Swap Stereo Eyes: false, Value: false}}
      Focal Point: {{X: 0, Y: 0, Z: 0}}
      Focal Shape Fixed Size: false
      Focal Shape Size: 0.05
      Invert Z Axis: false
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 0.5
      Target Frame: {robots[0]}/base_link
      Value: Orbit (rviz_default_plugins)
      Yaw: 3.6
    Saved: ~
Window Geometry:
  Displays: {{collapsed: false}}
  Height: 1000
  Width: 1600
  Hide Left Dock: false
  Hide Right Dock: false
"""


if __name__ == "__main__":
    os.makedirs(os.path.join(PKG, "rviz"), exist_ok=True)
    for w in ("both", "wheel", "screw"):
        open(os.path.join(PKG, "rviz", f"cavus_{w}.rviz"), "w").write(build(w))
    print("rviz written")
