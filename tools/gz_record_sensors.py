#!/usr/bin/env python3
"""Records IMU, joint states and ground-truth odometry of a robot from a running gz-sim (no ROS) into a .npz for replay_localization.py.
usage: gz_record_sensors.py <out.npz> <wheel|screw> <sim_seconds>"""
import sys, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.model_pb2 import Model
from gz.msgs10.odometry_pb2 import Odometry

out, ns, secs = sys.argv[1], sys.argv[2], float(sys.argv[3])
imu, js, gt = [], [], []
jn = []
t = lambda h: h.stamp.sec + h.stamp.nsec * 1e-9
def on_imu(m):
    imu.append((t(m.header), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
def on_js(m):
    if not jn: jn.extend(j.name for j in m.joint)
    js.append([t(m.header)] + [j.axis1.velocity for j in m.joint])
def on_gt(m):
    p, q = m.pose.position, m.pose.orientation
    gt.append((t(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
n = Node()
n.subscribe(IMU, f"/{ns}/imu", on_imu); n.subscribe(Model, f"/{ns}/joint_states", on_js); n.subscribe(Odometry, f"/{ns}/odom", on_gt)
t0 = time.time()
while not gt and time.time() - t0 < 90: time.sleep(0.2)
s0 = gt[0][0] if gt else 0
while gt and gt[-1][0] - s0 < secs and time.time() - t0 < 1700: time.sleep(0.5)
np.savez(out, imu=np.array(imu), js=np.array(js), gt=np.array(gt), joints=np.array(jn))
print("recorded imu", len(imu), "js", len(js), "gt", len(gt), "joints", jn[:12])
