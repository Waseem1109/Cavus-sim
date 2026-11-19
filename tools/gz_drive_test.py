#!/usr/bin/env python3
"""Closed-loop drive test for the wheel robot in a headless gz-sim (no ROS): same heading hold as cavus_sim/auto_drive.py.
usage: gz_drive_test.py <csv_out> <speed> <seconds_wall> [robot=wheel]
Logs t,x,y,z,roll,pitch,yaw and (if present) the 4 suspension arm angles."""
import math, sys, time
from gz.transport13 import Node
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.model_pb2 import Model

out, speed, secs = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
ns = sys.argv[4] if len(sys.argv) > 4 else "wheel"
node = Node()
pub = node.advertise(f"/{ns}/cmd_vel", Twist)
state = {"x": 0, "y": 0, "z": 0, "r": 0, "p": 0, "yaw": 0, "t": 0, "got": False}
arms = {}
rows = []

def on_odom(m):
    q = m.pose.orientation; p = m.pose.position
    state.update(x=p.x, y=p.y, z=p.z, got=True, t=m.header.stamp.sec + m.header.stamp.nsec * 1e-9)
    state["r"] = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
    state["p"] = math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
    state["yaw"] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    rows.append((state["t"], state["x"], state["y"], state["z"], state["r"], state["p"], math.degrees(state["yaw"]),
                 arms.get("arm_fl_joint", 0), arms.get("arm_fr_joint", 0), arms.get("arm_rl_joint", 0), arms.get("arm_rr_joint", 0)))

def on_js(m):
    for j in m.joint:
        if j.name.startswith("arm_"):
            arms[j.name] = j.axis1.position

node.subscribe(Odometry, f"/{ns}/odom", on_odom)
node.subscribe(Model, f"/{ns}/joint_states", on_js)
t0 = time.time()
while not state["got"] and time.time() - t0 < 30: time.sleep(0.1)
t1 = time.time(); sim_t0 = state["t"]
while time.time() - t1 < secs:
    c = Twist()
    ramp = min(1.0, (state["t"] - sim_t0) / 3.0)           # 3 s speed ramp
    c.linear.x = speed * ramp
    c.angular.z = max(-0.6, min(0.6, -1.5 * state["yaw"]))
    pub.publish(c)
    time.sleep(0.05)
c = Twist(); pub.publish(c); time.sleep(0.5)
with open(out, "w") as f:
    f.write("t,x,y,z,roll,pitch,yaw,arm_fl,arm_fr,arm_rl,arm_rr\n")
    for r in rows: f.write(",".join(f"{v:.5f}" for v in r) + "\n")
print("rows", len(rows))
