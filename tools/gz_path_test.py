#!/usr/bin/env python3
"""Closed-loop run through a realistic world in a headless gz-sim (no ROS): same path following as cavus_sim/auto_drive.py (wheel) and
the same thrust law as screw_drive.py (screw).
usage: gz_path_test.py <csv_out> <speed m/s> <sim_seconds> <wheel|screw> <path.json> [s_start_dir]"""
import math, os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from cavus_sim.path_follow import Path, steer, wrap
from gz.transport13 import Node
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.double_pb2 import Double
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.entity_pb2 import Entity

out, speed, secs, ns, pf = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], sys.argv[5]
path = Path.load(pf); node = Node(); WORLD = "cavus_sewer"
pub = node.advertise(f"/{ns}/cmd_vel", Twist) if ns == "wheel" else None
wpub = node.advertise(f"/world/{WORLD}/wrench", EntityWrench) if ns == "screw" else None
dl = node.advertise("/screw/drum_left/cmd_vel", Double) if ns == "screw" else None
dr = node.advertise("/screw/drum_right/cmd_vel", Double) if ns == "screw" else None
st = dict(x=0, y=0, z=0, r=0, p=0, yaw=0, t=0, got=False, prev=None, v=0.0, w=0.0)
rows = []

def on_odom(m):
    q = m.pose.orientation; p = m.pose.position; t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    st["r"] = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
    st["p"] = math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
    if st["prev"] is not None and t > st["prev"][0]:
        dt = t - st["prev"][0]; dx, dy = p.x - st["prev"][1], p.y - st["prev"][2]
        vb = (math.cos(yaw) * dx + math.sin(yaw) * dy) / dt; wz = wrap(yaw - st["prev"][3]) / dt
        st["v"] += 0.35 * (vb - st["v"]); st["w"] += 0.35 * (wz - st["w"])
    st.update(x=p.x, y=p.y, z=p.z, yaw=yaw, t=t, got=True, prev=(t, p.x, p.y, yaw))

node.subscribe(Odometry, f"/{ns}/odom", on_odom)
t0 = time.time()
while not st["got"] and time.time() - t0 < 60: time.sleep(0.1)
sim0 = st["t"]; direction = 1.0; wall0 = time.time(); last_log = 0
K_L = 2 * math.pi / 0.24
def screw_step(v_c, w_c):
    F = 12.0 * v_c + 30.0 * (v_c - st["v"]); T = 1.0 * w_c + 2.0 * (w_c - st["w"])
    s, e, py = path.project(st["x"], st["y"])
    if abs(w_c) < 0.05:
        des = max(-0.35, min(0.35, -2.5 * e * (1 if v_c >= 0 else -1))); T += -6.0 * wrap(st["yaw"] - py - des)
    q = None
    m = EntityWrench(); m.entity.name = "cavus_screw::base"; m.entity.type = Entity.LINK
    # world force along the robot x axis (level hull): use yaw only + pitch from the odom
    yaw = st["yaw"]; pit = math.radians(st["p"]); F = max(-120, min(120, F))
    m.wrench.force.x = F * math.cos(yaw) * math.cos(pit); m.wrench.force.y = F * math.sin(yaw) * math.cos(pit); m.wrench.force.z = -F * math.sin(pit)
    m.wrench.torque.x = -25 * math.radians(st["r"]); m.wrench.torque.y = -25 * math.radians(st["p"]); m.wrench.torque.z = T
    sc = 1.0 if st.get("t_apply") is None else max(1.0, min(100.0, (st["t"] - st["t_apply"]) / 0.002)); st["t_apply"] = st["t"]
    for fld in ("force", "torque"):
        v_ = getattr(m.wrench, fld); v_.x *= sc; v_.y *= sc; v_.z *= sc            # ApplyLinkWrench: one physics step per message
    wpub.publish(m)
    a = Double(); a.data = K_L * v_c; dl.publish(a); b = Double(); b.data = -K_L * v_c; dr.publish(b)
reason = "time"
while st["t"] - sim0 < secs:
    ramp = min(1.0, max(0.0, st["t"] - sim0 - float(os.environ.get("HOLD", "0"))) / 3.0)   # HOLD = seconds standing still at the start (gyro bias calibration)
    v_c = speed * ramp * direction
    w, sp, e, py = steer(path, st["x"], st["y"], st["yaw"], direction, v=v_c)
    if sp > path.s_max - 0.9: direction = -1.0
    elif sp < path.s_min + 0.9 and st["t"] - sim0 > 20: direction = 1.0
    v_c = speed * ramp * direction
    if ns == "wheel":
        c = Twist(); c.linear.x = v_c; c.angular.z = w; pub.publish(c)
    else:
        screw_step(v_c, 0.0)
    rows.append((st["t"] - sim0, sp, e, st["x"], st["y"], st["z"], st["r"], st["p"], math.degrees(wrap(st["yaw"] - py)), direction))
    time.sleep(0.04)
    if time.time() - wall0 > float(os.environ.get("WALL_MAX", "1500")): reason = "wall"; break
    if abs(e) > 0.35 or abs(st["r"]) > 60: reason = f"lost (e={e:.2f} roll={st['r']:.0f})"; break
if wpub is None: pub.publish(Twist())
with open(out, "w") as f:
    f.write("t,s,e,x,y,z,roll,pitch,yawerr,dir\n")
    for r in rows: f.write(",".join(f"{x:.4f}" for x in r) + "\n")
print("rows", len(rows), "stop:", reason, "sim t %.1f" % (st["t"] - sim0), "wall %.0f s" % (time.time() - wall0), "s=%.2f" % rows[-1][1])
