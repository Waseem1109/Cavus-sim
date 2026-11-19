#!/bin/bash
# Diagnoses the gz python bindings that cavus_sim needs (screw robot thrust, chase camera).
echo "== python used by ROS: $(which python3) $(python3 --version)"
echo "== apt packages available:"; apt-cache search python3-gz | sort
echo "== installed:"; dpkg -l | grep -E "python3-gz|libgz-msgs10|libgz-transport13" | awk '{print $2, $3}'
echo "== import test:"
python3 - <<'PY'
for m in ("gz.transport13", "gz.msgs10.entity_wrench_pb2", "gz.msgs10.gui_camera_pb2", "gz.msgs10.boolean_pb2"):
    try:
        __import__(m); print("OK  ", m)
    except Exception as e:
        print("FAIL", m, "->", e)
PY
echo "== ros_gz_interfaces EntityWrench (alternative path):"
source /opt/ros/humble/setup.bash 2>/dev/null; ros2 interface show ros_gz_interfaces/msg/EntityWrench 2>&1 | head -5
