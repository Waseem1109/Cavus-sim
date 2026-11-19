import os
from glob import glob

from setuptools import find_packages, setup

package_name = "cavus_sim"


def tree(src, dst):
    """install a directory tree below share/<pkg>/<dst> keeping the structure"""
    out = {}
    for root, _, files in os.walk(src):
        rel = os.path.relpath(root, src)
        tgt = os.path.join("share", package_name, dst, "" if rel == "." else rel)
        for fn in files:
            out.setdefault(tgt, []).append(os.path.join(root, fn))
    return list(out.items())


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
    ] + tree("models", "models"),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Cavus",
    maintainer_email="none@example.com",
    description="Gazebo Harmonic simulation of the Cavus wheel and screw sewer-inspection robots",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ptz_controller = cavus_sim.ptz_controller:main",
            "insta360_stitcher = cavus_sim.insta360_stitcher:main",
            "screw_drive = cavus_sim.screw_drive:main",
            "odom_tf = cavus_sim.odom_tf:main",
            "auto_drive = cavus_sim.auto_drive:main",
            "gui_follow = cavus_sim.gui_follow:main",
        ],
    },
)
