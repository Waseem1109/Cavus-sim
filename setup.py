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


# Optional C++ extension cavus_sim._fast (EKF, 360 stitching). colcon runs this file from build/<pkg>, not from the source folder, so
# the source folder is searched (env CAVUS_SIM_SRC, the real path of this file, the working directory, <ws>/src/<pkg> next to build/).
# If pybind11 is missing, the sources are not found or the compilation fails, the package still installs and runs in pure Python.
def find_src():
    cands = [os.environ.get("CAVUS_SIM_SRC", ""), os.path.dirname(os.path.realpath(__file__)), os.getcwd()]
    for base in (os.path.dirname(os.path.realpath(__file__)), os.getcwd()):
        ws = os.path.dirname(os.path.dirname(base))                              # <ws>/build/<pkg> -> <ws>
        cands += [os.path.join(ws, "src", package_name), os.path.join(ws, "src", package_name, package_name)]
        cands += [os.path.dirname(f) for f in glob(os.path.join(ws, "src", "**", package_name, "src", "cpp", "_fast.cpp"), recursive=True)]
        cands += [os.path.dirname(os.path.dirname(os.path.dirname(f))) for f in glob(os.path.join(ws, "src", "**", "src", "cpp", "_fast.cpp"), recursive=True)]
    return next((c for c in cands if c and os.path.exists(os.path.join(c, "src", "cpp", "_fast.cpp"))), None)


HERE = find_src()
ext_modules, cmdclass = [], {}
try:
    from pybind11.setup_helpers import Pybind11Extension, build_ext as _build_ext
    if HERE is None:
        print("WARNING: src/cpp/_fast.cpp not found -> building without the C++ extension")
    else:
        class build_ext(_build_ext):
            def run(self):
                try:
                    super().run()
                except Exception as e:                       # compilation failed: continue without the extension
                    print(f"WARNING: C++ extension cavus_sim._fast not built ({e}); using the pure Python code")
                    self.extensions = []

        ext_modules = [Pybind11Extension("cavus_sim._fast", [os.path.join(HERE, "src", "cpp", "_fast.cpp")], include_dirs=[os.path.join(HERE, "src", "cpp")],
                                         cxx_std=17, extra_compile_args=["-O3", "-fopenmp"], extra_link_args=["-fopenmp"])]
        cmdclass = {"build_ext": build_ext}
except ImportError:                                      # pragma: no cover
    print("WARNING: pybind11 not found -> building without the C++ extension (sudo apt install python3-pybind11)")

setup(
    name=package_name,
    ext_modules=ext_modules,
    cmdclass=cmdclass,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"cavus_sim": ["*.so"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ] + tree("models", "models") + tree("worlds", "worlds"),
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
            "drive_odom = cavus_sim.drive_odom:main",
            "pipe_localizer = cavus_sim.pipe_localizer:main",
            "depth_sensor = cavus_sim.depth_sensor:main",
            "loc_eval = cavus_sim.loc_eval:main",
            "lidar_adapter = cavus_sim.lidar_adapter:main",
        ],
    },
)
