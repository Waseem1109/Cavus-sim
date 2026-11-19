#!/usr/bin/env python3
"""rewrite the pipe collision OBJs with vertex normals (needed by the gz dartsim/ODE mesh loader)"""
import glob, os, sys
import numpy as np, trimesh
sys.path.insert(0, os.path.dirname(__file__))
from generate_models import write_obj_vn
PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for p in glob.glob(os.path.join(PKG, "models/cavus_pipes/meshes/*_collision.obj")):
    m = trimesh.load(p, force="mesh", process=False)
    write_obj_vn(p, m.vertices, m.faces)
    print("fixed", os.path.basename(p), len(m.vertices), "verts")
