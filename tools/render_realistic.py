#!/usr/bin/env python3
"""Quick previews of the realistic world (flat colours, no textures): overview, in-pipe views.  usage: render_realistic.py <out_dir> [wheel|screw]
needs node_modules/three in $RENDER_DIR (default ./render) and playwright (same set-up as render_suspension.py)"""
import functools, http.server, json, os, socketserver, sys, threading
import numpy as np, trimesh
sys.path.insert(0, os.path.dirname(__file__))
import render_suspension as RS              # noqa: E402  (VIEWER html)
PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = sys.argv[1]; var = sys.argv[2] if len(sys.argv) > 2 else "wheel"
M = os.path.join(PKG, "models", "cavus_pipes", "meshes", "realistic")
P = json.load(open(os.path.join(PKG, "worlds", "paths", f"realistic_{var}.json")))
COL = {"pipe_inv": (0.30, 0.19, 0.10), "pipe_al": (0.62, 0.36, 0.17), "pipe_ar": (0.62, 0.36, 0.17), "ch_floor": (0.55, 0.55, 0.53),
       "ch_wall": (0.50, 0.50, 0.48), "ch_neck": (0.45, 0.45, 0.43), "ch_collar": (0.6, 0.6, 0.58), "sediment": (0.32, 0.25, 0.14), "roots": (0.6, 0.5, 0.36), "water": (0.2, 0.3, 0.45)}
sc = trimesh.Scene()
for k, c in COL.items():
    m = trimesh.load(os.path.join(M, f"{var}_{k}.obj"), process=False, force="mesh")
    m = trimesh.Trimesh(np.asarray(m.vertices), np.asarray(m.faces), process=False)          # plain mesh: OBJ texture visuals would export without colours
    m.visual.face_colors = np.tile(np.array([*(int(255 * x) for x in c), 255], np.uint8), (len(m.faces), 1)); sc.add_geometry(m, node_name=k, geom_name=k)
os.makedirs(OUT, exist_ok=True); glb = os.path.join(OUT, f"realistic_{var}.glb"); sc.export(glb)
web = os.environ.get("RENDER_DIR", "render"); os.system(f"cp {glb} {web}/")
html = RS.VIEWER.replace("r.setClearColor(0xf4f5f7);", "r.setClearColor(0xf4f5f7);r.localClippingEnabled=true;").replace("side:THREE.DoubleSide", "side:THREE.DoubleSide,clippingPlanes:(q.get('clip')?[new THREE.Plane(new THREE.Vector3(0,-1,0),+q.get('clip'))]:[])").replace("0.01,10)", "0.01,300)").replace("new GLTFLoader()", "if(q.get('lamp')){const L=new THREE.PointLight(0xfff0e0,+q.get('lamp'),0,2);L.position.copy(camera.position).add(new THREE.Vector3(0,0.03,0));sc.add(L);}\nnew GLTFLoader()",1); open(f"{web}/viewer_front.html", "w").write(html)
s, x, y, z, yaw = (np.array(P[k]) for k in ("s", "x", "y", "z", "yaw")); R = P["R"]
def at(sv):
    i = int(np.argmin(abs(s - sv))); return np.array([x[i], y[i], z[i]]), yaw[i]
def cut(sv, back=1.9, up=1.25, ahead=1.4, side=0.0, fov=55):
    """camera above and behind the pipe looking down into it: the pipe walls are single sided, so the top half is see-through (cut-away)"""
    P, h = at(sv); fw = np.array([np.cos(h), np.sin(h), 0]); lf = np.array([-np.sin(h), np.cos(h), 0])
    cam = P - fw * back + lf * side + np.array([0, 0, R + up]); tgt = P + fw * ahead + np.array([0, 0, -R + 0.05])
    return dict(cam=",".join(f"{v:.3f}" for v in cam), tgt=",".join(f"{v:.3f}" for v in tgt), fov=fov, lamp=6, clip=f"{P[2] + 0.02:.3f}")
views = {"pipe_joints": cut(5.0, back=1.3, up=0.75, ahead=0.8, side=0.8, fov=50), "sag_water": cut(11.0, back=1.6, up=0.8, ahead=1.0, side=0.9, fov=50),
         "mound": cut(7.6, back=1.2, up=0.7, ahead=0.3, side=0.7, fov=50), "roots": cut(14.2, back=1.0, up=0.6, ahead=0.1, side=0.6, fov=55),
         "curve25": cut(22.6, back=2.2, up=1.1, ahead=1.5, side=1.2, fov=50), "manhole_bend": cut(33.0, back=1.6, up=1.6, ahead=0.0, side=1.2, fov=65),
         "scurve": cut(38.5, back=2.5, up=1.4, ahead=1.5, side=1.3, fov=50), "lateral_stub": cut(29.6, back=1.3, up=0.7, ahead=0.1, side=-0.9, fov=55),
         "displaced_joint": cut(52.4, back=1.1, up=0.6, ahead=0.3, side=0.7, fov=55), "rubble": cut(50.0, back=1.3, up=0.7, ahead=0.2, side=0.8, fov=55),
         "open_joint": cut(54.0, back=1.0, up=0.6, ahead=0.2, side=0.7, fov=55)}
Handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=web)
srv = socketserver.TCPServer(("127.0.0.1", 0), Handler); threading.Thread(target=srv.serve_forever, daemon=True).start()
from playwright.sync_api import sync_playwright
with sync_playwright() as p:
    b = p.chromium.launch(args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--use-gl=angle"])
    pg = b.new_page(viewport={"width": 1400, "height": 900}); pg.on("console", lambda m: print("console:", m.text[:160]) if m.type == "error" else None)
    for name, v in views.items():
        qs = "&".join(f"{k}={v[k]}" for k in v) + f"&glb=realistic_{var}.glb&hide=water"
        pg.goto(f"http://127.0.0.1:{srv.server_address[1]}/viewer_front.html?{qs}&w=1400&h=900"); pg.wait_for_function("window.DONE===true", timeout=180000)
        pg.locator("canvas").screenshot(path=os.path.join(OUT, f"rw_{var}_{name}.png")); print("rendered", name)
    b.close()
srv.shutdown()
