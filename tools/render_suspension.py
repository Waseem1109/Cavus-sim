#!/usr/bin/env python3
"""Build a GLB of the suspended wheel module (neutral and full-bump pose) from the STEP shells and render design views with three.js.

usage: render_suspension.py <out_dir>        (needs wheel.pkl (env WHEEL_PKL), node_modules/three in $RENDER_DIR (default ./render), playwright)
Writes <out_dir>/Cavus_wheel_suspension.glb (+ _bump.glb) and PNG views.
"""
import json, os, pickle, subprocess, sys, threading, http.server, socketserver, functools
import numpy as np
import trimesh

sys.path.insert(0, os.path.dirname(__file__))
from make_assets import merge, to_ros, bb, ALU, DARK, ORANGE, EHLE           # noqa: E402
import make_suspension_assets as S                                           # noqa: E402

PKG = S.PKG
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.environ.get("RENDER_DIR", "render"), "out")
os.makedirs(OUT, exist_ok=True)


def tm(groups, name):
    ms = []
    for gname, col, V, F in groups:
        if len(F) == 0: continue
        m = trimesh.Trimesh(V, F, process=False)
        m.visual.face_colors = np.tile(np.array([*(int(255 * c) for c in col), 255], np.uint8), (len(F), 1))
        ms.append(m)
    return trimesh.util.concatenate(ms)


def build(bump_angle):
    it = pickle.load(open(S.PKL, "rb"))
    L = json.load(open(os.path.join(PKG, "tools", "wheel_layout.json")))
    O = np.array(L["O_sw"])
    c1 = [x for x in it if x["comp"] == 1]; eh = [x for x in it if x["comp"] == 2]
    tyres = [x for x in c1 if abs(x["area"] - 35379) < 5]
    wheel_grp, used = {}, set()
    for t in tyres:
        c = (bb(t)[:3] + bb(t)[3:]) / 2
        fb = "f" if c[0] > np.mean([(bb(q)[0] + bb(q)[3]) / 2 for q in tyres]) else "r"
        lr = "r" if c[2] > np.mean([(bb(q)[2] + bb(q)[5]) / 2 for q in tyres]) else "l"
        lo, hi = bb(t)[:3] - 2, bb(t)[3:] + 2
        grp = [y for y in c1 if np.all(bb(y)[:3] >= lo) and np.all(bb(y)[3:] <= hi)]
        for y in grp: used.add(y["idx"])
        wheel_grp[f"wheel_{fb}{lr}"] = grp
    # removed drive shells (same rule as make_suspension_assets)
    def ros_box(x):
        b = np.array(x["bbox"], float); a = (b[:3] - O) / 1000; c = (b[3:] - O) / 1000
        P = np.array([[a[0], -a[2], a[1]], [c[0], -c[2], c[1]]]); return P.min(0), P.max(0)
    rem = set()
    for x in c1:
        if x["idx"] in used: continue
        lo, hi = ros_box(x)
        ylo, yhi = (lo[1], hi[1]) if lo[1] > 0 else (-hi[1], -lo[1])
        g = ylo >= 0.040 and yhi <= 0.126 and lo[2] >= -0.066 and hi[2] <= 0.052 and ((lo[0] >= -0.159 and hi[0] <= -0.082) or (lo[0] >= 0.082 and hi[0] <= 0.153))
        t = lo[0] >= -0.087 and hi[0] <= 0.087 and ylo >= 0.064 and yhi <= 0.092 and abs(lo[2]) <= 0.013 and abs(hi[2]) <= 0.013
        if g or t: rem.add(x["idx"])

    def base_col(x):
        a = x["area"]
        if abs(a - 154291) < 5: return (0.20, 0.21, 0.24)
        if abs(a - 26672) < 20 or abs(a - 6699) < 20: return (0.18, 0.19, 0.21)
        if abs(a - 16384) < 20: return (0.12, 0.12, 0.13)
        return (0.74, 0.76, 0.80)
    sc = trimesh.Scene()
    base_items = [x for x in c1 if x["idx"] not in used and x["idx"] not in rem]
    gb = merge(base_items, base_col, O, (0, 0, 0))
    by = {}
    for x in eh: by.setdefault(EHLE.get(x["idx"], ALU), []).append(x)          # whole Ehle PTZ (static pose)
    for c, xs in by.items():
        Vs, Fs, off = [], [], 0
        for x in xs: Vs.append(to_ros(x["V"], O, (0, 0, 0))); Fs.append(x["F"] + off); off += len(x["V"])
        gb.append((f"e{len(gb)}", c, np.vstack(Vs), np.vstack(Fs)))
    # new fixed parts
    dark, alu = S.static_parts()
    gb.append(("housing", (0.14, 0.15, 0.17), *S.cat(dark))); gb.append(("alu", ALU, *S.cat(alu)))
    sc.add_geometry(tm(gb, "base"), node_name="base", geom_name="base")
    for s, sn in ((+1, "l"), (-1, "r")):
        for fb, fn in ((+1, "f"), (-1, "r")):
            nm = f"{fn}{sn}"
            org = np.array([fb * S.XP, 0, 0])
            arm = tm([(n, c, V + org, F) for n, c, V, F in S.arm_meshes(s, fb)], "arm")
            wg = merge(wheel_grp[f"wheel_{nm}"], lambda x: (0.07, 0.07, 0.08) if abs(x["area"] - 35379) < 5 else ORANGE, O, (0, 0, 0))
            wh = tm(wg, "wheel")
            if bump_angle:
                R = trimesh.transformations.rotation_matrix(-fb * bump_angle, [0, 1, 0], point=[fb * S.XP, 0, 0])
                arm.apply_transform(R); wh.apply_transform(R)
            sc.add_geometry(arm, node_name=f"arm_{nm}", geom_name=f"arm_{nm}")
            sc.add_geometry(wh, node_name=f"wheel_{nm}", geom_name=f"wheel_{nm}")
    return sc


VIEWER = """<!doctype html><html><body style="margin:0;background:#f4f5f7"><script type="importmap">{"imports":{"three":"/node_modules/three/build/three.module.js","three/addons/":"/node_modules/three/examples/jsm/"}}</script>
<script type="module">
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
const q=new URLSearchParams(location.search);
const W=+q.get('w')||1400,H=+q.get('h')||900;
const r=new THREE.WebGLRenderer({antialias:true,preserveDrawingBuffer:true});r.setSize(W,H);r.setPixelRatio(1);document.body.appendChild(r.domElement);
r.setClearColor(0xf4f5f7);
const sc=new THREE.Scene();
sc.add(new THREE.HemisphereLight(0xffffff,0x8890a0,1.5));
const d1=new THREE.DirectionalLight(0xffffff,2.2);d1.position.set(1,2,1.5);sc.add(d1);
const d2=new THREE.DirectionalLight(0xffffff,1.0);d2.position.set(-1,-1,-1);sc.add(d2);
const hide=(q.get('hide')||'').split(',').filter(x=>x);
const cam=(q.get('cam')||'0.6,0.6,0.4').split(',').map(Number), tgt=(q.get('tgt')||'0,0,0.03').split(',').map(Number), up=(q.get('up')||'0,0,1').split(',').map(Number);
const ortho=q.get('ortho'); let camera;
const R=(v)=>new THREE.Vector3(v[0],v[2],-v[1]);   // ROS (x fwd, y left, z up) -> three (y up)
if(ortho){const s=+ortho;const a=W/H;camera=new THREE.OrthographicCamera(-s*a,s*a,s,-s,0.01,10);}else camera=new THREE.PerspectiveCamera(+(q.get('fov')||30),W/H,0.01,10);
camera.position.copy(R(cam));camera.up.copy(R(up));camera.lookAt(R(tgt));
new GLTFLoader().load(q.get('glb'),g=>{g.scene.traverse(o=>{if(hide.includes(o.name))o.visible=false; if(o.isMesh){o.geometry.computeVertexNormals();o.material=new THREE.MeshStandardMaterial({vertexColors:true,roughness:0.5,metalness:0.2,flatShading:true,side:THREE.DoubleSide});}});g.scene.rotation.x=-Math.PI/2; sc.add(g.scene);
 const gr=new THREE.GridHelper(0,1);r.render(sc,camera);window.DONE=true;});
</script></body></html>"""


def main():
    ang = 0.26                          # shown full-bump arm angle [rad]
    build(0).export(os.path.join(OUT, "Cavus_wheel_suspension.glb"))
    build(ang).export(os.path.join(OUT, "Cavus_wheel_suspension_bump.glb"))
    web = os.environ.get("RENDER_DIR", "render")
    open(os.path.join(web, "viewer.html"), "w").write(VIEWER)
    for fn in ("Cavus_wheel_suspension.glb", "Cavus_wheel_suspension_bump.glb"):
        os.system(f"cp {OUT}/{fn} {web}/{fn}")
    Handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=web)
    srv = socketserver.TCPServer(("127.0.0.1", 0), Handler); threading.Thread(target=srv.serve_forever, daemon=True).start()
    from playwright.sync_api import sync_playwright
    views = {
        "iso":        dict(glb="Cavus_wheel_suspension.glb", cam="0.62,0.62,0.42", tgt="0,0,0.03", fov=28),
        "iso_bottom": dict(glb="Cavus_wheel_suspension.glb", cam="0.55,0.60,-0.42", tgt="0,0,0.0", fov=28, up="0,0,1"),
        "side_neutral": dict(glb="Cavus_wheel_suspension.glb", cam="0,-1.4,0.0", tgt="0,0,0.02", ortho=0.24, hide="wheel_fr,wheel_rr"),
        "side_bump":  dict(glb="Cavus_wheel_suspension_bump.glb", cam="0,-1.4,0.0", tgt="0,0,0.02", ortho=0.24, hide="wheel_fr,wheel_rr"),
        "arm_detail": dict(glb="Cavus_wheel_suspension.glb", cam="0.33,-0.30,-0.20", tgt="0.08,-0.06,0.0", fov=30, hide="wheel_fr"),
        "bottom":     dict(glb="Cavus_wheel_suspension.glb", cam="0,0,-1.4", tgt="0,0,0", ortho=0.26, up="1,0,0"),
    }
    with sync_playwright() as p:
        b = p.chromium.launch(args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--use-gl=angle"])
        pg = b.new_page(viewport={"width": 1400, "height": 900})
        pg.on("console", lambda m: print("console:", m.text[:200]) if m.type == "error" else None)
        for name, v in views.items():
            qs = "&".join(f"{k}={v[k]}" for k in v)
            pg.goto(f"http://127.0.0.1:{srv.server_address[1]}/viewer.html?{qs}&w=1400&h=900")
            pg.wait_for_function("window.DONE===true", timeout=120000)
            pg.locator("canvas").screenshot(path=os.path.join(OUT, f"{name}.png"))
            print("rendered", name)
        b.close()
    srv.shutdown()


if __name__ == "__main__":
    main()
