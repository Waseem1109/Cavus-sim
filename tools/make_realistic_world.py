#!/usr/bin/env python3
"""Realistic sewer network (German / UK style) for ONE robot at a time.

  python3 tools/make_realistic_world.py     -> worlds/sewer_realistic[_uk]_{wheel,screw}.sdf, worlds/paths/realistic_*.json, models/cavus_pipes/meshes/realistic/*

Route (~59 m, 5 manholes): straight runs, a 25 deg long-radius curve, a 40 deg bend through a manhole channel, an S-curve, smooth sags and
humps (vertical profile), 1.25 m vitrified-clay pipes with socket-joint grooves, an offset joint, a displaced joint, an open joint,
an ovalised pipe, sediment mounds, a protruding lateral connection, root intrusion, debris and a rubble pile.
wheel: DN400, dry with a thin trickle.     screw: DN600, standing sewage (flat water level, deeper in the sags).
"""
import json, math, os, sys
import numpy as np, trimesh

sys.path.insert(0, os.path.dirname(__file__))
import make_world_assets as MWA          # noqa: E402   fbm, write_obj, save, normal_from_height
import generate_worlds as GW             # noqa: E402

PKG = GW.PKG
MESH_DIR = os.path.join(PKG, "models", "cavus_pipes", "meshes", "realistic")
PATH_DIR = os.path.join(PKG, "worlds", "paths")
MSH = GW.MSH + "/realistic"
os.makedirs(MESH_DIR, exist_ok=True); os.makedirs(PATH_DIR, exist_ok=True)

VAR = {
    "wheel": dict(R=0.20, wall=0.115, vs=1.5, Rc=0.62, mound=0.030, water="trickle", step=0.012, spawn_s=3.0),
    "screw": dict(R=0.30, wall=0.15, vs=0.35, Rc=0.80, mound=0.045, water="flat", step=0.018, spawn_s=3.0),
}
CH_S = [0.0, 17.0, 33.0, 45.5, 58.0]                  # manhole centres [m along the route]
LJ = 1.25                                             # pipe length (German Steinzeug 1.25 m, UK 1.2-1.6 m)
Z_PTS = [(-1, 0), (3, 0), (7, -0.015), (11, -0.09), (15, -0.015), (17, 0), (20, 0), (24, 0.05), (28, 0.13), (34, 0.0),
         (36, -0.02), (40, -0.06), (44, 0), (45.5, 0), (50, 0), (53.5, 0.07), (57, 0), (60, 0)]     # axis height [m] (x vs)
SEGS = [("S", 21.0), ("A", 8.0, 25.0), ("S", 32.65), ("A", 1.0, -40.0), ("S", 35.348), ("A", 7.0, 20.0), ("S", 39.29),
        ("A", 7.0, -20.0), ("S", None)]               # ("S", end s) | ("A", radius, +left / -right degrees)
FE = dict(offset_up=6.2, offset_side=52.4, open_joint=54.0, squash=(49.4, 51.8), lateral=29.6, roots=14.2, rubble=50.0,
          mounds=(7.6, 40.2), debris=(4.0, 5.5, 9.5, 12.8, 19.0, 22.0, 35.0, 38.5, 43.0, 56.0))
WATER_Z = GW.WATER_Z
RAD = math.radians


def ease(a, b, u):
    return a + (b - a) * (1 - np.cos(np.pi * u)) / 2


def bump(x):
    x = np.clip(x, 0, 1)
    return np.sin(np.pi * x) ** 2


def noise(s, th):
    return 0.0012 * (np.sin(2.3 * s + 3 * th) + 0.7 * np.sin(5.1 * s - 2 * th + 1.0))


# =============================================================================== route
class Route:
    def __init__(self, v):
        self.v = v; Rc = v["Rc"]; ds = 0.02
        S, X, Y, H = [-(Rc - 0.02)], [0.0], [0.0], [0.0]
        for sg in SEGS:
            if sg[0] == "S":
                end = sg[1] if sg[1] is not None else CH_S[-1] + Rc - 0.02
                n = max(1, int(round((end - S[-1]) / ds))); st = (end - S[-1]) / n
                for _ in range(n):
                    h = H[-1]; S.append(S[-1] + st); X.append(X[-1] + st * math.cos(h)); Y.append(Y[-1] + st * math.sin(h)); H.append(h)
            else:
                Rr, deg = sg[1], sg[2]; L = Rr * RAD(abs(deg)); n = max(2, int(round(L / ds))); st = L / n; sgn = 1 if deg > 0 else -1
                for _ in range(n):
                    h0 = H[-1]; h1 = h0 + sgn * st / Rr; hm = (h0 + h1) / 2
                    S.append(S[-1] + st); X.append(X[-1] + st * math.cos(hm)); Y.append(Y[-1] + st * math.sin(hm)); H.append(h1)
        self.S, self.X, self.Y, self.H = map(np.array, (S, X, Y, H))
        zs = np.array([p[0] for p in Z_PTS], float); zv = np.array([p[1] for p in Z_PTS]) * v["vs"]
        z = np.zeros_like(self.S)
        for i in range(len(zs) - 1):
            m = (self.S >= zs[i]) & (self.S <= zs[i + 1]); u = (self.S[m] - zs[i]) / (zs[i + 1] - zs[i]); z[m] = ease(zv[i], zv[i + 1], u)
        self.Z = z; self.PIT = np.arctan(np.gradient(self.Z, self.S)); self.s0, self.s1 = float(self.S[0]), float(self.S[-1])

    def frame(self, s):
        yaw = float(np.interp(s, self.S, self.H)); pit = float(np.interp(s, self.S, self.PIT))
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pit), math.sin(pit)
        t = np.array([cy * cp, sy * cp, sp]); left = np.array([-sy, cy, 0.0]); up = np.cross(t, left)
        P = np.array([np.interp(s, self.S, self.X), np.interp(s, self.S, self.Y), np.interp(s, self.S, self.Z)])
        return P, t, left, up, yaw, pit

    def cross_s(self, c, rad):
        P = self.frame(c)[0]; d = np.hypot(self.X - P[0], self.Y - P[1]) - rad
        idx = np.where(np.sign(d[:-1]) != np.sign(d[1:]))[0]
        return [float(self.S[i] + (self.S[i + 1] - self.S[i]) * d[i] / (d[i] - d[i + 1])) for i in idx]


# =============================================================================== textures
def clay_textures():
    W = 1024
    for name, base, glossy, wet in (("clay", (0.50, 0.27, 0.12), 0.38, 0.0), ("clay_wet", (0.27, 0.17, 0.09), 0.25, 1.0)):
        g1, g2, g3 = MWA.fbm(W, W, 5, 3, 51 + int(wet)), MWA.fbm(W, W, 3, 8, 52), MWA.fbm(W, W, 2, 2, 53)
        col = np.array(base)[None, None, :] * (0.78 + 0.45 * g1[..., None]) * (0.9 + 0.2 * g2[..., None])
        streak = (MWA.cv2.GaussianBlur(MWA.fbm(W, W, 2, 2, 54), (0, 0), sigmaX=60, sigmaY=3) - 0.5) * 0.5
        col = col * (1 + streak[..., None])
        spk = (MWA.fbm(W, W, 1, 14, 55) > 0.80).astype(np.float32); col *= (1 - 0.35 * spk[..., None])
        if wet:
            st = np.clip((g3 - 0.45) * 2.2, 0, 1); col = col * (1 - 0.35 * st[..., None]) + np.array([0.12, 0.1, 0.05]) * 0.35 * st[..., None]
        h = 0.45 * g1 + 0.25 * g2 + 0.15 * MWA.fbm(W, W, 3, 40, 56)
        rough = np.clip(glossy + 0.35 * g2 - 0.1 * wet * g3, 0.15, 1)
        MWA.save(f"{name}_albedo.png", (np.clip(col, 0, 1) * 255).astype(np.uint8))
        MWA.save(f"{name}_normal.png", MWA.normal_from_height(h, 2.0))
        MWA.save(f"{name}_roughness.png", (rough * 255).astype(np.uint8))


# =============================================================================== mesh helpers
def write_mesh(name, V, F, UV=None, N=None):
    V = np.asarray(V); F = np.asarray(F, dtype=int)
    a = np.linalg.norm(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]), axis=1) / 2
    bad = int((a < 1e-9).sum())
    if bad: F = F[a >= 1e-9]                                  # zero-area triangles crash ode collision (OdeMesh::fillArrays)
    if UV is None: UV = np.zeros((len(V), 2))
    if N is None: N = trimesh.Trimesh(V, F, process=False).vertex_normals          # gz dartsim needs a normal per vertex
    MWA.write_obj(os.path.join(MESH_DIR, name), V, [tuple(f) for f in F], np.asarray(UV), np.asarray(N))


def grid_faces(nr, nc, base=0):
    F = []
    for i in range(nr - 1):
        for j in range(nc - 1):
            a, b, c, d = base + i * nc + j, base + i * nc + j + 1, base + (i + 1) * nc + j + 1, base + (i + 1) * nc + j
            F += [(a, c, b), (a, d, c)]
    return F


def face_normals(V, F):
    V = np.asarray(V); F = np.asarray(F); return np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])


def orient(V, F, want):
    """flip all faces if the majority of face normals disagree with want(centroid) (a unit vector function)"""
    V = np.asarray(V); F = np.asarray(F); n = face_normals(V, F); c = V[F].mean(1)
    score = np.sum(np.einsum("ij,ij->i", n, want(c)))
    return F[:, ::-1] if score < 0 else F


# =============================================================================== pipes
def sections(rt, v):
    """pipe runs between the manhole walls: dict(id, sa, sb, joints[]) ; sa / sb are 4 cm inside the chambers"""
    Rc = v["Rc"]; out = []
    for i in range(len(CH_S) - 1):
        a = [s for s in rt.cross_s(CH_S[i], Rc - 0.04) if s > CH_S[i]][0]
        b = [s for s in rt.cross_s(CH_S[i + 1], Rc - 0.04) if s < CH_S[i + 1]][-1]
        aw = [s for s in rt.cross_s(CH_S[i], Rc) if s > CH_S[i]][0]; bw = [s for s in rt.cross_s(CH_S[i + 1], Rc) if s < CH_S[i + 1]][-1]
        joints = []; j = aw + 0.5
        while j < bw - 0.5:
            joints.append(j); j += LJ
        out.append(dict(id=i, sa=a, sb=b, joints=joints))
    return out


def piece_offsets(secs, v):
    """{(section id, piece index): (lateral, vertical)} - a displaced pipe = two steps (in and out)"""
    offs = {}; k = v["R"] / 0.20
    def piece_after(s):
        for sec in secs:
            if sec["sa"] <= s <= sec["sb"]:
                j = np.array(sec["joints"]); n = int(np.argmin(np.abs(j - s)))
                return sec["id"], n + 1
    sid, p = piece_after(FE["offset_up"]); offs[(sid, p)] = (0.0, v["step"])
    sid, p = piece_after(FE["offset_side"]); offs[(sid, p)] = (0.012 * k, -0.005 * k)
    return offs


def build_pipe(rt, v, secs, offs):
    R = v["R"]; sq0, sq1 = FE["squash"]
    sec_th = {"inv": (-RAD(60), RAD(60)), "al": (RAD(60), math.pi), "ar": (-math.pi, -RAD(60))}
    ths = {k: np.linspace(a, b, max(6, int((b - a) / RAD(4)) + 1)) for k, (a, b) in sec_th.items()}
    th_c = np.linspace(-math.pi, math.pi, 41)
    vis = {k: dict(V=[], UV=[], N=[], F=[]) for k in sec_th}; col = dict(V=[], F=[])
    open_s = FE["open_joint"]

    def ring(s, th, off, groove, sq):
        P, t, left, up, *_ = rt.frame(s)
        r = R + groove + (noise(s, th) if groove is not None else 0)
        lat = r * (1 + sq) * np.sin(th) + off[0]; ver = -r * (1 - sq) * np.cos(th) + off[1]
        return P[None] + lat[:, None] * left[None] + ver[:, None] * up[None], -np.sin(th)[:, None] * left[None] + np.cos(th)[:, None] * up[None]

    for sec in secs:
        edges = [sec["sa"]] + sec["joints"] + [sec["sb"]]; jj = np.array(sec["joints"] + [open_s])
        rows_v = []; rows_c = []
        for pi in range(len(edges) - 1):
            a = edges[pi] + (0.0015 if pi > 0 else 0.0); b = edges[pi + 1] - (0.0015 if pi < len(edges) - 2 else 0.0)
            off = offs.get((sec["id"], pi), (0.0, 0.0)); n = max(2, int(math.ceil((b - a) / 0.25)))
            body = list(np.linspace(a, b, n + 1))
            ss = sorted(set(body + [a + 0.005, a + 0.011, b - 0.011, b - 0.005])); ss = [x for x in ss if a - 1e-9 <= x <= b + 1e-9]
            for s in ss:
                sq = 0.04 * float(bump((s - sq0) / (sq1 - sq0)))
                dj = float(np.min(np.abs(jj[:-1] - s))) if len(jj) > 1 else 1.0
                g = 0.004 * max(0.0, 1 - dj / 0.012)
                if abs(s - open_s) < 0.0125: g = max(g, v["step"] * 1.3 * (1 - abs(s - open_s) / 0.0125))
                rows_v.append((s, {k: ring(s, ths[k], off, g, sq) for k in sec_th}))
            for s in body:
                sq = 0.04 * float(bump((s - sq0) / (sq1 - sq0))); rows_c.append(ring(s, th_c, off, 0.0, sq)[0])
        # visual meshes per sector
        for k in sec_th:
            d = vis[k]; base = len(d["V"]); nth = len(ths[k])
            for s, rr in rows_v:
                pts, nrm = rr[k]
                for j in range(nth):
                    d["V"].append(pts[j]); d["N"].append(nrm[j]); d["UV"].append((s / 1.2, R * (ths[k][j] - sec_th[k][0]) / 1.2))
            d["F"] += grid_faces(len(rows_v), nth, base)
        base = len(col["V"])
        for pts in rows_c:
            col["V"] += list(pts)
        col["F"] += grid_faces(len(rows_c), len(th_c), base)
    return vis, col


# =============================================================================== chambers
def seg_dist(P2, A, B):
    """distance from points P2 (n,2) to the polyline A->B (m,2) (m-1 segments); returns d, index of nearest segment, t"""
    AB = B - A; L2 = np.maximum((AB ** 2).sum(1), 1e-12)
    t = np.clip(((P2[:, None, :] - A[None]) * AB[None]).sum(2) / L2[None], 0, 1)
    Q = A[None] + t[..., None] * AB[None]; d = np.hypot(*(P2[:, None, :] - Q).transpose(2, 0, 1))
    k = d.argmin(1); return d[np.arange(len(P2)), k], k, t[np.arange(len(P2)), k]


def build_chamber(rt, v, ci, sc, nr=46, nph=168, nrow=64):
    R = v["R"]; Rc = v["Rc"]; P, t, left, up, yaw, pit = rt.frame(sc); cx, cy, cz = P
    # path samples near the chamber (for the channel)
    m = (np.hypot(rt.X - cx, rt.Y - cy) < Rc + 0.6)
    A = np.stack([rt.X[m], rt.Y[m]], 1); Zs = rt.Z[m]
    rr = np.linspace(0, Rc, nr); ph = np.linspace(0, 2 * math.pi, nph, endpoint=False)
    RR, PH = np.meshgrid(rr, ph, indexing="ij"); X = cx + RR * np.cos(PH); Y = cy + RR * np.sin(PH)
    d, k, tt = seg_dist(np.stack([X.ravel(), Y.ravel()], 1), A[:-1], A[1:])
    zc = (Zs[:-1][k] * (1 - tt) + Zs[1:][k] * tt)
    z = np.where(d < R, zc - np.sqrt(np.maximum(R * R - d * d, 0)), zc + np.minimum(0.28 * (d - R), 0.13)).reshape(nr, nph)
    fl = np.stack([X, Y, z], -1).reshape(-1, 3); F = []
    for i in range(nr - 1):
        for j in range(nph):
            j2 = (j + 1) % nph; a, b, c, e = i * nph + j, i * nph + j2, (i + 1) * nph + j2, (i + 1) * nph + j
            F += [(a, b, c), (a, c, e)]
    F = orient(fl, F, lambda c: np.tile([0, 0, 1.0], (len(c), 1)))
    floor = dict(V=fl, F=F, UV=np.stack([(fl[:, 0] - cx) / 0.9, (fl[:, 1] - cy) / 0.9], 1))
    # wall: columns follow the floor edge height, rows rise to z_top; quads inside a pipe opening are removed
    edge_z = z[-1, :]; ztop = cz + 2.3
    phc = np.linspace(0, 2 * math.pi, nph, endpoint=False)
    rows = np.linspace(0, 1, nrow)
    W = np.zeros((nrow, nph, 3))
    for i, u in enumerate(rows):
        zz = edge_z + (ztop - edge_z) * u
        W[i, :, 0] = cx + Rc * np.cos(phc); W[i, :, 1] = cy + Rc * np.sin(phc); W[i, :, 2] = zz
    crossings = []
    for s in rt.cross_s(sc, Rc):
        Pw, tw, *_ = rt.frame(s); out = tw if s > sc else -tw; crossings.append((Pw, tw, out))
    Fw = []
    for i in range(nrow - 1):
        for j in range(nph):
            j2 = (j + 1) % nph; a, b, c, e = i * nph + j, i * nph + j2, (i + 1) * nph + j2, (i + 1) * nph + j
            q = (W[i, j] + W[i, j2] + W[i + 1, j2] + W[i + 1, j]) / 4; hole = False
            for Pw, tw, out in crossings:
                rel = q - Pw; ax = rel @ tw; rad = np.linalg.norm(rel - ax * tw)
                if rad < R + 0.012 and abs(ax) < 0.2: hole = True
            if not hole: Fw += [(a, b, c), (a, c, e)]
    wv = W.reshape(-1, 3)
    Fw = orient(wv, Fw, lambda c: -(c - np.array([cx, cy, 0])) * np.array([1, 1, 0]))
    wall = dict(V=wv, F=Fw, UV=np.stack([np.tile(phc * Rc / 0.9, nrow), (wv[:, 2] - cz) / 0.6], 1))
    # neck + cover
    neck_rows = [(ztop, Rc), (ztop + 0.55, 0.33), (ztop + 1.4, 0.33)]
    NV = []; NF = []
    for zz, rad in neck_rows:
        for j in range(nph): NV.append((cx + rad * math.cos(phc[j]), cy + rad * math.sin(phc[j]), zz))
    for i in range(len(neck_rows) - 1):
        for j in range(nph):
            j2 = (j + 1) % nph; NF += [(i * nph + j, i * nph + j2, (i + 1) * nph + j2), (i * nph + j, (i + 1) * nph + j2, (i + 1) * nph + j)]
    NV = np.array(NV); NF = orient(NV, NF, lambda c: -(c - np.array([cx, cy, 0])) * np.array([1, 1, 0]))
    neck = dict(V=NV, F=NF, UV=np.stack([np.tile(phc * Rc / 0.9, 3), (NV[:, 2] - cz) / 0.6], 1))
    # collars around the pipe openings (hide the cut-out jaggies): flat annulus R .. R+0.05 on the wall, normal into the chamber
    CV = []; CF = []
    for Pw, tw, out in crossings:
        l = np.cross(np.array([0, 0, 1.0]), tw); l /= np.linalg.norm(l); u = np.cross(tw, l); base = len(CV)
        for a in np.linspace(0, 2 * math.pi, 49)[:-1]:
            for rad in (R - 0.004, R + 0.05):
                CV.append(Pw - out * 0.01 + rad * (math.cos(a) * l + math.sin(a) * u))
        n = 48
        for j in range(n):
            j2 = (j + 1) % n; CF += [(base + 2 * j, base + 2 * j + 1, base + 2 * j2 + 1), (base + 2 * j, base + 2 * j2 + 1, base + 2 * j2)]
    if CV:
        CV = np.array(CV); CF = orient(CV, CF, lambda c: np.tile(-crossings[0][2], (len(c), 1)) * 0 + (np.array([cx, cy, cz]) - c) * np.array([1, 1, 0]))
    collar = dict(V=np.array(CV).reshape(-1, 3), F=CF, UV=np.zeros((len(CV), 2))) if len(CV) else None
    # step irons (visual boxes on the wall, opposite side of the first opening)
    return dict(floor=floor, wall=wall, neck=neck, collar=collar, center=(cx, cy, cz), ztop=ztop, crossings=[(Pw.tolist(), tw.tolist()) for Pw, tw, _ in crossings])


# =============================================================================== sediment, water, defects
def sediment(rt, v, s0, s1, hmax, seed):
    R = v["R"]; r = np.random.default_rng(seed); ss = np.linspace(s0, s1, int((s1 - s0) / 0.05) + 1); nx = 17; V = []; F = []
    ph = r.uniform(0, 6.28, 3)
    for s in ss:
        u = (s - s0) / (s1 - s0); h = hmax * float(min(1.0, 3.0 * bump(u / 1.0) / 1.0 + 0.0)) if False else hmax * float(np.sin(np.pi * u) ** 0.7)
        P, t, left, up, *_ = rt.frame(s); a = math.sqrt(max(R * R - (R - h) ** 2, 1e-8))
        for i in range(nx):
            y = a * (2 * i / (nx - 1) - 1); rip = 0.004 * math.sin(40 * s + ph[0] + 9 * y) * math.sin(3 * y / R + ph[1]) * float(np.sin(np.pi * u))
            V.append(P + left * y + up * (-R + h + rip - 0.0005))
    F = grid_faces(len(ss), nx); V = np.array(V)
    F = orient(V, F, lambda c: np.tile([0, 0, 1.0], (len(c), 1)))
    return V, F


def water_mesh(rt, v):
    R = v["R"]; V = []; UV = []; F = []; ss = np.arange(rt.s0, rt.s1, 0.1); nx = 5; rows = 0
    if v["water"] == "trickle":
        h = 0.012; a = math.sqrt(R * R - (R - h) ** 2)
    for s in ss:
        P, t, left, up, *_ = rt.frame(s)
        if v["water"] == "trickle":
            pts = [P + left * (a * (2 * i / (nx - 1) - 1)) + up * (-R + h) for i in range(nx)]
        else:
            h0 = P[2] - WATER_Z
            if h0 >= R - 0.012: pts = [np.array([P[0], P[1], WATER_Z])] * nx
            else:
                a2 = math.sqrt(max(R * R - h0 * h0, 0)) - 0.002
                pts = [np.array([P[0], P[1], WATER_Z]) + left * (a2 * (2 * i / (nx - 1) - 1)) for i in range(nx)]
        for i, p in enumerate(pts): V.append(p); UV.append((s / 1.0, (i / (nx - 1) - 0.5) * 0.6 / 1.0))
        rows += 1
    F = grid_faces(rows, nx); F2 = [(f[0], f[2], f[1]) for f in F]
    return np.array(V), F + F2, np.array(UV)


def roots_mesh(rt, v, s, seed=5):
    R = v["R"]; r = np.random.default_rng(seed); parts = []
    P, t, left, up, *_ = rt.frame(s)
    for k in range(16):
        th = r.uniform(-0.7, 0.9) + math.pi  # around the crown (theta from invert ~ pi)
        y0 = R * math.sin(th); z0 = -R * math.cos(th)
        pos = P + left * (y0 + r.uniform(-0.01, 0.01)) + up * z0 + t * r.uniform(-0.02, 0.02)
        L = r.uniform(0.05, 0.16) * (R / 0.2); n = 4; rad = r.uniform(0.0022, 0.0045)
        d = -(left * math.sin(th) - up * math.cos(th)); p = pos.copy()
        for i in range(n):
            d = d + r.normal(0, 0.35, 3) * 0.5 + np.array([0, 0, -0.35]); d /= np.linalg.norm(d); nx = p + d * (L / n)
            seg = trimesh.creation.cylinder(radius=rad * (1 - i / (n + 1)), segment=[p, nx], sections=6); parts.append(seg); p = nx
    m = trimesh.util.concatenate(parts); return m.vertices, m.faces


def sdf_pose(p):
    return " ".join(f"{x:.5g}" for x in p)


def euler_from_dir(d):
    """rpy that turns the z axis of a cylinder into direction d"""
    d = np.asarray(d, float) / np.linalg.norm(d); z = np.array([0, 0, 1.0]); ax = np.cross(z, d)
    if np.linalg.norm(ax) < 1e-9: return (0, 0, 0)
    ang = math.acos(max(-1, min(1, z @ d))); M = trimesh.transformations.rotation_matrix(ang, ax)
    return trimesh.transformations.euler_from_matrix(M, "sxyz")


# =============================================================================== assembly
def cat_meshes(items):
    V, F, UV = [], [], []; off = 0
    for it in items:
        if it is None: continue
        V.append(np.asarray(it["V"])); F.append(np.asarray(it["F"]) + off); UV.append(np.asarray(it["UV"])); off += len(it["V"])
    return np.vstack(V), np.vstack(F), np.vstack(UV)


def mesh_vis(name, uri, mat, extra=""):
    return f"      <visual name=\"{name}\"><geometry><mesh><uri>{uri}</uri></mesh></geometry>{mat}{extra}</visual>\n"


def mesh_col(name, uri, mu=0.9):
    return (f"      <collision name=\"{name}\"><geometry><mesh><uri>{uri}</uri></mesh></geometry>"
            f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>\n")


def place_items(rt, v, kind_s, bounds, rng):
    """garbage items conforming to the invert (or floating for the screw variant); returns <link> strings"""
    R = v["R"]; out = []; idx = 0

    def add(kind, s, y, yaw, floating=False, lift=0.0):
        nonlocal idx
        P, t, left, up, pyaw, pit = rt.frame(s)
        (x0, y0, z0), (x1, y1, z1) = bounds[kind]; colr, met = GW.GARBAGE_COLOR[kind]
        zc = (-math.sqrt(R * R - y * y) - 0.002 + lift)
        pos = P + left * y + up * zc
        if floating: pos = np.array([pos[0], pos[1], WATER_Z - 0.004])
        c = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2); sz = (x1 - x0, y1 - y0, max(z1 - z0, 0.004))
        mat = (f"<material><diffuse>{GW.f(colr)}</diffuse><ambient>{GW.f([c_ * 0.6 for c_ in colr[:3]])} 1</ambient><specular>0.2 0.2 0.2 1</specular>"
               f"<pbr><metal><roughness>0.75</roughness><metalness>{met}</metalness></metal></pbr></material>")
        o = (f"    <link name=\"g{idx:03d}_{kind}\">\n      <pose>{sdf_pose((*pos, 0, -pit if not floating else 0, pyaw + yaw))}</pose>\n"
             f"      <visual name=\"v\"><geometry><mesh><uri>{GW.MSH}/garbage/{kind}.obj</uri></mesh></geometry>{mat}</visual>\n"
             + ("" if floating else f"      <collision name=\"c\"><pose>{GW.f(c)} 0 0 0</pose><geometry><box><size>{GW.f(sz)}</size></box></geometry></collision>\n")
             + "    </link>\n")                                      # floating litter is visual only: real floaters are pushed aside by the drums
        idx += 1; out.append(o)
    return add, out


def build_variant(variant, style_list=("de", "uk")):
    v = VAR[variant]; R = v["R"]; rt = Route(v); k = R / 0.20
    secs = sections(rt, v); offs = piece_offsets(secs, v)
    vis, col = build_pipe(rt, v, secs, offs)
    pre = f"{variant}_"
    for key in vis:
        d = vis[key]; write_mesh(f"{pre}pipe_{key}.obj", d["V"], d["F"], d["UV"], d["N"])
    write_mesh(f"{pre}pipe_col.obj", col["V"], col["F"])
    # chambers
    chs = []; chc = []
    for i, sc in enumerate(CH_S):
        chs.append(build_chamber(rt, v, i, sc)); chc.append(build_chamber(rt, v, i, sc, nr=30, nph=96, nrow=10))
    for part in ("floor", "wall", "neck", "collar"):
        V, F, UV = cat_meshes([c[part] for c in chs]); write_mesh(f"{pre}ch_{part}.obj", V, F, UV)
    cV, cF, _ = cat_meshes([c["floor"] for c in chc] + [c["wall"] for c in chc]); write_mesh(f"{pre}ch_col.obj", cV, cF)
    # sediment
    sed = []
    for i, sm in enumerate(FE["mounds"]):
        h = v["mound"] * (1.0 if i == 0 else 1.5)
        V, F = sediment(rt, v, sm - 0.9, sm + 0.9, h, 7 + i); sed.append(dict(V=V, F=F, UV=np.zeros((len(V), 2))))
    V, F, _ = cat_meshes(sed); write_mesh(f"{pre}sediment.obj", V, F)
    # water
    wv, wf, wuv = water_mesh(rt, v); write_mesh(f"{pre}water.obj", wv, wf, wuv)
    # roots
    rv, rf = roots_mesh(rt, v, FE["roots"]); write_mesh(f"{pre}roots.obj", rv, rf)
    # centre line json for the drivers
    sp = np.arange(rt.s0, rt.s1, 0.05)
    P = np.array([rt.frame(s)[0] for s in sp]); yaw = np.array([rt.frame(s)[4] for s in sp]); pit = np.array([rt.frame(s)[5] for s in sp])
    smin, smax = 0.5, CH_S[-1] - 0.5
    json.dump(dict(variant=variant, R=R, s=sp.round(3).tolist(), x=P[:, 0].round(4).tolist(), y=P[:, 1].round(4).tolist(), z=P[:, 2].round(4).tolist(),
                   yaw=yaw.round(5).tolist(), pitch=pit.round(5).tolist(), s_min=smin, s_max=smax, chambers=CH_S, features=FE,
                   max_slope_deg=float(np.degrees(np.abs(pit).max()))), open(os.path.join(PATH_DIR, f"realistic_{variant}.json"), "w"))
    # defects: lateral stub, step irons, lights
    stub = ""
    P0, t0, l0, u0, *_ = rt.frame(FE["lateral"]); th = RAD(70); rad = np.sin(th) * l0 - np.cos(th) * u0
    rc = R + 0.06 * k
    stub += (f"    <link name=\"lateral_stub\"><pose>{sdf_pose((*(P0 + rad * rc), *euler_from_dir(rad)))}</pose>\n"
             f"      <visual name=\"v\"><geometry><cylinder><radius>{0.05 * k:.3f}</radius><length>{0.18 * k:.3f}</length></cylinder></geometry>{{CLAY}}</visual>\n"
             f"      <visual name=\"mouth\"><pose>0 0 {-0.09 * k + 0.002:.4f} 0 0 0</pose><geometry><cylinder><radius>{0.043 * k:.3f}</radius><length>0.004</length></cylinder></geometry>"
             f"<material><diffuse>0.03 0.03 0.03 1</diffuse><ambient>0.02 0.02 0.02 1</ambient></material></visual>\n"
             f"      <collision name=\"c\"><geometry><cylinder><radius>{0.05 * k:.3f}</radius><length>{0.18 * k:.3f}</length></cylinder></geometry></collision>\n    </link>\n")
    irons = ""; lights = ""
    for i, c in enumerate(chs):
        cx, cy, cz = c["center"]
        # step irons on the wall opposite the first opening
        P1, t1 = np.array(c["crossings"][0][0]), np.array(c["crossings"][0][1])
        dirw = -(P1 - np.array([cx, cy, cz])) * np.array([1, 1, 0]); dirw /= np.linalg.norm(dirw)
        yaw_w = math.atan2(dirw[1], dirw[0]); n = 0
        for zz in np.arange(cz + 0.55, c["ztop"] - 0.1, 0.3):
            irons += (f"      <visual name=\"iron{i}_{n}\"><pose>{sdf_pose((cx + dirw[0] * (VAR[variant]['Rc'] - 0.02), cy + dirw[1] * (VAR[variant]['Rc'] - 0.02), zz, 0, 0, yaw_w))}</pose>"
                      f"<geometry><box><size>0.05 0.30 0.025</size></box></geometry><material><diffuse>0.15 0.15 0.16 1</diffuse><ambient>0.1 0.1 0.1 1</ambient>"
                      f"<pbr><metal><roughness>0.5</roughness><metalness>0.8</metalness></metal></pbr></material></visual>\n"); n += 1
        irons += (f"      <visual name=\"lid{i}\"><pose>{sdf_pose((cx, cy, c['ztop'] + 1.42, 0, 0, 0))}</pose><geometry><cylinder><radius>0.38</radius><length>0.05</length></cylinder></geometry>"
                  f"<material><diffuse>0.08 0.08 0.08 1</diffuse><ambient>0.05 0.05 0.05 1</ambient></material></visual>\n")
        lights += (f"    <light type=\"point\" name=\"mh{i}_light\"><pose>{sdf_pose((cx, cy, cz + 1.0, 0, 0, 0))}</pose><cast_shadows>false</cast_shadows>"
                   f"<diffuse>0.9 0.8 0.6 1</diffuse><specular>0.1 0.1 0.1 1</specular><attenuation><range>5</range><constant>0.5</constant><linear>0.25</linear><quadratic>0.05</quadratic></attenuation></light>\n")
    # garbage / rubble
    bounds = json.load(open(os.path.join(PKG, "tools", "garbage_bounds.json"))); rng = np.random.default_rng(11 if variant == "wheel" else 12)
    add, gl = place_items(rt, v, None, bounds, rng)
    for i, s in enumerate(FE["debris"]):
        if variant == "screw" and i % 2 == 0:
            add(GW.FLOATERS[rng.integers(len(GW.FLOATERS))], s, rng.uniform(-0.2, 0.2), rng.uniform(0, 6.28), floating=True)
        else:
            kinds = GW.DRY if variant == "wheel" else GW.SINKERS
            add(kinds[rng.integers(len(kinds))], s, rng.uniform(-0.11, 0.11) * k, rng.uniform(0, 6.28))
    for i in range(9):                                        # rubble pile (fallen brickwork), partly stacked
        add(["brick0", "brick1", "brick2", "stone0", "stone1", "stone2"][i % 6], FE["rubble"] + rng.uniform(-0.45, 0.45), rng.uniform(-0.09, 0.09) * k,
            rng.uniform(0, 6.28), lift=0.03 if i >= 6 else 0.0)
    return dict(rt=rt, v=v, secs=secs, offs=offs, stub=stub, irons=irons, lights=lights, garbage="".join(gl), chs=chs)


def make_world(variant, style, B):
    v, rt = B["v"], B["rt"]; R = v["R"]; pre = f"{variant}_"
    CLAY = GW.pbr("clay_albedo.png", "clay_normal.png", "clay_roughness.png")
    CLAYW = GW.pbr("clay_wet_albedo.png", "clay_wet_normal.png", "clay_wet_roughness.png")
    mats = dict(inv=CLAYW if style == "de" else GW.CEMENT, al=CLAY if style == "de" else GW.BRICK, ar=CLAY if style == "de" else GW.BRICK)
    wall_mat = GW.CEMENT if style == "de" else GW.BRICK
    SED = ("<material><diffuse>0.22 0.17 0.10 1</diffuse><ambient>0.16 0.12 0.07 1</ambient><specular>0.05 0.05 0.05 1</specular>"
           "<pbr><metal><roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr></material>")
    ROOT = "<material><diffuse>0.55 0.45 0.32 1</diffuse><ambient>0.35 0.28 0.2 1</ambient><pbr><metal><roughness>0.85</roughness><metalness>0.0</metalness></metal></pbr></material>"
    head = GW.build("screw" if variant == "screw" else "wheel", False)
    head = head[:head.index("    <model name=\"ground\">")]
    P3 = rt.frame(v["spawn_s"])
    import re
    cam = (P3[0][0] - 5.0, P3[0][1] + 0.0, 2.6)
    head = re.sub(r"<camera_pose>[^<]*</camera_pose>", f"<camera_pose>{cam[0]:.2f} {cam[1]:.2f} {cam[2]:.2f} 0 0.45 0</camera_pose>", head)
    zmin = float(rt.Z.min()) - R - 0.6; X0, X1 = rt.X.min() - 6, rt.X.max() + 6; Y0, Y1 = rt.Y.min() - 6, rt.Y.max() + 6
    w = head
    w += (f"    <model name=\"ground\"><static>true</static><link name=\"l\">\n"
          f"      <visual name=\"v\"><pose>{(X0 + X1) / 2:.2f} {(Y0 + Y1) / 2:.2f} {zmin:.3f} 0 0 0</pose><geometry><box><size>{X1 - X0:.1f} {Y1 - Y0:.1f} 0.02</size></box></geometry>{GW.SOIL}</visual>\n"
          f"      <collision name=\"c\"><pose>{(X0 + X1) / 2:.2f} {(Y0 + Y1) / 2:.2f} {zmin - 0.01:.3f} 0 0 0</pose><geometry><box><size>{X1 - X0:.1f} {Y1 - Y0:.1f} 0.02</size></box></geometry></collision>\n"
          f"    </link></model>\n")
    w += "    <model name=\"network\">\n      <static>true</static>\n      <link name=\"net\">\n"
    for key in ("inv", "al", "ar"):
        w += mesh_vis(f"pipe_{key}", f"{MSH}/{pre}pipe_{key}.obj", mats[key])
    w += mesh_vis("ch_floor", f"{MSH}/{pre}ch_floor.obj", GW.CEMENT)
    w += mesh_vis("ch_wall", f"{MSH}/{pre}ch_wall.obj", wall_mat)
    w += mesh_vis("ch_neck", f"{MSH}/{pre}ch_neck.obj", wall_mat)
    w += mesh_vis("ch_collar", f"{MSH}/{pre}ch_collar.obj", GW.CEMENT)
    w += mesh_vis("sediment", f"{MSH}/{pre}sediment.obj", SED)
    w += mesh_vis("roots", f"{MSH}/{pre}roots.obj", ROOT)
    w += B["irons"]
    w += mesh_col("pipe", f"{MSH}/{pre}pipe_col.obj") + mesh_col("chambers", f"{MSH}/{pre}ch_col.obj") + mesh_col("sediment", f"{MSH}/{pre}sediment.obj", 0.7)
    w += "      </link>\n"
    w += B["stub"].replace("{CLAY}", CLAY)
    w += f"      <link name=\"water\"><visual name=\"water\"><geometry><mesh><uri>{MSH}/{pre}water.obj</uri></mesh></geometry>{GW.WATER}<transparency>{0.65 if variant == 'screw' else 0.45}</transparency></visual></link>\n"
    w += "    </model>\n"
    w += "    <model name=\"garbage\">\n      <static>true</static>\n" + B["garbage"] + "    </model>\n"
    w += B["lights"]
    sp = rt.frame(v["spawn_s"]); P, yaw, pit = sp[0], sp[4], sp[5]
    if variant == "wheel":
        w += f"    <include><uri>model://cavus_wheel</uri><name>cavus_wheel</name><pose>{sdf_pose((P[0], P[1], P[2] - R + 0.088, 0, -pit, yaw))}</pose></include>\n"
    else:
        w += f"    <include><uri>model://cavus_screw</uri><name>cavus_screw</name><pose>{sdf_pose((P[0], P[1], -0.14, 0, 0, yaw))}</pose></include>\n"
    w += "  </world>\n</sdf>\n"
    name = f"sewer_realistic{'_uk' if style == 'uk' else ''}_{variant}.sdf"
    open(os.path.join(PKG, "worlds", name), "w").write(w); return name


if __name__ == "__main__":
    only = sys.argv[1:] or ["wheel", "screw"]
    if "--tex" in only or not os.path.exists(os.path.join(GW.TEX.replace("model://", PKG + "/models/") if False else os.path.join(PKG, "models", "cavus_pipes", "textures", "clay_albedo.png"))):
        clay_textures(); only = [o for o in only if o != "--tex"] or ["wheel", "screw"]
    for var in only:
        B = build_variant(var)
        for style in ("de", "uk"):
            print("wrote", make_world(var, style, B))
        print(var, "max slope %.1f deg" % np.degrees(np.abs(B["rt"].PIT).max()), "route length %.1f m" % (B["rt"].s1 - B["rt"].s0))
