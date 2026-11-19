#!/usr/bin/env python3
"""Procedural sewer-pipe assets for Gazebo: brick + cement textures (albedo / normal / roughness),
pipe meshes (visual and collision), water surface, garbage meshes.   Run once, output goes to models/cavus_pipes."""
import os, sys, math
import numpy as np, cv2, trimesh

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(PKG, "models", "cavus_pipes")
TEX = os.path.join(OUT, "textures"); MSH = os.path.join(OUT, "meshes")
for d in (TEX, MSH, os.path.join(MSH, "garbage")):
    os.makedirs(d, exist_ok=True)
rng = np.random.default_rng(42)


# ---------------------------------------------------------------- texture helpers
def fbm(h, w, octaves=5, base=4, seed=0):
    """tileable fractal noise 0..1 (wrap-around gaussian blur of white noise)"""
    r = np.random.default_rng(seed)
    out = np.zeros((h, w), np.float32); amp = 1.0; tot = 0
    for o in range(octaves):
        n = r.standard_normal((h, w)).astype(np.float32)
        k = int(max(3, (min(h, w) / (base * 2 ** o)) // 2 * 2 + 1))
        pad = k
        n = np.pad(n, pad, mode="wrap")
        n = cv2.GaussianBlur(n, (k, k), 0)[pad:-pad, pad:-pad]
        n = (n - n.mean()) / (n.std() + 1e-6)
        out += amp * n; tot += amp; amp *= 0.55
    out /= tot
    return (out - out.min()) / (out.max() - out.min())


def normal_from_height(hmap, strength=2.0):
    hm = hmap.astype(np.float32)
    dx = np.roll(hm, -1, 1) - np.roll(hm, 1, 1)
    dy = np.roll(hm, -1, 0) - np.roll(hm, 1, 0)
    n = np.dstack([-dx * strength, dy * strength, np.ones_like(hm)])
    n /= np.linalg.norm(n, axis=2, keepdims=True)
    return ((n * 0.5 + 0.5) * 255).astype(np.uint8)          # RGB


def save(name, rgb):
    cv2.imwrite(os.path.join(TEX, name), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if rgb.ndim == 3 else rgb)


# ---------------------------------------------------------------- brick texture (running bond, 4 bricks x 8 courses)
def make_brick():
    W, H = 2048, 1536                     # one tile = 0.90 m x 0.60 m  (brick 215 x 65 + 10 mm joints)
    nb, nc = 4, 8
    bw, bh = W / nb, H / nc
    mortar_w = int(10 / 900 * W)
    height = np.zeros((H, W), np.float32); alb = np.zeros((H, W, 3), np.float32); rough = np.full((H, W), 0.85, np.float32)
    grain = fbm(H, W, 6, 3, 1); big = fbm(H, W, 3, 2, 2)
    mort_col = np.array([0.55, 0.53, 0.48])
    alb[:] = mort_col * (0.85 + 0.3 * grain[..., None])
    height[:] = 0.0
    yy, xx = np.mgrid[0:H, 0:W]
    for c in range(nc):
        off = (c % 2) * bw / 2
        for b in range(nb + 1):
            x0 = int(b * bw + off - bw) + mortar_w // 2 + int(bw)
            x1 = int(x0 + bw - mortar_w); y0 = int(c * bh + mortar_w // 2); y1 = int((c + 1) * bh - mortar_w // 2)
            tone = rng.uniform(0, 1)
            base = np.array([0.52, 0.22, 0.15]) * (0.75 + 0.5 * tone) + np.array([0.06, 0.04, 0.0]) * rng.uniform(-1, 1)
            if rng.random() < 0.12: base = np.array([0.30, 0.17, 0.12]) * (0.8 + 0.4 * tone)       # dark burnt brick
            if rng.random() < 0.08: base = np.array([0.62, 0.40, 0.25])                              # pale brick
            for xs in (0, -W, W):
                a0, a1 = max(0, x0 + xs), min(W, x1 + xs)
                if a1 <= a0: continue
                sl = (slice(y0, y1), slice(a0, a1))
                tex = 0.8 + 0.4 * grain[sl]
                alb[sl] = base[None, None, :] * tex[..., None]
                height[sl] = 0.55 + 0.25 * grain[sl] + 0.1 * rng.uniform(-1, 1)
                rough[sl] = 0.7 + 0.25 * grain[sl]
    # soot / damp streaks, efflorescence
    streak = cv2.GaussianBlur(fbm(H, W, 2, 2, 5), (0, 0), sigmaX=40, sigmaY=4)
    streak = (streak - streak.min()) / (streak.max() - streak.min())
    alb *= (0.65 + 0.35 * (1 - 0.6 * streak))[..., None]
    white = np.clip((big - 0.72) * 5, 0, 1) * 0.35
    alb = alb * (1 - white[..., None]) + np.array([0.8, 0.78, 0.7]) * white[..., None]
    fine = fbm(H, W, 3, 40, 7); fine2 = fbm(H, W, 2, 90, 8)
    brick_mask = (height > 0.2).astype(np.float32)
    alb *= (1 - brick_mask[..., None] * 0.35 * (fine[..., None] - 0.5) * 2)
    pits = (fine2 > 0.86).astype(np.float32)
    alb *= (1 - 0.45 * pits[..., None] * brick_mask[..., None])
    # darker edges / chipped arrises
    edge = cv2.GaussianBlur(brick_mask, (0, 0), 6); alb *= (0.75 + 0.25 * edge)[..., None]
    height += 0.15 * big + 0.35 * fine * brick_mask - 0.25 * pits
    return np.clip(alb, 0, 1), height, rough


def make_cement():
    W = H = 1536                         # 1.2 m x 1.2 m tile
    g1, g2, g3 = fbm(H, W, 6, 3, 11), fbm(H, W, 4, 6, 12), fbm(H, W, 2, 2, 13)
    col = np.array([0.52, 0.52, 0.50])
    alb = col[None, None, :] * (0.78 + 0.4 * g1[..., None]) * (0.85 + 0.3 * g2[..., None])
    # shuttering lines + aggregate speckle
    speck = (fbm(H, W, 1, 12, 14) > 0.78).astype(np.float32)
    alb *= (1 - 0.25 * speck[..., None])
    height = 0.5 * g1 + 0.3 * g2 + 0.25 * fbm(H, W, 3, 60, 15)
    # cracks (random walks)
    crack = np.zeros((H, W), np.uint8)
    for _ in range(5):
        x, y = int(rng.integers(300, W - 300)), int(rng.integers(300, H - 300)); a = rng.uniform(0, 2 * math.pi)
        for _ in range(90):
            a += rng.normal(0, 0.3); nx, ny = int(x + 7 * math.cos(a)), int(y + 7 * math.sin(a))
            if not (20 < nx < W - 20 and 20 < ny < H - 20): break
            cv2.line(crack, (x, y), (nx, ny), 255, 1); x, y = nx, ny
    crack = cv2.GaussianBlur(crack, (0, 0), 1.2).astype(np.float32) / 255
    alb *= (1 - 0.7 * crack[..., None]); height -= 0.6 * crack
    # damp / sludge staining
    stain = np.clip((g3 - 0.55) * 3, 0, 1)
    alb = alb * (1 - 0.55 * stain[..., None]) + np.array([0.20, 0.16, 0.09]) * (0.55 * stain[..., None])
    rough = np.clip(0.75 + 0.2 * g1 - 0.35 * stain, 0.2, 1.0)
    return np.clip(alb, 0, 1), height, rough


def textures():
    a, h, r = make_brick()
    save("brick_albedo.png", (a * 255).astype(np.uint8)); save("brick_normal.png", normal_from_height(h, 7.0)); save("brick_roughness.png", (r * 255).astype(np.uint8))
    a, h, r = make_cement()
    save("cement_albedo.png", (a * 255).astype(np.uint8)); save("cement_normal.png", normal_from_height(h, 5.0)); save("cement_roughness.png", (r * 255).astype(np.uint8))
    # water: murky brown, ripples (normal only)
    w = fbm(512, 512, 5, 3, 21); save("water_normal.png", normal_from_height(w, 6.0))
    # ground (soil)
    s = fbm(512, 512, 5, 4, 22); sa = np.dstack([0.30 + 0.12 * s, 0.22 + 0.09 * s, 0.14 + 0.06 * s]); save("soil_albedo.png", (np.clip(sa, 0, 1) * 255).astype(np.uint8))


# ---------------------------------------------------------------- pipe meshes
def write_obj(path, V, F, UV=None, N=None):
    with open(path, "w") as f:
        for v in V: f.write(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}\n")
        if UV is not None:
            for t in UV: f.write(f"vt {t[0]:.5f} {t[1]:.5f}\n")
        if N is not None:
            for n in N: f.write(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n")
        for t in F:
            if UV is not None and N is not None: f.write("f " + " ".join(f"{i+1}/{i+1}/{i+1}" for i in t) + "\n")
            elif UV is not None: f.write("f " + " ".join(f"{i+1}/{i+1}" for i in t) + "\n")
            else: f.write("f " + " ".join(str(i + 1) for i in t) + "\n")


def tube_surface(R, L, th0, th1, nth, xs, relief=None, uvscale=(0.9, 0.6)):
    """inner surface of a pipe (axis = x), angle theta measured from +z (top) ... here theta from the invert:
    theta=0 -> bottom (-z).  returns V,F,UV,N.  relief(x,theta)-> radial displacement (m, positive = into the wall)"""
    ths = np.linspace(th0, th1, nth)
    V, UV, N = [], [], []
    for x in xs:
        for t in ths:
            d = relief(x, t) if relief else 0.0
            r = R + d
            y, z = r * math.sin(t), -r * math.cos(t)
            V.append((x, y, z)); UV.append((x / uvscale[0], R * (t - th0) / uvscale[1]))
            N.append((0, -math.sin(t), math.cos(t)))
    F = []
    nx = len(xs)
    for i in range(nx - 1):
        for j in range(nth - 1):
            a, b, c, d = i * nth + j, i * nth + j + 1, (i + 1) * nth + j + 1, (i + 1) * nth + j
            F += [(a, c, b), (a, d, c)]       # facing inward
    return np.array(V), F, UV, N


def pipe_assets(name, R, wall, L, seed):
    """visual: cement invert (|theta| < 55 deg from bottom), brick arch above; outer shell; end caps; collision."""
    r = np.random.default_rng(seed)
    joints = np.arange(-L / 2 + 1.2, L / 2, 1.2)
    xs = np.unique(np.round(np.concatenate([np.linspace(-L / 2, L / 2, int(L / 0.15) + 1), (joints[:, None] + np.array([-0.012, -0.006, 0.006, 0.012])).ravel()]), 4))
    low = fbm(64, 256, 3, 3, seed)                            # low-frequency unevenness
    def relief(x, t):
        g = min(abs(((x + L / 2) % 1.2)), abs(1.2 - ((x + L / 2) % 1.2)))
        d = 0.0
        if g < 0.012: d += 0.0045 * (1 - g / 0.012)          # mortar groove at pipe joints
        ix = int((x + L / 2) / L * 255) % 256; it = int((t % math.pi) / math.pi * 63)
        return d + 0.004 * (low[it, ix] - 0.5)
    th_c = math.radians(60)
    sections = {"cement": (-th_c, th_c), "brick_r": (th_c, math.pi), "brick_l": (-math.pi, -th_c)}
    # cement invert: theta in [-60,60]; brick: the two remaining arcs (use theta from -180..-60 and 60..180)
    for nm, (a0, a1) in sections.items():
        nth = max(6, int((a1 - a0) / math.radians(2.5)) + 1)
        V, F, UV, N = tube_surface(R, L, a0, a1, nth, xs, relief, uvscale=(1.2, 1.2) if nm == "cement" else (0.9, 0.6))
        write_obj(os.path.join(MSH, f"{name}_{nm}.obj"), V, F, UV, N)
    # outer shell (visual only, cut-away worlds): full circle theta -pi..pi at R+wall, normals out
    nth = 96; ths = np.linspace(-math.pi, math.pi, nth); V = []; UV = []; N = []; xo = np.linspace(-L / 2, L / 2, 41)
    for x in xo:
        for t in ths:
            V.append((x, (R + wall) * math.sin(t), -(R + wall) * math.cos(t))); UV.append((x / 1.2, (R + wall) * t / 1.2)); N.append((0, math.sin(t), -math.cos(t)))
    F = []
    for i in range(len(xo) - 1):
        for j in range(nth - 1):
            a, b, c, d = i * nth + j, i * nth + j + 1, (i + 1) * nth + j + 1, (i + 1) * nth + j
            F += [(a, b, c), (a, c, d)]
    write_obj(os.path.join(MSH, f"{name}_outer.obj"), np.array(V), F, UV, N)
    # end caps (rings between R and R+wall)
    V = []; F = []; UV = []
    for xe, s in ((-L / 2, 1), (L / 2, -1)):
        base = len(V)
        for t in ths:
            for rr in (R, R + wall):
                V.append((xe, rr * math.sin(t), -rr * math.cos(t))); UV.append((rr * math.sin(t) / 1.2, -rr * math.cos(t) / 1.2))
        for j in range(nth - 1):
            a, b, c, d = base + 2 * j, base + 2 * j + 1, base + 2 * j + 3, base + 2 * j + 2
            F += [(a, b, c), (a, c, d)] if s > 0 else [(a, c, b), (a, d, c)]
    write_obj(os.path.join(MSH, f"{name}_caps.obj"), np.array(V), F, UV, None)
    # collision: coarse full inner tube, + the end plates as boxes are added in the SDF
    xs_c = np.linspace(-L / 2, L / 2, int(L / 0.5) + 1)
    V, F, _, _ = tube_surface(R, L, -math.pi, math.pi, 49, xs_c)
    write_obj(os.path.join(MSH, f"{name}_collision.obj"), V, F)


def water_surface(name, R, fill, L, seed):
    """transparent sewage surface: flat chord strip with small ripples (visual only)."""
    zc = -R + 2 * R * fill                      # surface height relative to pipe axis
    half = math.sqrt(max(R * R - zc * zc, 0)) - 0.002
    xs = np.linspace(-L / 2, L / 2, int(L / 0.1) + 1); ys = np.linspace(-half, half, 25)
    n1 = fbm(64, 512, 3, 3, seed)
    V, UV, F = [], [], []
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            h = 0.0025 * (n1[int(j / len(ys) * 63), i % 512] - 0.5)
            V.append((x, y, zc + h)); UV.append((x / 1.0, y / 1.0))
    for i in range(len(xs) - 1):
        for j in range(len(ys) - 1):
            a, b, c, d = i * len(ys) + j, i * len(ys) + j + 1, (i + 1) * len(ys) + j + 1, (i + 1) * len(ys) + j
            F += [(a, c, b), (a, d, c), (a, b, c), (a, c, d)]      # double sided
    write_obj(os.path.join(MSH, f"{name}_water.obj"), np.array(V), F, UV, None)
    return zc


# ---------------------------------------------------------------- garbage
def noisy(m, amp, seed, freq=3):
    r = np.random.default_rng(seed); m = m.copy(); v = m.vertices
    ph = r.uniform(0, 6.28, (3, 3)); d = np.zeros(len(v))
    for k in range(3):
        d += np.sin(v[:, 0] * freq * (k + 1) * 40 + ph[k, 0]) * np.sin(v[:, 1] * freq * (k + 1) * 40 + ph[k, 1]) * np.sin(v[:, 2] * freq * (k + 1) * 40 + ph[k, 2]) / (k + 1)
    n = m.vertex_normals; m.vertices = v + n * (amp * d / 2)[:, None]
    return m


def garbage_meshes():
    items = {}
    # bottle: body + shoulder + neck
    b = trimesh.creation.cylinder(radius=0.033, height=0.12, sections=24); b.apply_translation([0, 0, 0.06])
    s = trimesh.creation.cone(radius=0.033, height=0.03, sections=24); s.apply_translation([0, 0, 0.12])
    nk = trimesh.creation.cylinder(radius=0.011, height=0.03, sections=16); nk.apply_translation([0, 0, 0.165])
    bt = trimesh.util.concatenate([b, s, nk]); bt.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])); bt.apply_translation([-0.08, 0, 0.033]); items["bottle"] = bt
    # can (slightly crushed)
    c = trimesh.creation.cylinder(radius=0.033, height=0.11, sections=20); c.apply_scale([1, 0.8, 1]); c = noisy(c.subdivide().subdivide(), 0.004, 3)
    c.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])); c.apply_translation([0, 0, 0.027]); items["can"] = c
    # cup
    cup = trimesh.creation.cone(radius=0.034, height=0.09, sections=20); cup.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])); cup.apply_translation([0, 0, 0.09]); items["cup"] = cup
    # brick fragments and stones
    for i in range(3):
        bx = trimesh.creation.box(extents=[0.06 - 0.01 * i, 0.04, 0.03 - 0.005 * i]).subdivide().subdivide(); bx = noisy(bx, 0.008, 10 + i, 2); bx.apply_translation([0, 0, 0.012]); items[f"brick{i}"] = bx
    for i in range(3):
        st = trimesh.creation.icosphere(subdivisions=2, radius=0.012 + 0.006 * i); st = noisy(st, 0.006, 20 + i, 4); st.apply_scale([1, 0.8, 0.6]); st.apply_translation([0, 0, 0.008 + 0.003 * i]); items[f"stone{i}"] = st
    # plastic bag / rag: flattened noisy blobs
    for nm, (sx, sy, sz, a, sd) in {"bag": (0.09, 0.07, 0.012, 0.012, 31), "rag": (0.12, 0.08, 0.008, 0.01, 32), "paper": (0.07, 0.05, 0.004, 0.003, 33)}.items():
        e = trimesh.creation.icosphere(subdivisions=3, radius=1.0); e.apply_scale([sx, sy, sz]); e = noisy(e, a, sd, 2.5); e.apply_translation([0, 0, sz]); items[nm] = e
    # grease/fat ball and wooden stick
    g = trimesh.creation.icosphere(subdivisions=3, radius=0.04); g = noisy(g, 0.012, 40, 2); g.apply_scale([1, 1, 0.7]); g.apply_translation([0, 0, 0.026]); items["grease"] = g
    sk = trimesh.creation.cylinder(radius=0.008, height=0.16, sections=10); sk = noisy(sk.subdivide().subdivide(), 0.004, 41, 2); sk.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])); sk.apply_translation([0, 0, 0.008]); items["stick"] = sk
    for k, m in items.items():
        m.export(os.path.join(MSH, "garbage", f"{k}.obj"))
    return {k: m.bounds.tolist() for k, m in items.items()}


if __name__ == "__main__":
    textures()
    pipe_assets("pipe_dn400", 0.20, 0.115, 30.0, 1)
    pipe_assets("pipe_dn600", 0.30, 0.15, 30.0, 2)
    print("water z (dn600, 1/3):", water_surface("pipe_dn600", 0.30, 1 / 3, 30.0, 3))
    import json
    json.dump(garbage_meshes(), open(os.path.join(PKG, "tools", "garbage_bounds.json"), "w"))
    print("done")
