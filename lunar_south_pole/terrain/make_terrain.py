#!/usr/bin/env python3
"""Build the lunar south pole terrain: heightmap, textures, rocks, far field, world.

Needs numpy, scipy and Pillow only (it runs inside the twin container).

Input   connecting_ridge.npz from extract_dem.py (LOLA 5 m DEM of the site).
Output  OUT/
    heightmap.png      16 bit, 2049 x 2049, 0.25 m posts over 512 m, north up
    height.npy         the same heights in metres, float32, row 0 = -Y
    lit.png            1 m sunlight map for the chosen sun (255 = direct sun)
    regolith_*.png     tiling regolith albedo and normal map (8 m tile)
    far_field.obj      the rest of the 16 km DEM tile as a mesh with a hole
    far_albedo.png     its albedo with the cast shadows baked in
    rocks/rocks_N.obj  boulders, one mesh per tone, in site coordinates
    site.json          frame, sun, heightmap scaling, spawn poses, moonbase pad
    lunar_south_pole.sdf   the world, from world/lunar_south_pole.sdf.in

What is real and what is synthetic: the LOLA DEM resolves the ridge and
craters larger than about 20 m. Below that the script adds an equilibrium
crater population (0.8 to 16 m) and ages each crater by topographic diffusion,
which is how small lunar craters degrade, so the population runs from sharp
bowls to barely visible dimples. It also adds centimetre scale roughness and
boulders around the youngest large craters. The sun is at the elevation and
one of the azimuths for which extract_dem.py baked the far-field shadows.

usage: make_terrain.py [--data connecting_ridge.npz] [--out DIR] [--sun-az 45]
                       [--sun-intensity 12] [--seed 598] [--world-in FILE]
                       [--moonbase DIR]
"""
import argparse
import json
import math
import os

import numpy as np
from PIL import Image
from scipy import ndimage

N = 2049                 # heightmap posts per side (2^n + 1)
CELL = 0.25              # m
EDGE_FADE = 12.0         # synthetic detail fades to zero this close to the edge (m)
D_MIN, D_MAX = 0.8, 16.0  # synthetic crater diameters (m)
N_10M = 0.079 * 10.0 ** -2   # cumulative craters per m^2 larger than 10 m (equilibrium)
FRESH_DEPTH = 0.17       # depth / diameter of a new crater (walls about 34 deg at the rim)
AGE_BINS = 6
DEGRADE = 0.22           # smoothing sigma at the end of a crater's life, in diameters
ALBEDO = 0.20            # highland regolith, linear
TILE = 8.0               # regolith texture tile (m)
TEX = 2048
G_MOON = 1.62
SUN_INTENSITY = 12.0     # exposure: sunlit regolith facing the sun sits just under white
# Hopper body origin in the rover frame while it sits latched on the landing pad.
NEST = (-1.05, 0.0, 0.992)
# The moonbase (moonbase/mk_moonbase.py) stands on a graded pad: level out to
# MOONBASE_PAD (its footprint reaches 52 m at the corners), blended back over
# MOONBASE_FEATHER, MOONBASE_RANGE from the rover's spawn, with the apron where the
# rover parks MOONBASE_APRON out along the base's +X, 12 m clear of the buildings.
MOONBASE_PAD, MOONBASE_FEATHER = 52.0, 14.0
MOONBASE_RANGE = (90.0, 150.0)
MOONBASE_APRON = 46.0


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def fractal(shape, cell, lo, hi, slope, rng):
    """Band-limited power-law noise, unit rms. Wavelengths lo..hi in metres."""
    f = np.hypot(*np.meshgrid(np.fft.fftfreq(shape[0], cell), np.fft.rfftfreq(shape[1], cell),
                              indexing="ij"))
    amp = np.zeros_like(f)
    band = (f > 1.0 / hi) & (f < 1.0 / lo)
    amp[band] = f[band] ** (-slope)
    spec = amp * np.exp(2j * np.pi * rng.random(f.shape))
    out = np.fft.irfft2(spec, s=shape)
    return out / out.std()


def crater_layer(rng, weight):
    """Synthetic craters in equilibrium: N(>D) = 0.079 D^-2 per m^2, each at a
    random point of its life. A crater degrades by topographic diffusion, and
    its lifetime grows with its size, so its shape is the fresh bowl smoothed
    by a gaussian of sigma = age * DEGRADE * D. Craters are stamped in classes
    of similar size and age, and each class is smoothed once."""
    half = (N - 1) * CELL / 2
    area = (2 * half) ** 2
    total = int(N_10M * area * (10.0 / D_MIN) ** 2)
    d = D_MIN * (1.0 - rng.random(total)) ** -0.5
    keep = d <= D_MAX
    d = d[keep]
    cx = rng.uniform(-half, half, d.size)
    cy = rng.uniform(-half, half, d.size)
    age = rng.random(d.size)
    size_bin = np.floor(np.log(d / D_MIN) / np.log(1.5)).astype(int)
    age_bin = np.minimum((age * AGE_BINS).astype(int), AGE_BINS - 1)
    out = np.zeros((N, N), dtype=np.float32)
    for sb in range(size_bin.max() + 1):
        for ab in range(AGE_BINS):
            pick = np.where((size_bin == sb) & (age_bin == ab))[0]
            if pick.size == 0:
                continue
            layer = np.zeros((N, N), dtype=np.float32)
            for n in pick:
                rad = d[n] / 2
                depth = FRESH_DEPTH * d[n]
                rim = 0.04 * d[n]
                reach = 2.5 * rad
                i0 = max(0, int((cx[n] - reach + half) / CELL))
                i1 = min(N, int((cx[n] + reach + half) / CELL) + 2)
                j0 = max(0, int((cy[n] - reach + half) / CELL))
                j1 = min(N, int((cy[n] + reach + half) / CELL) + 2)
                xx = (np.arange(i0, i1) * CELL - half - cx[n])[None, :]
                yy = (np.arange(j0, j1) * CELL - half - cy[n])[:, None]
                r = np.sqrt(xx * xx + yy * yy) / rad
                bowl = rim - depth * (1.0 - r * r)
                apron = rim * np.maximum(r, 1.0) ** -3 * smoothstep((2.5 - r) / 0.7)
                layer[j0:j1, i0:i1] += np.where(r < 1.0, bowl, apron).astype(np.float32)
            mid_d = D_MIN * 1.5 ** (sb + 0.5)
            sigma = max((ab + 0.5) / AGE_BINS * DEGRADE * mid_d, 0.12)
            out += ndimage.gaussian_filter(layer, sigma / CELL, truncate=3.0)
    young = sorted(((float(v), float(x), float(y)) for v, x, y, t in zip(d, cx, cy, age)
                    if v > 5.0 and t < 0.25), reverse=True)
    fresh = [(x, y, v) for v, x, y in young[:20]]
    return out * weight, fresh


def shadow_mask(z, cell, az_deg, el_deg):
    """1 where the surface sees the sun (see extract_dem.py). z row 0 = -Y."""
    zz = z[::-1]
    rot = ndimage.rotate(zz, -az_deg + 180.0, reshape=True, order=1, mode="constant", cval=-1e6)
    key = rot + np.arange(rot.shape[1]) * cell * math.tan(math.radians(el_deg))
    lit = (key >= np.maximum.accumulate(key, axis=1) - 0.01).astype(np.float32)
    back = ndimage.rotate(lit, az_deg - 180.0, reshape=True, order=1)
    r0 = (back.shape[0] - zz.shape[0]) // 2
    c0 = (back.shape[1] - zz.shape[1]) // 2
    return back[r0:r0 + zz.shape[0], c0:c0 + zz.shape[1]][::-1]


def regolith_textures(out, rng):
    """Tiling albedo and normal map. Fine grain, pits and pebbles only: nothing
    larger than about 0.4 m, so the 8 m repeat does not read as a pattern."""
    px = TILE / TEX
    h = 0.012 * fractal((TEX, TEX), px, 0.02, 1.5, 1.7, rng)
    yy, xx = np.mgrid[0:TEX, 0:TEX]
    for _ in range(900):          # pits (micro craters) and pebbles
        r = rng.uniform(0.015, 0.11) / px
        cx, cy = rng.uniform(0, TEX, 2)
        k = int(r * 2.2) + 2
        ii = (np.arange(int(cx) - k, int(cx) + k + 1))
        jj = (np.arange(int(cy) - k, int(cy) + k + 1))
        d = np.hypot(ii[None, :] - cx, jj[:, None] - cy) / r
        if rng.random() < 0.55:
            shape = np.where(d < 1, -0.18 * (1 - d * d) + 0.04, 0.04 * np.maximum(d, 1) ** -3) * smoothstep(2.2 - d)
        else:
            shape = 0.55 * np.sqrt(np.clip(1 - d * d, 0, 1))
        h[np.ix_(jj % TEX, ii % TEX)] += (shape * r * px).astype(h.dtype)
    gx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) / (2 * px)
    gy = (np.roll(h, -1, 0) - np.roll(h, 1, 0)) / (2 * px)
    nrm = np.dstack([-gx, gy, np.ones_like(h)])       # image rows run toward -v
    nrm /= np.linalg.norm(nrm, axis=2, keepdims=True)
    Image.fromarray(np.clip((nrm * 0.5 + 0.5) * 255, 0, 255).astype(np.uint8)).save(
        os.path.join(out, "regolith_normal.png"))
    tone = 1.0 + 0.07 * fractal((TEX, TEX), px, 0.01, 0.6, 1.2, rng) + 0.05 * fractal((TEX, TEX), px, 0.5, 3.0, 2.0, rng)
    lin = np.clip(ALBEDO * tone, 0.02, 1.0)
    srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - 0.055)
    rgb = np.dstack([srgb * 1.02, srgb, srgb * 0.96])  # slightly warm grey
    Image.fromarray(np.clip(rgb * 255, 0, 255).astype(np.uint8)).save(
        os.path.join(out, "regolith_diffuse.png"))
    return float(srgb.mean())


def icosphere(level=2):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t),
         (0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4),
         (11, 10, 2), (10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8),
         (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, dtype=float) / np.linalg.norm(p) for p in v]
    for _ in range(level):
        cache, nf = {}, []

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = v[a] + v[b]
                v.append(m / np.linalg.norm(m))
                cache[key] = len(v) - 1
            return cache[key]

        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    return np.array(v), np.array(f)


def rock_shapes(rng, count=6):
    """Boulder shapes: lumpy icospheres that fit a unit half-extent box."""
    v0, f = icosphere(2)
    shapes = []
    for _ in range(count):
        v = v0.copy()
        radius = np.ones(len(v))
        for _ in range(14):       # angular lumps and facets
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            radius += rng.uniform(-0.22, 0.22) * np.clip(v @ axis, 0, 1) ** rng.uniform(1, 4)
        v = v * radius[:, None] * np.array([1.0, rng.uniform(0.65, 0.95), rng.uniform(0.45, 0.75)])
        shapes.append(v / np.abs(v).max())
    return shapes, f


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def write_rocks(path, groups, faces):
    """One OBJ in site coordinates for a whole set of boulders, flat shaded.

    Hundreds of separate rock models cost the simulator a millisecond a step in
    bookkeeping and the renderer a draw call each in every pass, so each tone of
    rock is one mesh.
    """
    with open(path, "w") as fh:
        fh.write("o rocks\n")
        nv = nn = 0
        for v in groups:
            tri = v[faces]
            fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            fn /= np.linalg.norm(fn, axis=1, keepdims=True)
            fh.writelines(f"v {q[0]:.4f} {q[1]:.4f} {q[2]:.4f}\n" for q in v)
            fh.writelines(f"vn {q[0]:.4f} {q[1]:.4f} {q[2]:.4f}\n" for q in fn)
            fh.writelines(f"f {nv + i + 1}//{nn + k + 1} {nv + j + 1}//{nn + k + 1} {nv + l + 1}//{nn + k + 1}\n"
                          for k, (i, j, l) in enumerate(faces))
            nv += len(v)
            nn += len(fn)


def far_field(out, data, z, az_index):
    """OBJ of the far grid with the patch cut out, and its shadowed albedo."""
    fx, fy, fz = data["far_x"], data["far_y"], data["far_z"].copy()
    half = (N - 1) * CELL / 2
    ix = np.where(np.abs(fx) <= half + 1e-3)[0]
    iy = np.where(np.abs(fy) <= half + 1e-3)[0]
    inside = np.zeros(fz.shape, dtype=bool)
    inside[np.ix_(iy, ix)] = True
    # Ring vertices on the patch edge take the heightmap's own heights; the ones
    # inside drop 3 m to make a skirt under the heightmap edge.
    for j in iy:
        for i in ix:
            edge = abs(abs(fx[i]) - half) < 1e-3 or abs(abs(fy[j]) - half) < 1e-3
            hj = int(round((fy[j] + half) / CELL))
            hi = int(round((fx[i] + half) / CELL))
            fz[j, i] = z[hj, hi] if edge else z[hj, hi] - 3.0
    core = np.zeros(fz.shape, dtype=bool)   # faces wholly more than one cell inside are dropped
    core[np.ix_(iy[2:-2], ix[2:-2])] = True
    gyy, gxx = np.gradient(fz, fy, fx)
    nrm = np.dstack([-gxx, -gyy, np.ones_like(fz)])
    nrm /= np.linalg.norm(nrm, axis=2, keepdims=True)
    x0, y0, cell = float(data["lit_x0"]), float(data["lit_y0"]), float(data["lit_cell"])
    lit = data["lit"][az_index]
    span_x, span_y = lit.shape[1] * cell, lit.shape[0] * cell
    ny, nx = fz.shape
    with open(os.path.join(out, "far_field.obj"), "w") as fh:
        fh.write("o far_field\n")
        for j in range(ny):
            for i in range(nx):
                fh.write(f"v {fx[i]:.2f} {fy[j]:.2f} {fz[j, i]:.2f}\n")
        for j in range(ny):
            for i in range(nx):
                fh.write(f"vt {(fx[i] - x0) / span_x:.5f} {(fy[j] - y0) / span_y:.5f}\n")
        for j in range(ny):
            for i in range(nx):
                n = nrm[j, i]
                fh.write(f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n")
        for j in range(ny - 1):
            for i in range(nx - 1):
                if core[j, i] and core[j + 1, i] and core[j, i + 1] and core[j + 1, i + 1]:
                    continue
                a, b, c, d = j * nx + i + 1, j * nx + i + 2, (j + 1) * nx + i + 2, (j + 1) * nx + i + 1
                fh.write(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\nf {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}\n")
    # Albedo: regolith grey where lit, black in cast shadow. Row 0 of lit is +Y,
    # which is the top of the image and v = 1.
    soft = ndimage.gaussian_filter(lit.astype(np.float32) / 255.0, 0.7)
    big = np.asarray(Image.fromarray((soft * 255).astype(np.uint8)).resize(
        (lit.shape[1] * 2, lit.shape[0] * 2), Image.BILINEAR), dtype=np.float32) / 255.0
    lin = ALBEDO * big
    srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * lin ** (1 / 2.4) - 0.055)
    rgb = np.dstack([srgb * 1.02, srgb, srgb * 0.96])
    Image.fromarray(np.clip(rgb * 255, 0, 255).astype(np.uint8)).save(os.path.join(out, "far_albedo.png"))


def sample(z, x, y):
    half = (N - 1) * CELL / 2
    return float(ndimage.map_coordinates(z, [[(y + half) / CELL], [(x + half) / CELL]], order=1)[0])


def moonbase_site(z, lit, spawn):
    """Where the base goes: a sunlit spot MOONBASE_RANGE from the spawn whose ground is closest to level
    over the pad, with a drivable straight line from the spawn to the apron in front of it.
    -> (x, y, yaw, apron xy): yaw turns the base's +X toward the spawn, the apron is on that axis."""
    half = (N - 1) * CELL / 2
    z1, lit1 = z[::4, ::4], lit[::4, ::4]                     # 1 m
    xs = np.arange(z1.shape[1]) - half
    k = 2 * int(MOONBASE_PAD) + 1
    mean = ndimage.uniform_filter(z1, k)
    std = np.sqrt(np.maximum(ndimage.uniform_filter(z1 * z1, k) - mean * mean, 0))
    sun = ndimage.uniform_filter(lit1.astype(np.float32), k)
    gy, gx = np.meshgrid(xs, xs, indexing="ij")
    d = np.hypot(gx - spawn[0], gy - spawn[1])
    inside = (np.abs(gx) < half - MOONBASE_PAD - MOONBASE_FEATHER) & (np.abs(gy) < half - MOONBASE_PAD - MOONBASE_FEATHER)
    ok = inside & (d >= MOONBASE_RANGE[0]) & (d <= MOONBASE_RANGE[1])
    cost = np.where(ok, std + 3.0 * (1 - sun), np.inf)
    smooth = ndimage.gaussian_filter(z1, 2.0)
    sy, sx = np.gradient(smooth)
    slope = np.degrees(np.arctan(np.hypot(sx, sy)))
    relief = ndimage.maximum_filter(z1, 3) - ndimage.minimum_filter(z1, 3)
    best = None
    for flat in np.argsort(cost, axis=None)[:400:4]:
        j, i = np.unravel_index(flat, cost.shape)
        if not np.isfinite(cost[j, i]):
            break
        x, y = float(gx[j, i]), float(gy[j, i])
        yaw = math.atan2(spawn[1] - y, spawn[0] - x)
        apron = (x + MOONBASE_APRON * math.cos(yaw), y + MOONBASE_APRON * math.sin(yaw))
        n = int(math.dist(spawn, apron))
        t = np.linspace(0, 1, n)
        px, py = spawn[0] + t * (apron[0] - spawn[0]), spawn[1] + t * (apron[1] - spawn[1])
        rc = [py + half, px + half]
        line = (np.percentile(ndimage.map_coordinates(slope, rc, order=1), 98)
                + 10 * ndimage.map_coordinates(relief, rc, order=1).max())
        total = cost[j, i] + 0.5 * line
        if best is None or total < best[0]:
            best = (total, x, y, yaw, apron)
    _, x, y, yaw, apron = best
    return x, y, yaw, apron


def grade(z, x, y):
    """The pad levelled at its mean height, blended back into the ground over MOONBASE_FEATHER."""
    half = (N - 1) * CELL / 2
    gy, gx = np.meshgrid(np.arange(N) * CELL - half, np.arange(N) * CELL - half, indexing="ij")
    r = np.hypot(gx - x, gy - y)
    level = float(z[r <= MOONBASE_PAD].mean())
    w = smoothstep((r - MOONBASE_PAD) / MOONBASE_FEATHER).astype(np.float32)
    return (level + (z - level) * w).astype(np.float32), level


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", default=os.path.join(here, "connecting_ridge.npz"))
    ap.add_argument("--out", default="/root/lunar_south_pole/terrain")
    ap.add_argument("--sun-az", type=int, default=45)
    ap.add_argument("--sun-intensity", type=float, default=SUN_INTENSITY)
    ap.add_argument("--seed", type=int, default=598)
    ap.add_argument("--world-in", default=os.path.join(here, "..", "world", "lunar_south_pole.sdf.in"))
    ap.add_argument("--moonbase", default="/root/lunar_south_pole/moonbase",
                    help="model directory from moonbase/mk_moonbase.py (no base if it has no footprint.json)")
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    data = np.load(a.data)
    rng = np.random.default_rng(a.seed)
    azimuths = [int(v) for v in data["sun_azimuths"]]
    if a.sun_az not in azimuths:
        raise SystemExit(f"--sun-az must be one of {azimuths} (far-field shadows are baked per azimuth)")
    el = float(data["sun_elevation"])
    half = (N - 1) * CELL / 2

    # 1. LOLA DEM, 5 m -> 0.25 m.
    near, ncell = data["near"], float(data["near_cell"])
    k = (near.shape[0] - 1) / 2
    idx = (np.arange(N) * CELL - half) / ncell + k
    jj, ii = np.meshgrid(idx, idx, indexing="ij")
    base = ndimage.map_coordinates(near, [jj, ii], order=3).astype(np.float32)

    # 2. Synthetic detail, faded out at the edge so the far field meets it.
    d = np.minimum(np.minimum(np.arange(N), np.arange(N)[::-1])[None, :],
                   np.minimum(np.arange(N), np.arange(N)[::-1])[:, None]) * CELL
    weight = smoothstep(d / EDGE_FADE).astype(np.float32)
    craters, fresh = crater_layer(rng, weight)
    rough = (0.035 * fractal((N, N), CELL, 0.5, 30.0, 1.8, rng)).astype(np.float32) * weight
    z = base + craters + rough
    gy, gx = np.meshgrid(np.arange(N) * CELL - half, np.arange(N) * CELL - half, indexing="ij")

    # 3. Spawn: the flattest sunlit spot within 70 m of the origin.
    lit = shadow_mask(z, CELL, a.sun_az, el)
    sy, sx = np.gradient(ndimage.gaussian_filter(z, 2.0 / CELL), CELL)
    slope = np.degrees(np.arctan(np.hypot(sx, sy)))
    rough_local = ndimage.maximum_filter(z, 13) - ndimage.minimum_filter(z, 13)     # relief over 3 m
    cost = slope + 25.0 * ndimage.uniform_filter(rough_local, 25) + 40.0 * (1 - ndimage.uniform_filter(lit, 41))
    cost[np.hypot(gx, gy) > 70.0] = 1e9
    j, i = np.unravel_index(np.argmin(cost), cost.shape)
    spawn = [float(gx[j, i]), float(gy[j, i])]
    spawn_slope = float(slope[j, i])
    spawn_yaw = math.radians(a.sun_az + 120.0)        # sun behind the right shoulder, off the lenses
    spawn_yaw = (spawn_yaw + math.pi) % (2 * math.pi) - math.pi

    # 4. Moonbase on a graded pad, if mk_moonbase.py has built the model.
    moonbase = None
    if os.path.exists(os.path.join(a.moonbase, "footprint.json")):
        bx, by, byaw, apron = moonbase_site(z, lit, spawn)
        z, level = grade(z, bx, by)
        moonbase = {"x": round(bx, 2), "y": round(by, 2), "z": round(level, 3), "yaw": round(byaw, 4),
                    "pad_radius_m": MOONBASE_PAD, "feather_m": MOONBASE_FEATHER,
                    "apron": {"x": round(apron[0], 2), "y": round(apron[1], 2), "z": round(level, 3)},
                    "model": a.moonbase,
                    "footprint": json.load(open(os.path.join(a.moonbase, "footprint.json")))}

    # Gazebo scales the image so that its brightest pixel is the full <size> height
    # (physics and rendering both), so the image must span exactly 0..65535.
    z_min = float(z.min())
    z_span = float(z.max()) - z_min
    png = np.round((z - z_min) / z_span * 65535).astype(np.uint16)[::-1]      # north up
    Image.fromarray(png).save(os.path.join(out, "heightmap.png"))
    np.save(os.path.join(out, "height.npy"), z)

    # 5. Sunlight map: shadows inside the patch, times the DEM-wide shadows.
    lit = shadow_mask(z, CELL, a.sun_az, el)
    # Shadows thrown into the patch by terrain outside it (from the DEM-wide
    # mask). Gazebo cannot draw these, so lit.png leaves them out and matches
    # what the cameras see; site.json reports how much ground that is.
    x0, y0, lcell = float(data["lit_x0"]), float(data["lit_y0"]), float(data["lit_cell"])
    wide = data["lit"][azimuths.index(a.sun_az)][::-1].astype(np.float32) / 255.0   # row 0 = -Y
    wide_here = ndimage.map_coordinates(wide, [(gy - y0) / lcell - 0.5, (gx - x0) / lcell - 0.5], order=1)
    outside = float(((wide_here < 0.3) & (lit > 0.5)).mean())
    lit1m = lit[:N - 1, :N - 1].reshape(512, 4, 512, 4).mean(axis=(1, 3))
    Image.fromarray(np.clip(lit1m[::-1] * 255, 0, 255).astype(np.uint8)).save(os.path.join(out, "lit.png"))

    # 6. Boulders: ejecta around the youngest craters over 5 m, and a sparse field;
    # none on the moonbase pad or within 4 m of the rover's line to its apron.
    def clear(x, y):
        if moonbase is None:
            return True
        if math.hypot(x - moonbase["x"], y - moonbase["y"]) < MOONBASE_PAD + MOONBASE_FEATHER:
            return False
        ax, ay = moonbase["apron"]["x"] - spawn[0], moonbase["apron"]["y"] - spawn[1]
        t = min(max(((x - spawn[0]) * ax + (y - spawn[1]) * ay) / (ax * ax + ay * ay), 0.0), 1.0)
        return math.hypot(x - spawn[0] - t * ax, y - spawn[1] - t * ay) >= 4.0

    shapes, faces = rock_shapes(rng)
    rocks = []
    for cx, cy, diam in fresh:
        for _ in range(int(rng.uniform(3, 9))):
            r = diam / 2 * rng.uniform(1.0, 2.2)
            th = rng.uniform(0, 2 * math.pi)
            rocks.append((cx + r * math.cos(th), cy + r * math.sin(th), rng.uniform(0.12, 0.5)))
    for _ in range(110):
        rocks.append((rng.uniform(-half + 20, half - 20), rng.uniform(-half + 20, half - 20),
                      0.1 * (1 - rng.random()) ** -0.6))
    tones = (0.17, 0.23, 0.29)
    placed = [[] for _ in tones]
    rock_list = []
    for x, y, s in rocks:
        s = min(s, 0.9)
        if (abs(x) > half - 15 or abs(y) > half - 15 or math.hypot(x - spawn[0], y - spawn[1]) < 6.0
                or not clear(x, y)):
            continue
        zz = sample(z, x, y) + 0.25 * s * 0.6
        rot = rpy_matrix(rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(0, 6.28))
        v = (shapes[int(rng.integers(len(shapes)))] * s) @ rot.T + np.array([x, y, zz])
        placed[int(rng.integers(len(tones)))].append(v)
        rock_list.append([round(x, 2), round(y, 2), round(float(zz), 3), round(s, 3)])
    os.makedirs(os.path.join(out, "rocks"), exist_ok=True)
    rock_xml = []
    for k, (g, groups) in enumerate(zip(tones, placed)):
        write_rocks(os.path.join(out, "rocks", f"rocks_{k}.obj"), groups, faces)
        mesh = f"<mesh><uri>file://{out}/rocks/rocks_{k}.obj</uri></mesh>"
        rock_xml.append(f"""    <model name="rocks_{k}">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry>{mesh}</geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry>{mesh}</geometry>
          <material><ambient>{g:.2f} {g:.2f} {g * 0.96:.2f} 1</ambient><diffuse>{g:.2f} {g:.2f} {g * 0.96:.2f} 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular></material>
        </visual>
      </link>
    </model>""")

    regolith_textures(out, rng)
    far_field(out, data, z, azimuths.index(a.sun_az))

    az, elr = math.radians(a.sun_az), math.radians(el)
    to_sun = [math.cos(elr) * math.cos(az), math.cos(elr) * math.sin(az), math.sin(elr)]
    spawn_z = sample(z, *spawn)
    site = {
        "name": "Shackleton - de Gerlache connecting ridge (LOLA Site01)",
        "frame": "site: origin on the ridge summit, +X/+Y parallel to the south polar stereographic "
                 "grid axes of the LOLA DEM, +Z up (tangent plane at the origin). Not a compass frame.",
        "origin": {"lat": float(data["origin_latlon"][0]), "lon": float(data["origin_latlon"][1]),
                   "stereo_x": float(data["origin_stereo"][0]), "stereo_y": float(data["origin_stereo"][1]),
                   "height_m": float(data["origin_height"])},
        "gravity": G_MOON,
        "sun": {"azimuth_deg": a.sun_az, "elevation_deg": el, "to_sun": to_sun,
                "baked_azimuths_deg": azimuths},
        "heightmap": {"file": f"{out}/heightmap.png", "posts": N, "cell_m": CELL, "size_m": 2 * half,
                      "z_min": z_min, "z_span": z_span, "row0": "+Y (north up)",
                      "height_npy": f"{out}/height.npy", "height_npy_row0": "-Y"},
        "lit_map": {"file": f"{out}/lit.png", "cell_m": 1.0, "row0": "+Y",
                    "lit_fraction": float(lit.mean()),
                    "dem_shadow_not_drawn_fraction": outside},
        "horizon_deg": [float(v) for v in data["horizon"]],
        "spawn": {"x": spawn[0], "y": spawn[1], "z": spawn_z, "yaw": spawn_yaw,
                  "slope_deg": spawn_slope},
        "moonbase": moonbase,
        "pad_nest": {"parent": "lunar_rover_0", "child": "moonfall_hopper_1", "xyz": list(NEST)},
        "rocks": {"count": len(rock_list), "half_size_m": "last column", "xyzs": rock_list},
        "seed": a.seed,
    }
    with open(os.path.join(out, "site.json"), "w") as fh:
        json.dump(site, fh, indent=1)

    if moonbase is None:
        cam_yaw, back, up, pitch = spawn_yaw - 0.6, 9.0, 3.5, 0.25
    else:   # behind the rover, looking over it at the base
        cam_yaw, back, up, pitch = math.atan2(moonbase["y"] - spawn[1], moonbase["x"] - spawn[0]), 22.0, 10.0, 0.18
    cam = (spawn[0] - back * math.cos(cam_yaw), spawn[1] - back * math.sin(cam_yaw), spawn_z + up)
    world = open(a.world_in).read()
    for key, val in {
        "@TERRAIN@": out,
        "@SIZE@": f"{2 * half:.2f} {2 * half:.2f} {z_span:.3f}",
        "@Z_MIN@": f"{z_min:.3f}",
        "@TILE@": f"{TILE:.1f}",
        "@SUN_INTENSITY@": f"{a.sun_intensity:.1f}",
        "@NEST@": " ".join(f"{v:.3f}" for v in NEST),
        "@SUN_DIR@": " ".join(f"{-v:.5f}" for v in to_sun),
        "@ROCKS@": "\n".join(rock_xml),
        "@MOONBASE@": "" if moonbase is None else (
            f'    <include><uri>file://{a.moonbase}</uri><name>moonbase</name>'
            f'<pose>{moonbase["x"]:.2f} {moonbase["y"]:.2f} {moonbase["z"]:.3f} 0 0 {moonbase["yaw"]:.4f}</pose></include>'),
        "@GUI_CAM@": f"{cam[0]:.2f} {cam[1]:.2f} {cam[2]:.2f} 0 {pitch:.2f} {cam_yaw:.3f}",
    }.items():
        world = world.replace(key, val)
    with open(os.path.join(out, "lunar_south_pole.sdf"), "w") as fh:
        fh.write(world)
    base = "" if moonbase is None else (
        f", moonbase ({moonbase['x']:.1f}, {moonbase['y']:.1f}, {moonbase['z']:.1f}) "
        f"{math.dist(spawn, (moonbase['x'], moonbase['y'])):.0f} m from the spawn")
    print(f"terrain: z {z.min():.1f}..{z.max():.1f} m, {lit.mean() * 100:.0f}% of the patch in sun, "
          f"{len(rock_list)} rocks, spawn ({spawn[0]:.1f}, {spawn[1]:.1f}, {spawn_z:.2f}) "
          f"slope {spawn_slope:.1f} deg yaw {math.degrees(spawn_yaw):.0f} deg{base} -> {out}")


if __name__ == "__main__":
    main()
