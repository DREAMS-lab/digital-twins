#!/usr/bin/env python3
"""Cut the site data for the lunar south pole twin out of the LOLA 5 m DEM.

Source: NASA PGDA product 78, "High-resolution LOLA topography for lunar south
pole sites" (Barker et al. 2021), Site01, the Shackleton - de Gerlache
connecting ridge: 5 m posts, south polar stereographic metres, heights above
the 1737.4 km sphere.
    https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site01/Site01_final_adj_5mpp_surf.tif

Run on a machine with rasterio (the twin container has neither rasterio nor
GDAL); it writes connecting_ridge.npz, which is all make_terrain.py needs:

    near       5 m DEM around the site (the heightmap patch plus a margin)
    far_x/y/z  a rectilinear grid over the whole 16 km tile whose spacing grows
               away from the patch (the far-field mesh)
    lit        per sun azimuth, the fraction of each 20 m cell of the tile in
               direct sunlight at the given sun elevation (cast shadows over the
               full DEM, which Gazebo's shadow maps cannot do at this range)
    horizon    elevation of the terrain horizon seen from the site, per degree

Heights are in the site frame: the tangent plane at the site origin, +X and +Y
parallel to the stereographic grid axes, +Z up, z = 0 at the origin's height.
Curvature is removed relative to the site, z = h - h0 - r^2 / 2R.

usage: extract_dem.py Site01_final_adj_5mpp_surf.tif [--out connecting_ridge.npz]
"""
import argparse
import math

import numpy as np
import rasterio
from scipy import ndimage

R_MOON = 1737400.0
# Site origin (stereographic metres): the summit plateau of the ridge, the
# flattest ground at the top of the tile (mean slope 4 deg over 512 m).
X0, Y0 = -11467.5, -12417.5
PATCH = 512.0            # heightmap edge (m)
NEAR_HALF = 400.0        # near crop half-width (m)
SUN_ELEVATION = 1.5      # deg above the site's tangent plane
SUN_AZIMUTHS = list(range(0, 360, 45))   # deg from +X toward +Y, direction to the sun
LIT_CELL = 20.0          # m


def far_axis(lo, hi, first=16.0, growth=1.07):
    """Grid lines: 16 m steps across the patch edge, growing toward lo and hi."""
    half = PATCH / 2
    inner = list(np.arange(-half, half + 1e-6, first))

    def side(limit):
        out, step, x = [], first, half
        while x + step < limit:
            x += step
            out.append(x)
            step *= growth
        out.append(limit)
        return out

    return np.array([-v for v in reversed(side(-lo))] + inner + side(hi))


def shadow_mask(z, cell, az_deg, el_deg):
    """True where the surface is in direct sun. z is the site-frame height grid
    with row 0 at +Y; az is the direction to the sun."""
    # Rotate so the sun is at -column (rays travel toward +column), sweep rows.
    rot = ndimage.rotate(z, -az_deg + 180.0, reshape=True, order=1, mode="constant", cval=-1e6)
    n = rot.shape[1]
    ramp = np.arange(n) * cell * math.tan(math.radians(el_deg))
    # A ray grazing a sunward post at column j reaches column i at height
    # z_j - (i - j) * cell * tan(el): lit when z_i + i*t >= max_j<i (z_j + j*t).
    key = rot + ramp
    run = np.maximum.accumulate(key, axis=1)
    lit_rot = key >= run - 0.02
    back = ndimage.rotate(lit_rot.astype(np.float32), az_deg - 180.0, reshape=True, order=1)
    r0 = (back.shape[0] - z.shape[0]) // 2
    c0 = (back.shape[1] - z.shape[1]) // 2
    return back[r0:r0 + z.shape[0], c0:c0 + z.shape[1]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dem")
    ap.add_argument("--out", default="connecting_ridge.npz")
    a = ap.parse_args()

    ds = rasterio.open(a.dem)
    h = ds.read(1).astype(np.float64)
    t = ds.transform
    cell = t.a
    rows, cols = h.shape
    xs = t.c + cell * (np.arange(cols) + 0.5) - X0     # site x of each column
    ys = t.f - cell * (np.arange(rows) + 0.5) - Y0     # site y of each row (row 0 = +Y)
    c0 = int(round((X0 - t.c) / cell - 0.5))
    r0 = int(round((t.f - Y0) / cell - 0.5))
    h0 = h[r0, c0]
    z = h - h0 - (xs[None, :] ** 2 + ys[:, None] ** 2) / (2 * R_MOON)

    k = int(NEAR_HALF / cell)
    near = z[r0 - k:r0 + k + 1, c0 - k:c0 + k + 1][::-1].astype(np.float32)   # row 0 = -Y

    # Far grid, sampled from the DEM smoothed to about the local spacing.
    fx = far_axis(xs[0], xs[-1])
    fy = far_axis(ys[-1], ys[0])
    levels = [(0.0, z)] + [(s, ndimage.gaussian_filter(z, s / cell / 2)) for s in (40.0, 160.0)]
    gx, gy = np.meshgrid(fx, fy)
    col = (gx - xs[0]) / cell
    row = (ys[0] - gy) / cell
    samples = [ndimage.map_coordinates(lv, [row, col], order=1, mode="nearest") for _, lv in levels]
    sx = np.gradient(fx)[None, :] * np.ones_like(gx)
    sy = np.gradient(fy)[:, None] * np.ones_like(gy)
    sp = np.maximum(sx, sy)
    w1 = np.clip((sp - 16.0) / (40.0 - 16.0), 0, 1)
    w2 = np.clip((sp - 40.0) / (160.0 - 40.0), 0, 1)
    far_z = (samples[0] * (1 - w1) + samples[1] * w1) * (1 - w2) + samples[2] * w2

    f = int(LIT_CELL / cell)
    lit = []
    for az in SUN_AZIMUTHS:
        m = shadow_mask(z, cell, az, SUN_ELEVATION)
        m = m[:rows // f * f, :cols // f * f].reshape(rows // f, f, cols // f, f).mean(axis=(1, 3))
        lit.append(np.clip(m * 255, 0, 255).astype(np.uint8))
        p = slice(r0 - int(PATCH / 2 / cell), r0 + int(PATCH / 2 / cell))
        q = slice(c0 - int(PATCH / 2 / cell), c0 + int(PATCH / 2 / cell))
        print(f"sun azimuth {az:3d}: tile {m.mean() * 100:4.1f}% lit, patch "
              f"{shadow_mask(z, cell, az, SUN_ELEVATION)[p, q].mean() * 100:4.1f}% lit")

    # Terrain horizon from 2 m above the site origin.
    horizon = np.zeros(360, dtype=np.float32)
    rr = np.arange(30.0, 9000.0, 5.0)
    for d in range(360):
        px = rr * math.cos(math.radians(d))
        py = rr * math.sin(math.radians(d))
        ok = (px > xs[0]) & (px < xs[-1]) & (py > ys[-1]) & (py < ys[0])
        zz = ndimage.map_coordinates(z, [(ys[0] - py[ok]) / cell, (px[ok] - xs[0]) / cell], order=1)
        horizon[d] = np.degrees(np.arctan2(zz - 2.0, rr[ok])).max()

    r = math.hypot(X0, Y0)
    lat = -90.0 + math.degrees(2 * math.atan(r / (2 * R_MOON)))
    lon = math.degrees(math.atan2(X0, Y0))
    np.savez_compressed(
        a.out, near=near, near_cell=cell, far_x=fx.astype(np.float32), far_y=fy.astype(np.float32),
        far_z=far_z.astype(np.float32), lit=np.stack(lit), lit_cell=LIT_CELL,
        lit_x0=xs[0] - cell / 2, lit_y0=ys[-1] - cell / 2,
        sun_azimuths=np.array(SUN_AZIMUTHS), sun_elevation=SUN_ELEVATION, horizon=horizon,
        origin_stereo=np.array([X0, Y0]), origin_height=h0, origin_latlon=np.array([lat, lon]),
        patch=PATCH)
    print(f"origin lat {lat:.4f} lon {lon:.3f} height {h0:.1f} m; near {near.shape}, "
          f"far {far_z.shape}, horizon {horizon.min():.2f}..{horizon.max():.2f} deg -> {a.out}")


if __name__ == "__main__":
    main()
