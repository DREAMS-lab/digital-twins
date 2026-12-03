"""Semantics-aware 3D models from the DeepGIS world model (fused scene graphs) for a twin patch.

The world model stores objects segmented from top-down captures (SAM 3 and other models) and fused over
time: category with probability, probability the object still exists, outline, and the lidar / satellite
layers measured over it. This turns those objects into static Gazebo models shaped by category:

  house, building   outline extruded to the lidar height (p90), else a category default
  tree              trunk cylinder + ellipsoid crown sized by the outline and the lidar height
  vegetation_other  shrub ellipsoid when small, otherwise a flat lawn patch (no collision)
  vehicle           car: body, cabin and four wheels in the outline's minimum-area rectangle
  pool              water surface in the outline, collision kept so ground robots treat it as a hazard
  solar_panel       tilted panel on the roof below it, or on posts at ground level
  road, pavement,   flat surfaces in the outline, no collision (drivable)
  parking_lot
  unknown           off by default; with include_unknown a translucent low prism, no collision

Each visual carries a gz Label (semantic camera class id, CLASS_IDS). OSM buildings stay the
authority for buildings: a scene-graph house/building whose centre is inside an OSM box is skipped.
Outlines are simplified (pixel staircases from segmentation), made counter-clockwise and fall back to
their convex hull when they self-intersect. Nothing within spawn_clear_m of the origin gets a collision.

No shell; network failures return no models. Coordinates: east/north metres from the patch origin.

CLI (an existing world, in place of the props a session bake would splice):
  python -m twin_builder.scene_graph_props --lat LAT --lon LON --size 200 --world in.sdf --out out.sdf \
      --manifest scene.json [--osm] [--base-url https://deepgis.org]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

DEFAULT_BASE_URL = "https://deepgis.org"
ENTITIES_PATH = "/webclient/sampler/world/entities"
MAX_MODELS = 400
CLASS_IDS = {"road": 1, "pavement": 2, "parking_lot": 3, "vegetation_other": 4, "tree": 5, "house": 6,
             "building": 7, "vehicle": 8, "pool": 9, "solar_panel": 10, "unknown": 11}
# min category probability and existence probability to build an object
MIN_SCORE = {"house": 0.3, "building": 0.3, "tree": 0.3, "vehicle": 0.3, "pool": 0.3, "solar_panel": 0.3,
             "vegetation_other": 0.3, "road": 0.3, "pavement": 0.3, "parking_lot": 0.3, "unknown": 0.0}
MIN_P_EXISTS = 0.5
COLORS = {
    "house": "0.78 0.70 0.60 1", "building": "0.62 0.62 0.60 1", "roof": "0.55 0.30 0.25 1",
    "trunk": "0.35 0.24 0.15 1", "crown": "0.16 0.42 0.17 1", "shrub": "0.25 0.50 0.20 1",
    "lawn": "0.40 0.58 0.28 1", "car_body": "0.25 0.32 0.55 1", "car_cabin": "0.15 0.17 0.22 1",
    "wheel": "0.05 0.05 0.05 1", "pool": "0.20 0.55 0.85 0.85", "panel": "0.08 0.10 0.25 1",
    "post": "0.5 0.5 0.5 1", "road": "0.22 0.22 0.24 1", "pavement": "0.62 0.60 0.56 1",
    "parking_lot": "0.30 0.30 0.32 1", "unknown": "0.70 0.30 0.80 0.45",
}
DEFAULT_HEIGHT = {"house": 4.5, "building": 8.0}
LIDAR_CATEGORIES = ("house", "building", "tree")
FLAT = {"road": 0.02, "parking_lot": 0.025, "pavement": 0.03}
CROWN_CLEARANCE = 2.2       # m under a tree crown: a rover's sensor mast passes


# ---------------------------------------------------------------- fetch
def fetch_entities(box, base_url=None, timeout=40):
    """World-model entities intersecting box {west,south,east,north}; [] on failure."""
    base = (base_url or os.environ.get("DEEPGIS_WORLD_URL") or DEFAULT_BASE_URL).rstrip("/")
    q = f"{box['west']:.7f},{box['south']:.7f},{box['east']:.7f},{box['north']:.7f}"
    req = urllib.request.Request(f"{base}{ENTITIES_PATH}?bbox={q}&min_p_exists={MIN_P_EXISTS}",
                                 headers={"Accept": "application/json",
                                          "User-Agent": "deepgis-twin-builder/1.0 (scene graph props)"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except (urllib.error.URLError, urllib.error.HTTPError, TimeoutError, OSError, ValueError):
        return []
    ents = data.get("entities") if isinstance(data, dict) else None
    return [e for e in ents if isinstance(e, dict)] if isinstance(ents, list) else []


def lidar_height(detail):
    """p90 (else value) of the USGS 3DEP height layer in an entity detail record, or None."""
    ent = detail.get("entity", detail) if isinstance(detail, dict) else {}
    for lay in (ent.get("layers") or detail.get("layers") or []):
        if isinstance(lay, dict) and lay.get("layer") == "height":
            latest = lay.get("latest") or {}
            for key in ("p90", "value"):
                v = latest.get(key)
                if isinstance(v, (int, float)) and 0.5 < v < 120:
                    return float(v)
    return None


def fetch_heights(entities, base_url=None, max_n=200, workers=8, timeout=20):
    """{entity id: lidar height} for the tall categories (one detail call each, in parallel)."""
    base = (base_url or os.environ.get("DEEPGIS_WORLD_URL") or DEFAULT_BASE_URL).rstrip("/")
    ids = [e["id"] for e in entities if e.get("category") in LIDAR_CATEGORIES][:max_n]

    def one(eid):
        req = urllib.request.Request(f"{base}{ENTITIES_PATH}/{eid}", headers={"Accept": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                return eid, lidar_height(json.loads(resp.read().decode("utf-8")))
        except (urllib.error.URLError, urllib.error.HTTPError, TimeoutError, OSError, ValueError):
            return eid, None

    with ThreadPoolExecutor(max_workers=workers) as pool:
        return {eid: h for eid, h in pool.map(one, ids) if h is not None}


# ---------------------------------------------------------------- geometry
def enu(lat0, lon0, lat, lon):
    return (math.radians(lon - lon0) * 6371000.0 * math.cos(math.radians(lat0)),
            math.radians(lat - lat0) * 6371000.0)


def area(pts):
    return 0.5 * sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))


def centroid(pts):
    a = area(pts)
    if abs(a) < 1e-9:
        return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
    cx = sum((x1 + x2) * (x1 * y2 - x2 * y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))
    cy = sum((y1 + y2) * (x1 * y2 - x2 * y1) for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))
    return cx / (6 * a), cy / (6 * a)


def inside(pt, pts):
    x, y, hit = pt[0], pt[1], False
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


def _dp(pts, tol):
    if len(pts) < 3:
        return pts
    (x1, y1), (x2, y2) = pts[0], pts[-1]
    L = math.hypot(x2 - x1, y2 - y1) or 1e-9
    d = [abs((x2 - x1) * (y1 - y) - (x1 - x) * (y2 - y1)) / L for x, y in pts[1:-1]]
    i = max(range(len(d)), key=d.__getitem__)
    if d[i] <= tol:
        return [pts[0], pts[-1]]
    return _dp(pts[:i + 2], tol)[:-1] + _dp(pts[i + 1:], tol)


def simplify(pts, tol=0.35, max_pts=40):
    """Douglas-Peucker on a closed ring (split at the farthest pair), tolerance raised until short enough."""
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) < 4:
        return pts
    j = max(range(len(pts)), key=lambda k: (pts[k][0] - pts[0][0]) ** 2 + (pts[k][1] - pts[0][1]) ** 2)
    while True:
        out = _dp(pts[:j + 1], tol)[:-1] + _dp(pts[j:] + [pts[0]], tol)[:-1]
        if len(out) <= max_pts or tol > 5:
            return out
        tol *= 1.5


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def convex_hull(pts):
    p = sorted(set(pts))
    if len(p) < 3:
        return p
    lo, hi = [], []
    for q in p:
        while len(lo) >= 2 and _cross(lo[-2], lo[-1], q) <= 0:
            lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(hi) >= 2 and _cross(hi[-2], hi[-1], q) <= 0:
            hi.pop()
        hi.append(q)
    return lo[:-1] + hi[:-1]


def self_intersects(pts):
    n = len(pts)
    segs = [(pts[i], pts[(i + 1) % n]) for i in range(n)]
    for i in range(n):
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue
            (a, b), (c, d) = segs[i], segs[j]
            if (_cross(a, b, c) * _cross(a, b, d) < 0) and (_cross(c, d, a) * _cross(c, d, b) < 0):
                return True
    return False


def clean_ring(pts):
    """Simplified, counter-clockwise, simple ring with >= 3 points (convex hull if it self-intersects)."""
    ring = simplify(pts)
    if len(ring) < 3:
        return None
    if self_intersects(ring):
        ring = convex_hull(ring)
    if len(ring) < 3 or abs(area(ring)) < 0.2:
        return None
    if area(ring) < 0:
        ring = ring[::-1]
    return ring


def min_rect(pts):
    """(cx, cy, length, width, yaw): smallest-area rectangle with a side on a hull edge."""
    hull = convex_hull(pts) or pts
    best = None
    for (x1, y1), (x2, y2) in zip(hull, hull[1:] + hull[:1]):
        if math.hypot(x2 - x1, y2 - y1) < 1e-6:
            continue
        a = math.atan2(y2 - y1, x2 - x1)
        c, s = math.cos(a), math.sin(a)
        u = [x * c + y * s for x, y in hull]
        v = [-x * s + y * c for x, y in hull]
        ar = (max(u) - min(u)) * (max(v) - min(v))
        if best is None or ar < best[0]:
            mu, mv = (max(u) + min(u)) / 2, (max(v) + min(v)) / 2
            best = (ar, mu * c - mv * s, mu * s + mv * c, max(u) - min(u), max(v) - min(v), a)
    if best is None:
        x, y = centroid(pts)
        return x, y, 0.5, 0.5, 0.0
    _, cx, cy, L, W, a = best
    return (cx, cy, L, W, a) if L >= W else (cx, cy, W, L, a + math.pi / 2)


# ---------------------------------------------------------------- SDF pieces
def _label(cat):
    return (f'<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">'
            f'<label>{CLASS_IDS.get(cat, 0)}</label></plugin>')


def _mat(color):
    return f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"


def _polyline(ring, height, cx, cy):
    pts = "".join(f"<point>{x - cx:.3f} {y - cy:.3f}</point>" for x, y in ring)
    return f"<polyline>{pts}<height>{height:.3f}</height></polyline>"


def _visual(name, geom, color, cat, pose="0 0 0 0 0 0"):
    return f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>{_mat(color)}{_label(cat)}</visual>'


def _collision(name, geom, pose="0 0 0 0 0 0"):
    return f'<collision name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry></collision>'


def _model(name, x, y, z, yaw, body):
    return (f'    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{body}</link></model>\n')


# ---------------------------------------------------------------- objects
def build_object(ent, ring, height, collide, roof_z=None):
    """(sdf model xml, manifest record) for one entity; ring in ENU metres."""
    cat = ent["category"]
    cx, cy = centroid(ring)
    rx, ry, L, W, yaw = min_rect(ring)
    name = f"sg_{cat}_{ent['id']}"
    rec = {"id": name, "entity_id": ent["id"], "category": cat, "score": ent.get("score"),
           "p_exists": ent.get("p_exists"), "center": [round(rx, 3), round(ry, 3), 0.0],
           "size": [round(L, 3), round(W, 3), 0.0], "yaw": round(yaw % (2 * math.pi), 4),
           "polygon": [[round(x, 3), round(y, 3)] for x, y in ring], "collision": collide}
    parts = []
    if cat in ("house", "building"):
        h = height or DEFAULT_HEIGHT[cat]
        geom = _polyline(ring, h, cx, cy)
        parts += [_visual("walls", geom, COLORS[cat], cat),
                  _visual("roof", _polyline(ring, 0.15, cx, cy), COLORS["roof"], cat, f"0 0 {h:.3f} 0 0 0")]
        if collide:
            parts.append(_collision("c", geom))
        rec["center"][2], rec["size"][2], rec["height_source"] = h / 2, h, "lidar" if height else "default"
        return _model(name, cx, cy, 0.0, 0.0, "".join(parts)), rec
    if cat == "tree":
        r = max(0.8, min(7.0, math.sqrt(abs(area(ring)) / math.pi)))
        h = max(height or max(3.0, min(14.0, 2.0 * r + 2.0)), CROWN_CLEARANCE + 1.6)
        # the crown's underside stays CROWN_CLEARANCE up, so a wide, short canopy is flattened rather than
        # brought down to the ground
        rv = max(0.8, min(r, 0.45 * h, (h - CROWN_CLEARANCE) / 2))
        trunk_r = max(0.12, min(0.4, 0.08 * r))
        trunk_h = h - 2 * rv
        trunk = f"<cylinder><radius>{trunk_r:.3f}</radius><length>{trunk_h + rv:.3f}</length></cylinder>"
        crown = f"<ellipsoid><radii>{r:.3f} {r:.3f} {rv:.3f}</radii></ellipsoid>"
        tpose, cpose = f"0 0 {(trunk_h + rv) / 2:.3f} 0 0 0", f"0 0 {h - rv:.3f} 0 0 0"
        parts += [_visual("trunk", trunk, COLORS["trunk"], cat, tpose), _visual("crown", crown, COLORS["crown"], cat, cpose)]
        if collide:
            parts.append(_collision("trunk", trunk, tpose))       # foliage is not rigid: only the trunk stops a vehicle
        rec["center"], rec["size"] = [round(cx, 3), round(cy, 3), h / 2], [2 * r, 2 * r, h]
        rec["height_source"] = "lidar" if height else "default"
        return _model(name, cx, cy, 0.0, 0.0, "".join(parts)), rec
    if cat == "vegetation_other":
        a = abs(area(ring))
        if a < 25.0:
            r = max(0.4, min(2.5, math.sqrt(a / math.pi)))
            rv = max(0.35, min(0.8, 0.6 * r))
            g = f"<ellipsoid><radii>{r:.3f} {r:.3f} {rv:.3f}</radii></ellipsoid>"
            parts.append(_visual("shrub", g, COLORS["shrub"], cat, f"0 0 {rv * 0.8:.3f} 0 0 0"))
            if collide:
                parts.append(_collision("c", g, f"0 0 {rv * 0.8:.3f} 0 0 0"))
            rec["shape"], rec["center"], rec["size"] = "shrub", [round(cx, 3), round(cy, 3), rv], [2 * r, 2 * r, 1.8 * rv]
            return _model(name, cx, cy, 0.0, 0.0, "".join(parts)), rec
        parts.append(_visual("lawn", _polyline(ring, 0.03, cx, cy), COLORS["lawn"], cat))
        rec["shape"], rec["collision"], rec["size"][2] = "lawn", False, 0.03
        return _model(name, cx, cy, 0.005, 0.0, "".join(parts)), rec
    if cat == "vehicle":
        L, W = max(3.2, min(6.0, L)), max(1.5, min(2.2, W))
        body = f"<box><size>{L:.3f} {W:.3f} 0.75</size></box>"
        cabin = f"<box><size>{0.55 * L:.3f} {0.9 * W:.3f} 0.55</size></box>"
        parts += [_visual("body", body, COLORS["car_body"], cat, "0 0 0.70 0 0 0"),
                  _visual("cabin", cabin, COLORS["car_cabin"], cat, f"{-0.08 * L:.3f} 0 1.35 0 0 0")]
        for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            wheel = "<cylinder><radius>0.33</radius><length>0.22</length></cylinder>"
            parts.append(_visual(f"wheel{k}", wheel, COLORS["wheel"], cat,
                                 f"{sx * 0.34 * L:.3f} {sy * (W / 2 - 0.08):.3f} 0.33 1.5708 0 0"))
        if collide:
            parts.append(_collision("c", f"<box><size>{L:.3f} {W:.3f} 1.5</size></box>", "0 0 0.80 0 0 0"))
        rec["center"], rec["size"] = [round(rx, 3), round(ry, 3), 0.8], [L, W, 1.6]
        return _model(name, rx, ry, 0.0, yaw, "".join(parts)), rec
    if cat == "pool":
        parts.append(_visual("water", _polyline(ring, 0.06, cx, cy), COLORS["pool"], cat))
        if collide:
            parts.append(_collision("c", _polyline(ring, 0.5, cx, cy)))
        rec["size"][2] = 0.06
        return _model(name, cx, cy, 0.0, 0.0, "".join(parts)), rec
    if cat == "solar_panel":
        z = roof_z if roof_z is not None else 1.2
        panel = f"<box><size>{max(L, 1.0):.3f} {max(W, 0.8):.3f} 0.05</size></box>"
        parts.append(_visual("panel", panel, COLORS["panel"], cat, f"0 0 {z + 0.3:.3f} 0.26 0 0"))
        if roof_z is None:
            post = "<cylinder><radius>0.05</radius><length>1.2</length></cylinder>"
            parts.append(_visual("post", post, COLORS["post"], cat, "0 0 0.6 0 0 0"))
            if collide:
                parts.append(_collision("c", panel, f"0 0 {z + 0.3:.3f} 0.26 0 0"))
        rec["center"][2], rec["mount"] = z + 0.3, "roof" if roof_z is not None else "ground"
        return _model(name, rx, ry, 0.0, yaw, "".join(parts)), rec
    if cat in FLAT:
        h = FLAT[cat]
        parts.append(_visual("surface", _polyline(ring, h, cx, cy), COLORS[cat], cat))
        rec["collision"], rec["size"][2] = False, h
        return _model(name, cx, cy, 0.002, 0.0, "".join(parts)), rec
    if cat == "unknown":
        parts.append(_visual("unknown", _polyline(ring, 1.0, cx, cy), COLORS["unknown"], cat))
        rec["collision"], rec["size"][2] = False, 1.0
        return _model(name, cx, cy, 0.0, 0.0, "".join(parts)), rec
    return None, None


def _rect_at(x, y, rects):
    for r in rects:
        ox, oy, hx, hy, a = r[:5]
        c, s = math.cos(-a), math.sin(-a)
        dx, dy = x - ox, y - oy
        if abs(dx * c - dy * s) < hx and abs(dx * s + dy * c) < hy:
            return r
    return None


def _in_rects(x, y, rects):
    return _rect_at(x, y, rects) is not None


_MODEL_RE = re.compile(r'<model name="([^"]+)">(.*?)</model>', re.S)
_POSE_RE = re.compile(r"<pose>\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+[-\d.eE+]+\s+[-\d.eE+]+\s+[-\d.eE+]+\s+([-\d.eE+]+)\s*</pose>")
_BOX_RE = re.compile(r"<box>\s*<size>\s*([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s*</size>")


def world_rects(text, prefixes=("prop_", "unk_"), margin=0.5):
    """Footprints (x, y, half x, half y, yaw, top z) of a world's own static box models, e.g. OSM boxes
    and planted test objects, so scene-graph solids are not put inside them."""
    out = []
    for name, body in _MODEL_RE.findall(text):
        if not name.startswith(prefixes):
            continue
        pose, box = _POSE_RE.search(body), _BOX_RE.search(body)
        if pose and box:
            out.append((float(pose.group(1)), float(pose.group(2)), float(box.group(1)) / 2 + margin,
                        float(box.group(2)) / 2 + margin, float(pose.group(3)), float(box.group(3))))
    return out


def scene_models(entities, origin_lat, origin_lon, *, heights=None, osm_props=None, occupied=None,
                 half_extent_m=None, include_unknown=False, spawn_clear_m=4.0, max_models=MAX_MODELS):
    """(models xml, manifest) for world-model entities around the origin. ``occupied``: footprints
    (x, y, half x, half y, yaw) already in the world; solid objects centred in one are skipped."""
    heights = heights or {}
    osm_rects = []
    for p in osm_props or []:
        if p.get("class") == "building":
            x, y = enu(origin_lat, origin_lon, p["lat"], p["lon"])
            size = p["size_m"]
            osm_rects.append((x, y, size[0] / 2 + 0.5, size[1] / 2 + 0.5, math.radians(p.get("yaw_deg", 0)),
                              size[2] if len(size) > 2 else None))
    occupied = list(occupied or [])

    def roof_of(x, y, rects):
        r = _rect_at(x, y, rects)
        return r[5] if r is not None and len(r) > 5 else None

    def in_osm(x, y):
        return _in_rects(x, y, osm_rects) or _in_rects(x, y, occupied)

    cand = []
    for e in entities:
        cat = e.get("category")
        if cat not in CLASS_IDS or (cat == "unknown" and not include_unknown) or e.get("retired"):
            continue
        if (e.get("score") or 0) < MIN_SCORE.get(cat, 0.3) or (e.get("p_exists") or 0) < MIN_P_EXISTS:
            continue
        poly = e.get("geo_polygon") or []
        try:
            pts = [enu(origin_lat, origin_lon, float(lat), float(lon)) for lon, lat in poly]
        except (TypeError, ValueError):
            continue
        ring = clean_ring(pts)
        if not ring:
            continue
        cx, cy = centroid(ring)
        if half_extent_m and (abs(cx) > half_extent_m or abs(cy) > half_extent_m):
            continue
        if cat in ("house", "building") and in_osm(cx, cy):
            continue
        if cat not in FLAT and cat not in ("vegetation_other", "solar_panel") and _in_rects(cx, cy, occupied):
            continue
        cand.append((e, ring, abs(area(ring)), (cx, cy)))
    # same-category duplicates: drop an object whose centre lies in a larger one of its category
    cand.sort(key=lambda t: -t[2])
    kept = []
    for e, ring, a, c in cand:
        if any(k[0]["category"] == e["category"] and inside(c, k[1]) for k in kept):
            continue
        kept.append((e, ring, a, c))
    order = {"house": 0, "building": 0, "tree": 1, "vehicle": 2, "pool": 3, "solar_panel": 4,
             "vegetation_other": 5, "road": 6, "parking_lot": 6, "pavement": 7, "unknown": 8}
    kept.sort(key=lambda t: (order.get(t[0]["category"], 9), -t[2]))
    kept = kept[:max_models]
    roofs = [(ring, heights.get(e["id"]) or DEFAULT_HEIGHT[e["category"]])
             for e, ring, _, _ in kept if e["category"] in ("house", "building")]
    xml, manifest = [], []
    for e, ring, _, (cx, cy) in kept:
        collide = math.hypot(cx, cy) > spawn_clear_m and not inside((0.0, 0.0), ring)
        roof_z = None
        if e["category"] == "solar_panel":
            roof_z = next((h for r, h in roofs if inside((cx, cy), r)), None)
            if roof_z is None:
                roof_z = roof_of(cx, cy, osm_rects) or roof_of(cx, cy, occupied)
        model, rec = build_object(e, ring, heights.get(e["id"]), collide, roof_z)
        if model:
            xml.append(model)
            manifest.append(rec)
    return "".join(xml), manifest


def models_in_job(job, osm_props=None, base_url=None, with_heights=True):
    """(xml, manifest) for a create-twin job: its bbox, look_at origin, OSM buildings to defer to."""
    from .osm_buildings import bbox_from_job
    box = bbox_from_job(job)
    look = (job or {}).get("look_at") or {}
    if not box or not isinstance(look.get("lat"), (int, float)):
        return "", []
    ents = fetch_entities(box, base_url)
    heights = fetch_heights(ents, base_url) if with_heights and ents else {}
    half = max(float(job.get("width_m") or 150), float(job.get("length_m") or 150)) / 2
    return scene_models(ents, look["lat"], look["lon"], heights=heights, osm_props=osm_props, half_extent_m=half)


_SG_MODEL_RE = re.compile(r'\s*<model name="sg_[^"]*">.*?</model>\n?', re.S)


def splice_world(text, models_xml):
    """Replace any earlier scene-graph models in a world with these (idempotent)."""
    text = _SG_MODEL_RE.sub("\n", text)
    return text.replace("</world>", models_xml + "  </world>", 1) if "</world>" in text else text


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lat", type=float, required=True)
    ap.add_argument("--lon", type=float, required=True)
    ap.add_argument("--size", type=float, default=200.0, help="patch side, metres")
    ap.add_argument("--world", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--manifest", default="")
    ap.add_argument("--base-url", default=None)
    ap.add_argument("--osm", action="store_true", help="defer to OSM buildings in the patch")
    ap.add_argument("--include-unknown", action="store_true")
    a = ap.parse_args(argv)
    job = {"look_at": {"lat": a.lat, "lon": a.lon}, "width_m": a.size, "length_m": a.size}
    osm = []
    if a.osm:
        from .osm_buildings import buildings_in_job
        osm = buildings_in_job(job)
    from .osm_buildings import bbox_from_job
    ents = fetch_entities(bbox_from_job(job), a.base_url)
    heights = fetch_heights(ents, a.base_url) if ents else {}
    with open(a.world, encoding="utf-8") as f:
        text = f.read()
    xml, manifest = scene_models(ents, a.lat, a.lon, heights=heights, osm_props=osm, occupied=world_rects(text),
                                 half_extent_m=a.size / 2, include_unknown=a.include_unknown)
    with open(a.out, "w", encoding="utf-8") as f:
        f.write(splice_world(text, xml))
    counts = {}
    for r in manifest:
        counts[r["category"]] = counts.get(r["category"], 0) + 1
    if a.manifest:
        with open(a.manifest, "w", encoding="utf-8") as f:
            json.dump({"frame": "world ENU, metres", "source": "deepgis world model", "class_ids": CLASS_IDS,
                       "n_entities": len(ents), "lidar_heights": len(heights), "objects": manifest}, f, indent=1)
    print(json.dumps({"entities": len(ents), "models": len(manifest), "lidar_heights": len(heights),
                      "by_category": counts}))


if __name__ == "__main__":
    main()
