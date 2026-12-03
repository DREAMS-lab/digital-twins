import math
import unittest
import xml.etree.ElementTree as ET

from twin_builder import scene_graph_props as sg

LAT0, LON0 = 33.40, -111.90


def geo(ring_m):
    """ENU metres -> [lon, lat] ring like the world-model API returns."""
    out = []
    for x, y in ring_m:
        lat = LAT0 + math.degrees(y / 6371000.0)
        lon = LON0 + math.degrees(x / (6371000.0 * math.cos(math.radians(LAT0))))
        out.append([lon, lat])
    return out + out[:1]


def rect(cx, cy, w, h):
    return [(cx - w / 2, cy - h / 2), (cx + w / 2, cy - h / 2), (cx + w / 2, cy + h / 2), (cx - w / 2, cy + h / 2)]


def staircase(cx, cy, r, step=0.3):
    """A disc outline traced on a pixel grid, like a segmentation mask."""
    pts = []
    for k in range(64):
        a = 2 * math.pi * k / 64
        pts.append((round((cx + r * math.cos(a)) / step) * step, round((cy + r * math.sin(a)) / step) * step))
    return pts


def ent(eid, cat, ring, score=0.6, p=0.9):
    return {"id": eid, "category": cat, "score": score, "p_exists": p, "geo_polygon": geo(ring)}


class SceneGraphPropsTests(unittest.TestCase):
    def models(self, ents, **kw):
        xml, man = sg.scene_models(ents, LAT0, LON0, **kw)
        root = ET.fromstring(f"<world>{xml}</world>")
        return {m.get("name"): m for m in root.findall("model")}, {r["id"]: r for r in man}

    def test_categories_become_shapes_with_labels(self):
        ents = [ent(1, "house", rect(20, 0, 12, 9)), ent(2, "tree", staircase(-15, 5, 3.0)),
                ent(3, "vehicle", rect(10, -12, 4.6, 1.9)), ent(4, "pool", rect(-20, -20, 8, 4)),
                ent(5, "road", rect(0, 30, 60, 7)), ent(6, "vegetation_other", rect(30, 30, 10, 10)),
                ent(7, "vegetation_other", staircase(-30, 10, 1.0))]
        models, man = self.models(ents, heights={1: 6.2})
        self.assertEqual(set(models), {"sg_house_1", "sg_tree_2", "sg_vehicle_3", "sg_pool_4", "sg_road_5",
                                       "sg_vegetation_other_6", "sg_vegetation_other_7"})
        house = models["sg_house_1"]
        self.assertIsNotNone(house.find(".//polyline"))
        self.assertAlmostEqual(float(house.find(".//polyline/height").text), 6.2, places=2)
        self.assertEqual(man["sg_house_1"]["height_source"], "lidar")
        self.assertIsNotNone(models["sg_tree_2"].find(".//ellipsoid"))
        self.assertEqual(len(models["sg_vehicle_3"].findall(".//cylinder")), 4)
        self.assertIsNone(models["sg_road_5"].find(".//collision"))
        self.assertEqual(man["sg_vegetation_other_6"]["shape"], "lawn")
        self.assertEqual(man["sg_vegetation_other_7"]["shape"], "shrub")
        labels = {m: {int(l.text) for l in e.iter("label")} for m, e in models.items()}
        self.assertEqual(labels["sg_house_1"], {sg.CLASS_IDS["house"]})
        self.assertEqual(labels["sg_vehicle_3"], {sg.CLASS_IDS["vehicle"]})

    def test_outline_is_simplified_and_counter_clockwise(self):
        _, man = self.models([ent(1, "pool", staircase(0, 20, 4.0)[::-1])])
        poly = man["sg_pool_1"]["polygon"]
        self.assertLessEqual(len(poly), 40)
        self.assertGreater(sg.area([tuple(p) for p in poly]), 0)

    def test_self_intersecting_outline_falls_back_to_hull(self):
        bow = [(10, 10), (16, 16), (16, 10), (10, 16)]
        ring = sg.clean_ring(bow)
        self.assertFalse(sg.self_intersects(ring))
        self.assertGreater(sg.area(ring), 0)

    def test_filters_osm_spawn_unknown_and_duplicates(self):
        osm = [{"class": "building", "lat": LAT0, "lon": LON0 + math.degrees(40 / (6371000 * math.cos(math.radians(LAT0)))),
                "yaw_deg": 0.0, "size_m": [14.0, 10.0, 8.0]}]
        ents = [ent(1, "house", rect(40, 0, 12, 8)),            # under an OSM building
                ent(2, "tree", staircase(0.5, 0.5, 2.0)),        # on the spawn: no collision
                ent(3, "unknown", rect(10, 10, 3, 3)),           # unknown: off by default
                ent(4, "vehicle", rect(12, -12, 4.5, 1.8), score=0.1),   # low category probability
                ent(5, "tree", staircase(-20, 0, 3.0)), ent(6, "tree", staircase(-20.3, 0.2, 1.5))]
        models, man = self.models(ents, osm_props=osm)
        self.assertEqual(set(models), {"sg_tree_2", "sg_tree_5"})
        self.assertFalse(man["sg_tree_2"]["collision"])
        self.assertIsNone(models["sg_tree_2"].find(".//collision"))
        models, _ = self.models(ents, osm_props=osm, include_unknown=True)
        self.assertIn("sg_unknown_3", models)

    def test_wide_short_tree_leaves_room_under_the_crown(self):
        models, man = self.models([ent(1, "tree", staircase(20, 20, 7.5))], heights={1: 4.9})
        m = models["sg_tree_1"]
        crown = next(v for v in m.iter("visual") if v.get("name") == "crown")
        z = float(crown.find("pose").text.split()[2])
        rv = float(crown.find(".//radii").text.split()[2])
        self.assertGreaterEqual(z - rv, sg.CROWN_CLEARANCE - 1e-6)
        self.assertEqual([c.get("name") for c in m.iter("collision")], ["trunk"])

    def test_solar_panel_sits_on_the_roof_below(self):
        ents = [ent(1, "house", rect(20, 20, 14, 10)), ent(2, "solar_panel", rect(21, 21, 3, 2))]
        _, man = self.models(ents, heights={1: 5.0})
        self.assertEqual(man["sg_solar_panel_2"]["mount"], "roof")
        self.assertAlmostEqual(man["sg_solar_panel_2"]["center"][2], 5.3, places=2)

    def test_solar_panel_on_an_osm_roof(self):
        osm = [{"class": "building", "lat": LAT0, "lon": LON0 + math.degrees(40 / (6371000 * math.cos(math.radians(LAT0)))),
                "yaw_deg": 0.0, "size_m": [14.0, 10.0, 6.5]}]
        _, man = self.models([ent(1, "solar_panel", rect(41, 1, 3, 2))], osm_props=osm)
        self.assertEqual(man["sg_solar_panel_1"]["mount"], "roof")
        self.assertAlmostEqual(man["sg_solar_panel_1"]["center"][2], 6.8, places=2)

    def test_world_models_block_solids_but_not_surfaces(self):
        world = ('<world><model name="unk_car_0"><static>true</static><pose>15 15 0.75 0 0 0.3</pose>'
                 '<link name="l"><visual name="v"><geometry><box><size>4.5 1.8 1.5</size></box></geometry>'
                 '</visual></link></model></world>')
        occ = sg.world_rects(world)
        self.assertEqual(len(occ), 1)
        ents = [ent(1, "vehicle", rect(15, 15, 4.5, 1.8)), ent(2, "pavement", rect(15, 15, 20, 20))]
        models, _ = self.models(ents, occupied=occ)
        self.assertEqual(set(models), {"sg_pavement_2"})

    def test_splice_is_idempotent(self):
        world = '<sdf version="1.9"><world name="w"><model name="ground_plane"/></world></sdf>'
        xml, _ = sg.scene_models([ent(1, "pool", rect(9, 9, 4, 3))], LAT0, LON0)
        once = sg.splice_world(world, xml)
        twice = sg.splice_world(once, xml)
        self.assertEqual(twice.count('name="sg_pool_1"'), 1)
        self.assertIn('name="ground_plane"', twice)

    def test_lidar_height_reads_p90(self):
        det = {"layers": [{"layer": "ndvi"}, {"layer": "height", "latest": {"value": 5.1, "p90": 7.6}}]}
        self.assertEqual(sg.lidar_height(det), 7.6)
        self.assertIsNone(sg.lidar_height({"layers": []}))


if __name__ == "__main__":
    unittest.main()
