import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

from gimbal_profile import INFO_TOPIC, NAME, TOPIC, generate, make_profile


# Minimal deployed camera facts, plus deliberately non-default intrinsics to
# catch reconstructing the lens or accidentally copying another link's camera.
STOCK = b"""<sdf version="1.9"><model name="gimbal">
<link name="decoy"><sensor type="camera" name="camera"/></link>
<link name="camera_link"><sensor name="camera_imu" type="imu"/>
<sensor name="camera" type="camera"><pose>-0.074 0 -0.162 0 0 3.14</pose>
<camera><horizontal_fov>2.0</horizontal_fov><lens><intrinsics>
<fx>480.5</fx><fy>481.0</fy><cx>632</cx><cy>353</cy><s>0</s>
</intrinsics></lens><image><format>R8G8B8</format><format>R8G8B8</format>
<width>1280</width><height>720</height></image><clip><near>0.05</near><far>15000</far></clip>
<camera_info_topic>/rgb_info</camera_info_topic></camera>
<always_on>1</always_on><update_rate>30</update_rate><visualize>true</visualize>
<plugin name="recorder" filename="recorder"/></sensor></link></model></sdf>"""


def canonical(element):
    return ET.canonicalize(ET.tostring(element), strip_text=True)


class GimbalProfileTests(unittest.TestCase):
    def test_only_mono_sibling_added_and_rgb_unchanged(self):
        source = ET.fromstring(STOCK)
        out = ET.fromstring(make_profile(STOCK))
        link = out.find("model/link[@name='camera_link']")
        rgb = link.find("sensor[@name='camera']")
        mono = link.find(f"sensor[@name='{NAME}']")
        self.assertEqual(mono.get("type"), "camera")
        for field in ("pose", "camera/horizontal_fov", "camera/clip", "camera/lens",
                      "camera/image/width", "camera/image/height"):
            self.assertEqual(canonical(mono.find(field)), canonical(rgb.find(field)))
        self.assertEqual([x.text for x in mono.findall("camera/image/format")], ["L8"])
        self.assertEqual(mono.findtext("topic"), TOPIC)
        self.assertEqual(mono.findtext("camera/camera_info_topic"), INFO_TOPIC)
        self.assertEqual(mono.findtext("update_rate"), "120")
        self.assertIsNone(mono.find("plugin"))
        link.remove(mono)
        self.assertEqual(canonical(out), canonical(source))

    def test_input_can_be_profiled_without_accumulating_sensors(self):
        first = make_profile(STOCK)
        self.assertEqual(make_profile(first), first)
        self.assertEqual(make_profile(first, 90), make_profile(STOCK, 90))

    def test_rejects_wrong_consumer_or_conflicting_sensor(self):
        for invalid in (
            STOCK.replace(b'link name="camera_link"', b'link name="bad"'),
            STOCK.replace(b'model name="gimbal"', b'model name="x500_gimbal"'),
            STOCK.replace(b"</sdf>", b"<world name='shared'/></sdf>"),
            STOCK.replace(b">30<", b">15<"),
            STOCK.replace(b">720<", b">480<"),
            STOCK.replace(b">R8G8B8<", b">L8<", 1),
            STOCK.replace(b"/rgb_info", TOPIC.encode()),
            STOCK.replace(b'name="camera_imu"', f'name="{NAME}"'.encode()),
            STOCK.replace(b'name="decoy">', f'name="decoy"><sensor name="{NAME}"/>'.encode()),
            make_profile(STOCK).replace(b">L8<", b">R8G8B8<"),
            make_profile(STOCK).replace(b"<topic>", b"<plugin name='other' filename='other'/><topic>"),
        ):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                make_profile(invalid)

    def test_rejects_invalid_rate(self):
        for hz in (0, 30, -120, float("nan"), float("inf")):
            with self.subTest(hz=hz), self.assertRaises(ValueError):
                make_profile(STOCK, hz)

    def test_overlay_refresh_is_atomic_and_does_not_touch_stock_or_alias(self):
        with TemporaryDirectory() as tmp:
            source = Path(tmp, "gimbal", "model.sdf")
            source.parent.mkdir()
            source.write_bytes(STOCK)
            output = Path(tmp, "overlay", "gimbal", "model.sdf")
            generate(source, output)
            ino = output.stat().st_ino
            generate(source, output)
            self.assertEqual(output.stat().st_ino, ino)
            generate(source, output, 96)
            self.assertEqual(output.read_bytes(), make_profile(STOCK, 96))
            hard = Path(tmp, "hard.sdf")
            os.link(source, hard)
            sym = Path(tmp, "sym.sdf")
            sym.symlink_to(source)
            stock_copy = Path(tmp, "another-stock.sdf")
            stock_copy.write_bytes(STOCK)
            for dest in (hard, sym, source, stock_copy):
                with self.subTest(dest=dest), self.assertRaises(ValueError):
                    generate(source, dest)
            self.assertEqual(source.read_bytes(), STOCK)


if __name__ == "__main__":
    unittest.main()
