#!/usr/bin/env python3
"""Generate a private PX4 gimbal/model.sdf copy with an extra EVK4 render camera.

Use the overlay only in the Kestrel simulator process. The absolute topic is
for one Kestrel per Gazebo partition, not a change to the shared gimbal model.
Keep the stock model.config and meshes available alongside the output in the
overlay (copies or symlinks are fine). Do not symlink the output SDF.
"""

import argparse
from copy import deepcopy
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET


NAME = "evk4_render"
TOPIC = "/kestrel/evk4/render"
INFO_TOPIC = TOPIC + "/camera_info"


def one(parent, path):
    entries = parent.findall(path)
    if len(entries) != 1:
        raise ValueError(f"expected exactly one {path} in {parent.tag}, got {len(entries)}")
    return entries[0]


def parse(data):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True, insert_pis=True))
    return ET.fromstring(data, parser=parser)


def is_render_sensor(sensor):
    """Distinguish our reusable slot from an unrelated sensor with the same name."""
    required = {"topic": TOPIC, "camera/camera_info_topic": INFO_TOPIC,
                "camera/image/format": "L8", "camera/image/width": "1280", "camera/image/height": "720"}
    return (sensor.get("name") == NAME and sensor.get("type") == "camera"
            and sensor.find("plugin") is None
            and all([e.text.strip() if e.text else "" for e in sensor.findall(tag)] == [value]
                    for tag, value in required.items()))


def make_profile(data, rate_hz=120):
    """Return profiled SDF bytes; accept stock input or our own earlier profile."""
    if not math.isfinite(rate_hz) or rate_hz <= 30:
        raise ValueError("the EVK4 render rate must be finite and greater than 30 Hz")
    root = parse(data)
    if root.tag != "sdf" or root.find("world") is not None:
        raise ValueError("input must be the standalone PX4 gimbal model, not a world")
    model = one(root, "model")
    if model.get("name") != "gimbal":
        raise ValueError("expected the standalone PX4 model named 'gimbal'")
    link = one(model, "link[@name='camera_link']")
    rgb = one(link, "sensor[@name='camera']")
    optics = one(rgb, "camera")
    image = one(optics, "image")
    if (rgb.get("type") != "camera" or float(one(rgb, "update_rate").text or "nan") != 30
            or int(one(image, "width").text or 0) != 1280
            or int(one(image, "height").text or 0) != 720):
        raise ValueError("expected stock 30 Hz 1280x720 RGB camera on camera_link")
    # PX4's deployed copy contains two identical <format> tags. Keep them on
    # the original sensor, but emit only one on the new monochrome camera.
    if any((f.text or "").strip() not in ("R8G8B8", "RGB_INT8") for f in image.findall("format")):
        raise ValueError("source sensor is not RGB8")

    extra = ET.Element("sensor", name=NAME, type="camera")
    for tag in ("pose", "gz_frame_id", "frame_id"):
        if rgb.find(tag) is not None:
            extra.append(deepcopy(one(rgb, tag)))
    camera = deepcopy(optics)
    extra.append(camera)
    # Copy the optics, not callbacks/recording/trigger endpoints used by RGB.
    for tag in ("camera_info_topic", "save", "triggered", "trigger_topic"):
        for child in camera.findall(tag):
            camera.remove(child)
    mono = camera.find("image")
    mono.find("width").text = "1280"
    mono.find("height").text = "720"
    for child in mono.findall("format"):
        mono.remove(child)
    ET.SubElement(mono, "format").text = "L8"
    ET.SubElement(camera, "camera_info_topic").text = INFO_TOPIC
    ET.SubElement(extra, "always_on").text = "1"
    ET.SubElement(extra, "update_rate").text = str(int(rate_hz)) if int(rate_hz) == rate_hz else str(rate_hz)
    ET.SubElement(extra, "visualize").text = "false"
    ET.SubElement(extra, "topic").text = TOPIC

    existing = model.findall(f".//sensor[@name='{NAME}']")
    if existing:
        if (len(existing) != 1 or existing[0] not in list(link)
                or not is_render_sensor(existing[0])):
            raise ValueError(f"conflicting sensor named {NAME}")
        link.remove(existing[0])
    for element in model.iter():
        if element.tag in ("topic", "camera_info_topic") and (element.text or "").strip() in (TOPIC, INFO_TOPIC):
            raise ValueError("another consumer or sensor already uses the reserved render topic")
    link.insert(list(link).index(rgb) + 1, extra)
    ET.indent(extra, space="  ", level=3)
    extra.tail = rgb.tail
    return ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"


def generate(source, output, rate_hz=120):
    """Write atomically; refuse aliases of the source and unrelated output files."""
    source, output = Path(source), Path(output)
    if (output.is_symlink() or source.resolve() == output.resolve()
            or (output.exists() and source.samefile(output))):
        raise ValueError("output must be a separate overlay file, never the source or a symlink")
    data = make_profile(source.read_bytes(), rate_hz)
    if output.exists():
        old = output.read_bytes()
        if old == data:
            return
        # A previous profile may be regenerated (new rate or upstream model).
        # An accidental path to another stock model must never overwrite it.
        old_sensors = parse(old).findall(f"./model[@name='gimbal']/link[@name='camera_link']/sensor[@name='{NAME}']")
        if len(old_sensors) != 1 or not is_render_sensor(old_sensors[0]):
            raise ValueError(f"output already exists and is not an EVK4 overlay: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=output.parent, delete=False) as tmp:
        try:
            os.fchmod(tmp.fileno(), source.stat().st_mode & 0o666)
            tmp.write(data)
            tmp.close()
            os.replace(tmp.name, output)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("source", type=Path, help="stock PX4 gimbal/model.sdf")
    parser.add_argument("output", type=Path, help="new or previously generated overlay SDF")
    parser.add_argument("--rate-hz", type=float, default=120, help="requested sim-time mono Hz (default: 120)")
    args = parser.parse_args()
    try:
        generate(args.source, args.output, args.rate_hz)
    except (OSError, ValueError, ET.ParseError) as exc:
        parser.exit(2, f"{parser.prog}: {exc}\n")


if __name__ == "__main__":
    main()
