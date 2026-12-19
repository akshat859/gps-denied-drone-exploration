"""Add an inspection LiDAR to a run-local copy of the stock X500 model."""

import argparse
import math
from copy import deepcopy
from pathlib import Path
from xml.etree import ElementTree as ET

from drone_inspection.self_returns import LOWER_LIDAR_FRAME, LOWER_LIDAR_LINK_OFFSET


def prepare(stock: Path, output: Path, dual_view: bool = False, update_rate: int = 5,
            full_azimuth: bool = False) -> None:
    vehicle = ET.parse(stock / "x500_lidar_2d/model.sdf")
    sensor_model = ET.parse(stock / "lidar_2d_v2/model.sdf")
    model_dir = output / "x500_lidar_2d"
    model_dir.mkdir(parents=True)
    lidar_file = model_dir / "lidar.sdf"
    for uri in vehicle.findall("model/include/uri"):
        if uri.text == "model://lidar_2d_v2":
            uri.text = lidar_file.resolve().as_uri()
    link = sensor_model.find("model/link")
    # The PX4 bridge expects the original sensor topic and horizontal payload.
    sensor = deepcopy(link.find("sensor"))
    sensor.set("name", "inspection_lidar_3d")
    ET.SubElement(sensor, "topic").text = "/inspection/lidar_3d"
    link.append(sensor)
    scan = sensor.find("ray/scan")
    horizontal = scan.find("horizontal")
    horizontal.find("samples").text = "121" if full_azimuth else "91"
    if full_azimuth:
        horizontal.find("min_angle").text = str(-math.pi)
        horizontal.find("max_angle").text = str(math.pi)
    vertical = ET.SubElement(scan, "vertical")
    for name, value in (("samples", 11), ("resolution", 1),
                        ("min_angle", -math.radians(75)), ("max_angle", math.radians(75))):
        ET.SubElement(vertical, name).text = str(value)
    sensor.find("update_rate").text = str(update_rate)
    if dual_view:
        lower = deepcopy(sensor)
        lower.set("name", LOWER_LIDAR_FRAME)
        lower.find("gz_frame_id").text = LOWER_LIDAR_FRAME
        lower.find("topic").text = "/inspection/lidar_lower"
        lower.find("pose").text = " ".join(map(str, (*LOWER_LIDAR_LINK_OFFSET, 0, 0, 0)))
        link.append(lower)
    sensor_model.write(lidar_file, encoding="utf-8", xml_declaration=True)
    vehicle.write(model_dir / "model.sdf", encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--dual-view", action="store_true")
    parser.add_argument("--update-rate", type=int, default=5)
    parser.add_argument("--full-azimuth", action="store_true")
    args = parser.parse_args()
    prepare(args.stock, args.output, args.dual_view, args.update_rate, args.full_azimuth)
