"""Prepare private Gazebo models for the auxiliary horizontal LiDAR study."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def prepare(source, output, *, inspection_only=False):
    sensor_path = source / 'x500_lidar_2d' / 'lidar.sdf'
    lidar = ET.parse(sensor_path)
    horizontal = lidar.find(".//sensor[@name='lidar_2d_v2']/ray/scan/horizontal/samples")
    if horizontal is None or horizontal.text != '1080':
        raise ValueError('Expected the original 1080-ray horizontal sensor')
    if inspection_only:
        link = lidar.find('.//model/link')
        link.remove(link.find("sensor[@name='lidar_2d_v2']"))
    else:
        horizontal.text = '270'
    model = ET.parse(sensor_path.with_name('model.sdf'))
    include = [uri for uri in model.findall('.//include/uri') if uri.text == sensor_path.resolve().as_uri()]
    if len(include) != 1:
        raise ValueError('Expected exactly one include for the original LiDAR assembly')
    output.mkdir(parents=True, exist_ok=False)
    target = output / 'x500_lidar_2d'
    target.mkdir()
    include[0].text = (target / 'lidar.sdf').resolve().as_uri()
    model.write(target / 'model.sdf')
    lidar.write(target / 'lidar.sdf')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--inspection-only', action='store_true')
    args = parser.parse_args()
    prepare(args.source, args.output, inspection_only=args.inspection_only)
