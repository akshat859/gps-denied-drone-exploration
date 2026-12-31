"""Compare inspection pixel projections against recorded simulator ranges."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
from statistics import median

from drone_inspection.multilevel import read_room
from drone_inspection.replay import LIDAR_OFFSET, MODEL, on_cube_face_boundary, rotate, timestamp_ns
from drone_inspection.vertical_trial import first_return
from gazebo import azimuth_corner, level_ray, rear_seam
from gazebo.audit_seam_projection import messages


def directions(scan, azimuth=False):
    if (scan['count'], scan['verticalCount']) != (121, 11):
        raise ValueError('Expected inspection scan geometry')
    pitch = scan['verticalAngleMin'] + 5 * scan['verticalAngleStep']
    if abs(pitch) >= 1e-14:
        raise ValueError('Expected a horizontal row')
    candidate = azimuth_corner if azimuth else level_ray
    for row in (range(11) if azimuth else (5,)):
        pitch = scan['verticalAngleMin'] + row * scan['verticalAngleStep']
        for col in range(0, 121, 30 if azimuth else 1):
            angle = math.radians(math.degrees(scan['angleMin'] + col * scan['angleStep']))
            nominal = (math.cos(pitch)*math.cos(angle), math.cos(pitch)*math.sin(angle), math.sin(pitch))
            if on_cube_face_boundary(nominal):
                continue
            before = rear_seam.pixel_ray(nominal, 128)
            after = candidate.pixel_ray(nominal, 128)
            if before != after:
                yield 121*row + col, before, after


def audit(run, azimuth=False):
    room = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    poses = {timestamp_ns(msg): model for msg in messages(run/'poses.jsonl')
             for model in msg['pose'] if model.get('name') == MODEL}
    times = sorted(poses)
    errors = []
    for index, scan in enumerate(messages(run/'scans.jsonl')):
        if index % 6:
            continue
        stamp = timestamp_ns(scan)
        i = bisect_left(times, stamp)
        t = min(times[max(0, i-1):i+1], key=lambda x: abs(x-stamp))
        if abs(t-stamp) > 10_000_000:
            continue
        model = poses[t]
        q = model['orientation']
        origin = tuple(model['position'].get(axis, 0)+offset
                       for axis, offset in zip('xyz', rotate(LIDAR_OFFSET, q)))
        if origin[2] < 1:
            continue
        for channel, before, after in directions(scan, azimuth):
            distance = float(scan['ranges'][channel])
            if not .5 < distance < scan['rangeMax']:
                continue
            a, b = (first_return(origin, rotate(ray, q), *room) for ray in (before, after))
            if abs(a-b) >= .02:
                errors.append((abs(a-distance), abs(b-distance)))
    return dict(run=str(run), azimuth=azimuth, distinguishable=len(errors),
                improved=sum(b < a for a, b in errors), worse=sum(a < b for a, b in errors),
                median_error_mm=[round(median(col)*1000, 3) for col in zip(*errors)])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--azimuth', action='store_true')
    args = parser.parse_args()
    for folder in args.runs:
        print(json.dumps(audit(folder, args.azimuth)), flush=True)
