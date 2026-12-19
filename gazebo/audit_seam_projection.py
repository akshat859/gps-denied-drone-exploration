"""Offline only. Compare rear duplicate columns with independently scored ranges."""
import argparse
from bisect import bisect_left
from collections import defaultdict
import json
import math
from pathlib import Path
from statistics import median

from drone_inspection.multilevel import read_room
from drone_inspection.replay import LIDAR_OFFSET, MODEL, rotate, timestamp_ns, ogre2_pixel_ray
from drone_inspection.vertical_trial import first_return


def messages(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def audit(run):
    room = read_room(Path('gazebo/worlds/partitioned_inspection.sdf'))
    poses = {timestamp_ns(msg): model for msg in messages(run/'poses.jsonl')
             for model in msg['pose'] if model.get('name') == MODEL}
    times = sorted(poses)
    errors = defaultdict(list)
    for scan in messages(run/'scans.jsonl'):
        if (scan['count'],scan['verticalCount']) != (121,11):
            raise ValueError('Expected the inspection scan geometry')
        stamp = timestamp_ns(scan)
        i = bisect_left(times, stamp)
        t = min(times[max(0,i-1):i+1], key=lambda x: abs(x-stamp))
        if abs(t-stamp) > 10_000_000:
            continue
        model = poses[t]
        q = model['orientation']
        origin = tuple(model['position'].get(axis,0)+offset
                       for axis,offset in zip('xyz',rotate(LIDAR_OFFSET,q)))
        if origin[2] < 1:
            continue
        for row in (1,9):
            pitch = scan['verticalAngleMin'] + row*scan['verticalAngleStep']
            ranges = [float(scan['ranges'][121*row+j]) for j in (0,120)]
            if not all(math.isfinite(x) and .5 < x < scan['rangeMax'] for x in ranges):
                continue
            predicted = []
            for angle in (-math.pi, math.pi):
                ray = ogre2_pixel_ray((-math.cos(pitch), math.cos(pitch)*math.sin(angle),
                                       math.sin(pitch)),128)
                predicted.append(first_return(origin,rotate(ray,q),*room))
            if abs(predicted[0]-predicted[1]) >= .02:
                errors[round(math.degrees(pitch))].append(
                    [abs(ranges[0]-ranges[1])] +
                    [abs(x-y) for x in ranges for y in predicted])
    return {k:dict(distinguishable=len(rows), median_mm=[round(median(col)*1000,3)
                  for col in zip(*rows)], prefer_positive=[sum(row[i+1]<row[i] for row in rows)
                  for i in (1,3)]) for k,rows in errors.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run), indent=2))
