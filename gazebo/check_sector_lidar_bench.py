"""Measure stationary LiDAR differences and timing on one common simulator window."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_gazebo_step_timing import nanos, rows


def measure(path):
    start, end = 5_000_000_000, 12_000_000_000
    def median_scan(name):
        selected = np.array([r['ranges'] for r in rows(path / (name + '.log'))
                             if start <= nanos(r['header']['stamp']) < end], dtype=float)
        return selected.shape[0], np.median(selected, axis=0)

    clocks = [(nanos(r['sim']), nanos(r['real'])) for r in rows(path / 'clock.log')
              if start <= nanos(r['sim']) <= end]
    steps = [(b[1]-a[1])/1e6 for a,b in zip(clocks, clocks[1:]) if b[0]-a[0]==4_000_000]
    count, scan = median_scan('scans')
    horizontal_count, horizontal = median_scan('horizontal')
    sectors = horizontal.reshape(54, -1).mean(axis=1)
    return dict(steps=len(steps), steps_over_limit=sum(s >= 100 for s in steps), max_step_ms=max(steps),
                inspection_scans=count, beams=len(scan), horizontal_scans=horizontal_count,
                horizontal_beams=len(horizontal)), scan, sectors


def compare(original, candidate):
    baseline, scan, sectors = measure(original)
    report, new_scan, new_sectors = measure(candidate)
    valid = np.isfinite(scan) & np.isfinite(new_scan)
    mismatch = int(np.count_nonzero(np.isfinite(scan) != np.isfinite(new_scan)))
    error = float(np.max(np.abs(scan[valid] - new_scan[valid])))
    sector_error = np.abs(sectors - new_sectors)
    checks = dict(complete_window=all(r['steps']==1750 and r['inspection_scans']==105 and r['horizontal_scans']==210
                                     for r in (baseline, report)), clock=report['steps_over_limit']==0,
                  inspection_geometry=report['beams']==baseline['beams']==1331 and mismatch==0 and error<=.015,
                  horizontal_geometry=baseline['horizontal_beams']==1080 and report['horizontal_beams']==270
                                      and bool(np.isfinite(sector_error).all()))
    return dict(qualified=all(checks.values()), checks=checks, original=baseline, candidate=report,
                inspection_finite_disagreements=mismatch, max_inspection_median_difference_m=error,
                max_horizontal_sector_difference_m=float(np.max(sector_error)),
                median_horizontal_sector_difference_m=float(np.median(sector_error)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original', type=Path)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    report = compare(args.original, args.candidate)
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
    sys.exit(0 if report['qualified'] else 1)
