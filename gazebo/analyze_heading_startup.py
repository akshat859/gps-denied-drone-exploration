"""Verify native magnetic startup and heading continuity in the owned simulator."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re


MARKER = re.compile(r'MAG_ALIGN,CONTINUOUS,(\d+),(\d+),(-?\d+)')


def heading_continuity(timestamps, headings, counters, arm_us, landing_us, aligned_us):
    samples = [i for i, stamp in enumerate(timestamps) if arm_us <= stamp <= landing_us]
    near = [i for i in samples if abs(int(timestamps[i]) - aligned_us) <= 150_000]
    continuous = bool(samples) and len({counters[i] for i in samples}) == 1
    steps = [abs(math.remainder(float(headings[b]) - float(headings[a]), math.tau))
             for a, b in zip(near, near[1:])]
    return continuous, max(steps) if steps and all(map(math.isfinite, steps)) else None


def audit(run, motion_path, brake_path):
    from pyulog import ULog

    capture = json.loads((run / 'capture-events.json').read_text())
    events = json.loads((run / 'hover_events.json').read_text())
    brake = json.loads(brake_path.read_text())
    motion = json.loads(motion_path.read_text())
    console = run / 'px4.log'
    ulog = run / 'flight.ulg'
    markers = [tuple(map(int, match.groups())) for match in MARKER.finditer(console.read_text(errors='replace'))]
    log = ULog(str(ulog), ['estimator_status_flags', 'vehicle_local_position', 'vehicle_status'])
    flags = log.get_dataset('estimator_status_flags').data
    status = log.get_dataset('vehicle_status').data
    local = log.get_dataset('vehicle_local_position').data
    arm = next((int(t) for t, state in zip(status['timestamp'], status['arming_state'], strict=True) if state == 2), None)
    climb = (events.get('climb_start_ns') or 0) // 1000
    settle = (events.get('lifecycle_hover', {}).get('settled_start_ns') or 0) // 1000
    land = motion['lifecycle']['mode_timing'].get('native_land_command_us')
    alignment = next((int(t) for t, value in zip(flags['timestamp'], flags['cs_mag_aligned_in_flight'], strict=True) if value), None)
    first_mag_3d = next((int(t) for t, value in zip(flags['timestamp'], flags['cs_mag_3d'], strict=True) if value), None)
    step = None
    checks = dict(matched_motion_braking=bool(brake.get('landing_brake_qualified') and motion['qualification_passed']),
        one_native_alignment=len(markers) == 1, native_alignment_before_motion=False,
        magnetic_fusion_before_settled_hover=False, zero_heading_resets=False, continuous_heading=False)
    if len(markers) == 1 and arm is not None and land is not None and alignment is not None:
        stamp, height_mm, innovation_urad = markers[0]
        checks['native_alignment_before_motion'] = (arm <= climb <= stamp <= alignment <= settle
            and alignment - stamp <= 250_000 and 1000 <= height_mm <= 1400 and abs(innovation_urad) <= 35000)
        checks['magnetic_fusion_before_settled_hover'] = first_mag_3d is not None and alignment <= first_mag_3d <= settle
        continuous, step = heading_continuity(local['timestamp'], local['heading'], local['heading_reset_counter'], arm, land, alignment)
        checks['zero_heading_resets'] = continuous
        checks['continuous_heading'] = step is not None and math.isfinite(step) and step <= .035
    inputs = (console, ulog, run / 'capture-events.json', motion_path, brake_path)
    return dict(heading_startup_qualified=all(checks.values()), case=motion['case'], checks=checks,
        candidate_binary_sha256=capture['px4_binary_sha256'], marker=markers,
        arm_us=arm, climb_us=climb, ulog_alignment_us=alignment, first_mag_3d_us=first_mag_3d,
        settled_hover_start_us=settle, largest_near_transition_heading_step_rad=step,
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--motion', type=Path, required=True)
    parser.add_argument('--brake', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with args.output.open('x') as stream:
        json.dump(audit(args.run, args.motion, args.brake), stream, indent=2)
        stream.write('\n')
