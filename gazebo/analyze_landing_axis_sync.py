"""Verify the native landing-only marker alongside independent motion evidence."""
import argparse
import hashlib
import json
from pathlib import Path


def activation_in_landing(markers, timing):
    command = timing.get('native_land_command_us')
    mode = timing.get('native_auto_land_us')
    return bool(command is not None and mode is not None and len(markers) == 1
        and command <= markers[0] <= mode + 100_000)


def activation_times(lines, marker):
    return [int(line.split(marker, 1)[1].strip()) for line in lines if marker in line]


def audit(run, score_path, clock_path, *, require_brake_target=False):
    motion = json.loads(score_path.read_text())
    clock = json.loads(clock_path.read_text())
    console = run / 'px4.log'
    lines = console.read_text(errors='replace').splitlines()
    activations = activation_times(lines, 'LAND_SYNC,XY_ONLY,')
    timing = motion['lifecycle']['mode_timing']
    activation_passed = activation_in_landing(activations, timing)
    result = dict(case=motion['case'], landing_xy_sync_qualified=activation_passed and motion['qualification_passed']
        and clock['clocked_hover_qualified'], activation_during_native_landing=activation_passed,
        activation_timestamps_us=activations, native_land_command_us=timing.get('native_land_command_us'),
        native_auto_land_us=timing.get('native_auto_land_us'), original_motion_score=motion['qualification_passed'],
        original_failed_checks=motion['failed_checks'], clocked_flight_score=clock['clocked_hover_qualified'],
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in (console, score_path, clock_path)})
    if require_brake_target:
        brake = activation_times(lines, 'LAND_BRAKE,XY_ZERO,')
        matched = (activation_passed and activation_in_landing(brake, timing)
            and 0 <= activations[0] - brake[0] <= 8_000)
        result.update(brake_activation_timestamps_us=brake, brake_activated_with_axis_sync=matched,
            landing_brake_qualified=matched and result['landing_xy_sync_qualified'])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--motion', type=Path, required=True)
    parser.add_argument('--clock', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--require-brake-target', action='store_true')
    args = parser.parse_args()
    result = audit(args.run, args.motion, args.clock, require_brake_target=args.require_brake_target)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
