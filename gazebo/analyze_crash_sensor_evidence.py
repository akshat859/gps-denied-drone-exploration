"""Combine scheduler, native pose, source geometry and IMU evidence after abrupt SITL loss."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from drone_inspection.clearance import read_trajectory
from drone_inspection.gps_denied_hover import interpolate_position
from drone_inspection.sitl_route import ned_delta
from gazebo.analyze_pose_receiver_trace import join_stages, parse_pose_line


REPLACEABLE_ULOG_CHECKS = {'every_transmitted_measurement_matched_once',
    'measured_pose_error_within_existing_150mm_limit', 'raw_and_integrated_imu_complete_in_declared_epoch'}


def audit_poses(sends, joined, *, loss_ns, exit_ns, truth_at, origin):
    invalid = []
    post_request_unconfirmed = []
    max_error = None
    checked = 0
    before_loss = 0
    for sent, row in zip(sends, joined, strict=True):
        stamp = row['acquisition_us']
        before_request = sent['send_host_ns'] < loss_ns
        before_loss += before_request
        if not before_request and row['classification'] in (
                'no_native_decode_record', 'decoded_without_publication_record'):
            post_request_unconfirmed.append(dict(acquisition_us=stamp, state=row['classification'],
                api_entry_relative_to_loss_ms=(sent['send_host_ns'] - loss_ns) / 1e6))
            continue
        publication = row['published']
        if not row['lineage_valid'] or publication['host_ns'] > exit_ns:
            invalid.append(dict(acquisition_us=stamp, reason='native publication lineage or exit order'))
            continue
        current = truth_at(stamp)
        if origin is None or current is None:
            invalid.append(dict(acquisition_us=stamp, reason='no simulator trajectory at acquisition'))
            continue
        true_ned = ned_delta(tuple(a - b for a, b in zip(current, origin, strict=True)))
        error = math.dist(publication['position'], true_ned)
        checked += 1
        max_error = error if max_error is None else max(max_error, error)
        if not math.isfinite(error) or error > .150:
            invalid.append(dict(acquisition_us=stamp, reason='position error', error_m=error))
    return dict(qualified=before_loss > 0 and checked >= before_loss and not invalid,
        poses_checked_against_trajectory=checked, pre_request_sends=before_loss,
        maximum_native_position_error_m=max_error, failures=invalid,
        post_request_not_confirmed=post_request_unconfirmed)


def audit(run, strict_dir, loss_path, imu_path, clean_path):
    def read(path):
        return json.loads(path.read_text())

    capture = run / 'capture-events.json'
    gate_path = run / 'clock-command-gate.json'
    study_path = run / 'measured-lidar-study.json'
    console = run / 'px4.log'
    trajectory = run / 'poses.jsonl'
    strict_path = strict_dir / 'qualification.json'
    matched_path = strict_dir / 'matched-measurements.json'
    native, gate, study, strict, loss, imu, baseline = map(
        read, (capture, gate_path, study_path, strict_path, loss_path, imu_path, clean_path))
    clean_capture_path, = [Path(path) for path in baseline['input_sha256'] if path.endswith('/capture-events.json')]
    if hashlib.sha256(clean_capture_path.read_bytes()).hexdigest() != baseline['input_sha256'][str(clean_capture_path)]:
        raise ValueError('The independently scored clean baseline changed')
    baseline_capture = read(clean_capture_path)
    frozen = ('px4_binary_sha256', 'world_sha256', 'model_files_sha256', 'parameter_overrides',
              'requested_speed_factor', 'custom_logger_topics')
    configuration_matches = all(native[key] == baseline_capture[key] for key in frozen)
    trajectory_samples = read_trajectory(trajectory, complete_lines_only=True)
    origin = interpolate_position(trajectory_samples, study['controller']['lidar_anchor_ns'])
    records = [row for line in console.read_text(errors='replace').splitlines()
               if (row := parse_pose_line(line)) is not None]
    wire = gate['wire_poses']
    joined, untracked = join_stages(wire, records, read(matched_path))
    poses = audit_poses(wire, joined, loss_ns=loss['loss']['requested_host_ns'],
        exit_ns=loss['loss']['confirmed_exit_host_ns'],
        truth_at=lambda stamp: interpolate_position(trajectory_samples, stamp * 1000), origin=origin)
    window = loss['estimator_imu_evidence']
    imu_complete = (window['qualified'] and imu['original_pid'] == native['px4_pid'] == loss['loss']['old_pid']
        and imu['source_samples'] == window['source_rows']
        and imu['original_window_start_us'] == window['start_us'] and imu['original_window_end_us'] == window['end_us']
        and all(imu['stream_checks'][key]['complete'] for key in ('raw', 'integrator', 'estimator'))
        and all(imu['ulog_overlap'][key]['overlap'] > 0 and not imu['ulog_overlap'][key]['disagreements_us']
                for key in ('sensor_accel', 'sensor_gyro', 'vehicle_imu', 'sensor_combined')))
    checks = dict(matched_clean_baseline=baseline['native_crash_evidence_qualified'] and configuration_matches,
        loss_response=loss['loss_response_qualified'] and imu['final_boundary_qualified'],
        independent_exact_imu=imu_complete, pre_request_pose_accuracy=poses['qualified'] and not untracked,
        strict_failures_limited_to_documented_ulog_omissions=not set(strict['failed_checks']) - REPLACEABLE_ULOG_CHECKS)
    inputs = (capture, gate_path, study_path, console, trajectory, strict_path, matched_path, loss_path, imu_path,
              clean_path, clean_capture_path)
    return dict(combined_ground_evidence_qualified=all(checks.values()), checks=checks, pose_audit=poses,
        original_strict_qualified=strict['unarmed_measured_lidar_qualified'], original_failed_checks=strict['failed_checks'],
        unlogged_wire_pose_timestamps_us=[row['acquisition_us'] for row in joined if row['ulog'] is None],
        original_ulog_imu_omissions={name: rows['missing_from_original_ulog_us'] for name, rows in imu['ulog_overlap'].items()},
        exact_native_imu_samples=imu['source_samples'],
        input_sha256={str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--strict', type=Path, required=True)
    parser.add_argument('--loss', type=Path, required=True)
    parser.add_argument('--imu', type=Path, required=True)
    parser.add_argument('--clean', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.strict, args.loss, args.imu, args.clean)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2)
        stream.write('\n')
