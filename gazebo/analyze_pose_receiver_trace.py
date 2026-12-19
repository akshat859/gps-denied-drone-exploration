"""Independent decode/publication evidence; never rewrites the strict ULog score."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil


def parse_pose_line(line):
    at = line.find("POSETRACE,")
    if at < 0:
        return None
    fields = line[at:].strip().split(',')
    if len(fields) != 11 or fields[1] not in ('R', 'P'):
        raise ValueError('Malformed pose trace')
    row = dict(stage=fields[1], host_ns=int(fields[2]), session=int(fields[3]), remote_us=int(fields[4]))
    if row['stage'] == 'R':
        row.update(position=[float(v) for v in fields[5:8]], sequence=int(fields[8]),
            system=int(fields[9]), component=int(fields[10]))
    else:
        row.update(sample_us=int(fields[5]), publication_us=int(fields[6]),
            position=[float(v) for v in fields[7:10]], published=int(fields[10]))
    if not all(math.isfinite(v) for v in row['position']):
        raise ValueError('Nonfinite trace position')
    return row


def join_stages(wire, records, logged):
    indexed = {}
    for row in records:
        indexed.setdefault((row['remote_us'], row['stage']), []).append(row)
    matched_log = {r['input_sample_us']: r for r in logged}
    result = []
    for i, sent in enumerate(wire):
        key = sent['input_sample_us']
        receive = indexed.get((key, 'R'), [])
        publish = indexed.get((key, 'P'), [])
        if len(receive) > 1 or len(publish) > 1:
            raise ValueError('Ambiguous native packet trace')
        received, published = receive[0] if receive else None, publish[0] if publish else None
        log = matched_log.get(key)
        state = ('no_native_decode_record' if received is None else
            'decoded_without_publication_record' if published is None else
            'publication_failed' if not published['published'] else
            'published_without_ulog_record' if log is None else 'all_stages_recorded')
        row = dict(remote_us=key, acquisition_us=key-5000000, send_host_ns=sent['send_host_ns'],
            first_wire_pose=i == 0, classification=state, received=received, published=published,
            ulog=log)
        row['lineage_valid'] = bool(received and published and published['published'] == 1
            and received['session'] == published['session']
            and received['system'] == 255 and received['component'] == 190
            and sent['send_host_ns'] <= received['host_ns'] <= published['host_ns']
            and math.dist(sent['position_ned_m'], received['position']) < 1e-6
            and math.dist(sent['position_ned_m'], published['position']) < 1e-6
            and abs(published['sample_us'] - row['acquisition_us']) <= 8000
            and 0 <= published['publication_us'] - published['sample_us'] <= 180000
            and (log is None or (published['sample_us'] == log['native_sample_us']
                and published['publication_us'] == log['native_publication_us'])))
        result.append(row)
    known = {r['input_sample_us'] for r in wire}
    return result, [r for r in records if r['remote_us'] not in known]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--original-analysis', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(__file__, args.output/Path(__file__).name)
    strict = json.loads((args.original_analysis/'qualification.json').read_text())
    gate = json.loads((args.run/'clock-command-gate.json').read_text())
    logged = json.loads((args.original_analysis/'matched-measurements.json').read_text())
    records = []
    source_files = [args.run/'px4.log']
    if (args.run/'px4-restart.log').exists():
        source_files.append(args.run/'px4-restart.log')
    for source in source_files:
        for line in source.read_text(errors='replace').splitlines():
            row = parse_pose_line(line)
            if row is not None:
                row['source'] = source.name
                records.append(row)
    joined, untracked = join_stages(gate['wire_poses'], records, logged)
    classifications = {name: sum(r['classification'] == name for r in joined) for name in (
        'all_stages_recorded', 'published_without_ulog_record', 'no_native_decode_record',
        'decoded_without_publication_record', 'publication_failed')}
    # The existing native P trace independently reports actual estimator reads.
    processed = set()
    processed_host = []
    for line in (args.run/'px4.log').read_text(errors='replace').splitlines():
        at = line.find('SUPERVISOR,P,')
        if at >= 0:
            fields = line[at:].split(',')
            processed.add(int(fields[3]))
            processed_host.append(int(fields[2]))
    events=[json.loads(line) for line in (args.run/'live-events.jsonl').read_text().splitlines()]
    active=next(r['observed_host_ns'] for r in events if r['kind']=='study_activated')
    closed=next(r['observed_host_ns'] for r in events if r['kind']=='study_window_closed')
    emitted=[t for t in processed_host if active<=t<=closed]
    clocks=json.loads((args.run/'native-clock-records.json').read_text())
    clock_delivery=[]
    for row in clocks:
        if active<=row['host_ns']<=closed:
            native_sent=int(row['record'].split('CLOCKSYNC,S,',1)[1].split(',')[0])
            clock_delivery.append((row['host_ns']-native_sent)/1e6)
    imu = strict['imu_audit']
    expected = set(range(imu['window_start_us'], imu['window_end_us']+1, 4000))
    imu_missing = {}
    for name in ('sensor_accel', 'sensor_gyro'):
        with (args.original_analysis/'imu-audit'/f'{name}-matched.csv').open() as stream:
            present = {int(r['measured_us']) for r in csv.DictReader(stream)}
        absent = sorted(expected-present)
        imu_missing[name] = dict(absent_from_ulog=absent,
            independently_recorded_estimator_reads=[t for t in absent if t in processed],
            not_proven_by_estimator_trace=[t for t in absent if t not in processed])
    result = dict(case=strict['case'], original_strict_qualified=strict['unarmed_measured_lidar_qualified'],
        original_failed_checks=strict['failed_checks'], wire_poses=len(joined),
        decode_records=sum(r['stage']=='R' for r in records),
        publication_records=sum(r['stage']=='P' for r in records), classifications=classifications,
        every_wire_pose_has_valid_native_publication=bool(joined) and all(r['lineage_valid'] for r in joined) and not untracked,
        untracked_native_records=untracked, anomalous_packets=[r for r in joined if r['classification']!='all_stages_recorded' or not r['lineage_valid']],
        imu_log_gaps=imu_missing,
        maximum_send_to_decode_wall_ms=max(((r['received']['host_ns']-r['send_host_ns'])/1e6 for r in joined if r['received']), default=None),
        active_window_diagnostic_timing=dict(
            maximum_native_estimator_trace_emission_gap_ms=max(((b-a)/1e6 for a,b in zip(emitted,emitted[1:])),default=None),
            maximum_native_clock_emit_to_observer_ms=max(clock_delivery,default=None),
            scope='Recorded active-study host window; includes later fault effects. Timing diagnosis, not an altered acceptance bound.'),
        airborne_qualified=False, coverage_flight=False,
        limitation='Independent observation diagnosis only. Original strict score is unchanged. Native publication is not estimator fusion; a record absent at native decode does not prove whether the UDP packet reached the process.',
        inputs={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files+[
            args.original_analysis/'qualification.json', args.original_analysis/'matched-measurements.json',
            args.run/'clock-command-gate.json']})
    (args.output/'packet-stages.json').write_text(json.dumps(joined, indent=2)+'\n')
    (args.output/'diagnosis.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__': main()
