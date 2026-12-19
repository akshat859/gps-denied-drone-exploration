"""Distinguish a missing ULog row from an exhausted native sidecar in a coverage run."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_crash_imu_evidence import STREAMS, audit_streams, audit_ulog, raw_source, read_samples
from gazebo.analyze_imu_delivery import float_key


def audit(run, strict):
    from pyulog import ULog
    capture = json.loads((run / 'capture-events.json').read_text())
    window = json.loads(strict.read_text())
    begin, end = window['window_start_us'], window['window_end_us']
    source = raw_source(run / 'gazebo-imu.log', begin, end)
    streams = {name: read_samples((run / f"imu-evidence-{capture['px4_pid']}-{name}.bin").read_bytes())
               for name in STREAMS}
    log = ULog(str(run / 'flight.ulg'), ['sensor_accel', 'sensor_gyro', 'vehicle_imu', 'sensor_combined'])
    checks = {}
    for topic, name, key in [('sensor_accel','raw','timestamp_sample'), ('sensor_gyro','raw','timestamp_sample'),
                             ('vehicle_imu','integrator','timestamp_sample'), ('sensor_combined','estimator','timestamp')]:
        samples = streams[name]
        start, finish = min(samples), max(samples)
        retained = {t: v for t,v in source.items() if start <= t <= finish}
        data = log.get_dataset(topic).data
        logged = set(map(int, data[key]))
        missing = sorted(source.keys() - logged)
        result = dict(ulog_missing_sample_us=missing, native_file_rows=len(samples),
                      native_first_us=start, native_last_us=finish,
                      ulog_missing_present_in_native=sum(t in samples for t in missing),
                      source_after_native_file=sum(t > finish for t in source),
                      native_in_retained_window=audit_streams({name:samples},retained,max(start,begin),min(finish,end),None)[name])
        if topic.startswith('sensor_') and name == 'raw':
            axis = 0 if topic == 'sensor_accel' else 1
            result['exact_ulog_source_disagreements_us'] = [int(t) for i,t in enumerate(data[key])
                if t in source and (data['timestamp'][i] != t
                or float_key(*(data[v][i] for v in ('x','y','z'))) != source[t][axis])]
        checks[topic] = result
    # Compare values only where the native trace actually spans the source window.
    common = {t:v for t,v in source.items() if all(t in s for s in streams.values())}
    overlap = audit_ulog(log, streams, common)
    packets = set()
    with (run / 'live-telemetry.jsonl').open() as stream:
        for line in stream:
            fields = json.loads(line)['record'].split(',')
            if fields[1] == 'P':
                packets.add(int(fields[3]))
    return dict(expected_samples=len(source), window_us=[begin,end], topics=checks,
                diagnostic_estimator_timestamps_missing_us=sorted(source.keys()-packets),
                common_native_ulog_window_samples=len(common), common_window_comparison=overlap)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('strict_imu_audit', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.run, args.strict_imu_audit)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
