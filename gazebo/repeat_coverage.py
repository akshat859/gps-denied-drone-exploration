"""Run the frozen reference-layout SITL series from the repository root."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path('output/gazebo')
BASE = ROOT / 'route-cost-light-audit-2026-12-20'
MANIFEST = BASE / 'qualified-baseline.json'
SERIES = ROOT / 'reference-series-01'
SEEDS = tuple(range(4101, 4111))


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def read(path):
    return json.loads(path.read_text())


def record(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2)
        stream.write('\n')


def verify(files):
    for name, expected in files.items():
        path = Path(name.replace('\\', '/'))
        if digest(path) != expected:
            raise RuntimeError(f'Frozen input changed: {path}')


def summarize(score):
    coverage = score.get('coverage') or {}
    checks = score.get('checks', {})
    passed = (score.get('qualification_passed') is True and
              all(checks.get(k) is True for k in ('lifecycle', 'independent_clock_and_pose',
                  'full_coverage_flight', 'confirmed_cell_floor', 'physical_descent_clearance'))
              and coverage.get('completed_routes') == coverage.get('requested_routes') == 24
              and coverage.get('reference') == 1788 and 1771 <= coverage.get('final', 0) <= 1788
              and coverage.get('false_free') == coverage.get('unsafe_proposals') == []
              and coverage.get('landed_and_disarmed') is True and coverage.get('gps_fused') is False)
    return dict(passed=passed, routes=coverage.get('completed_routes'), cells=coverage.get('final'),
                failed_checks=[k for k, value in checks.items() if not value],
                controller_error=score.get('controller_error'))


def run_trial(seed, build, baseline):
    folder = SERIES / str(seed)
    with tempfile.TemporaryDirectory(prefix='inspection-repeat-') as tmp:
        work = Path(tmp)
        run = work / 'flight'
        seed_file = folder.resolve() / 'launch-seed.txt'
        # Keep the frozen capture source intact. Only the headless server
        # receives a seed. Topic recorders and other gz calls pass through.
        wrapper = work / 'gz'
        wrapper.write_text('''#!/bin/sh
if [ "$1" = sim ] && [ "$2" = -s ]; then
    shift
    echo "$TRIAL_SEED" >> "$SEED_FILE"
    exec /usr/bin/gz sim --seed "$TRIAL_SEED" "$@"
fi
exec /usr/bin/gz "$@"
''')
        wrapper.chmod(0o700)
        env = dict(os.environ, TRIAL_SEED=str(seed), SEED_FILE=str(seed_file),
                   LP_NUM_THREADS='2', PATH=str(work)+os.pathsep+os.environ['PATH'])
        cmd = [sys.executable, '-u', 'gazebo/capture_clocked_coverage.py', '--case', 'clean',
               '--brake-capture', ROOT/'route-cost-light-fault-2026-12-20',
               '--brake-audit', BASE/'fault-brake.json', '--heading-audit', BASE/'fault-heading.json',
               '--map-replay', ROOT/'route-cost-audit-2026-12-20/full/standard-replay.jsonl',
               '--rear-seam', '--shared-verification', '--native-mapping-geometry',
               ROOT/'fast-mapping-audit-2026-12-09/_fast_mapping_geometry.cpython-312-x86_64-linux-gnu.so',
               '--measure-udp-arrival', '--build', build, '--models', ROOT/'inspection-only-audit-2026-12-07/models',
               '--defer-full-collection', '--native-clock-reader',
               ROOT/'native-clock-reader-audit-2026-12-15/native_clock_reader',
               '--raw-logger-poll', '--dual-supervisor', '--wait-for-simulated-imu', '--output', run]
        record(folder/'attempt.json', dict(seed=seed, command=list(map(str, cmd)), work=str(work)))
        with (folder/'flight.log').open('x') as log:
            capture = subprocess.run(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
        if run.exists():
            shutil.copytree(run, folder/'flight')
        if not seed_file.exists() or seed_file.read_text().splitlines() != [str(seed)]:
            raise RuntimeError('Missing or duplicate simulator launch')
        events = read(run/'capture-events.json')
        if (read(run/'source-hashes.json') != baseline['source_sha256']
                or not events['source_hashes_unchanged']
                or any(events.get(k) != v for k, v in baseline['configuration'].items())):
            raise RuntimeError('Capture differs from frozen configuration')
        with (folder/'score.log').open('x') as log:
            result = subprocess.run([sys.executable, 'gazebo/score_clocked_coverage.py', run,
                                     '--output', folder/'score'], stdout=log, stderr=subprocess.STDOUT)
        if result.returncode:
            raise RuntimeError('Scoring failed, inspect score.log')
        summary = summarize(read(folder/'score/qualification.json'))
        if capture.returncode:
            summary.update(passed=False, capture_exit=capture.returncode)
        return summary


def main():
    baseline = read(MANIFEST)
    verify(baseline['evidence_sha256'])
    verify(baseline['source_sha256'])
    plan = dict(seeds=list(SEEDS), required_passes=10, manifest=digest(MANIFEST),
                runner=digest(Path(__file__)), scorer=digest(Path('gazebo/score_clocked_coverage.py')))
    SERIES.mkdir(exist_ok=True)
    plan_file = SERIES/'plan.json'
    if not plan_file.exists():
        record(plan_file, plan)
    if read(plan_file) != plan:
        raise RuntimeError('Series definition changed')
    with tempfile.TemporaryDirectory(dir='/dev/shm', prefix='inspection-build-') as tmp:
        build = Path(tmp)
        source = ROOT/'heading-startup-build-2026-12-06'
        shutil.copytree(source/'bin', build/'bin', symlinks=True)
        shutil.copyfile(source/'build-metadata.json', build/'build-metadata.json')
        (build/'runtime').symlink_to((source/'runtime').resolve())
        if digest(build/'bin/px4') != baseline['configuration']['px4_binary_sha256']:
            raise RuntimeError('PX4 mismatch')
        for seed in SEEDS:
            folder = SERIES/str(seed)
            if (folder/'result.json').exists():
                continue
            if folder.exists():
                raise RuntimeError(f'Interrupted or active attempt {seed}, inspect before resuming')
            if shutil.disk_usage(ROOT).free < 10 * 1024**3:
                raise RuntimeError('Insufficient archive space')
            verify(baseline['source_sha256'])
            if digest(Path(__file__)) != plan['runner'] or digest(Path('gazebo/score_clocked_coverage.py')) != plan['scorer']:
                raise RuntimeError('Runner or scorer changed')
            folder.mkdir()
            print('Starting', seed, flush=True)
            try:
                result = run_trial(seed, build, baseline)
            except Exception as error:
                if folder.exists():
                    record(folder/'result.json', dict(passed=False, error=str(error)))
                raise
            record(folder/'result.json', result)
            print(seed, result, flush=True)
        passes = sum(read(SERIES/str(seed)/'result.json')['passed'] for seed in SEEDS)
        print('Passed', passes, 'of', len(SEEDS))


if __name__ == '__main__':
    main()
