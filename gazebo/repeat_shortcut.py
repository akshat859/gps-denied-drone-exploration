"""Run the second frozen reference-layout series in WSL, one attempt per seed."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace

from gazebo.repeat_coverage import MANIFEST, ROOT, SEEDS, SERIES, digest, read, record, summarize, verify


OUTPUT = ROOT / 'reference-series-02'
REPLAY = ROOT / 'retained-shortcut-audit/full'
MOTION = ROOT / 'clock-wake-audit/short'
BUILD = ROOT / 'heading-startup-build-2026-12-06'
SAMPLER = Path('gazebo/sample_queue_schedule.py')
SCORER = Path('gazebo/score_clocked_coverage.py')
EXTRA = ('late_views', 'inspect_verification_budget', 'check_floor_junction',
         'capture_floor_junction', 'assess_target_order', 'capture_clock_wake_motion',
         'above_floor', 'capture_timesync_motion', 'floor_junction', 'beam_buffer',
         'capture_owner_clocked_motion', 'retained_shortcut')


def command(seed, build, run):
    attempt = read(SERIES/str(seed)/'attempt.json')
    cmd = attempt['command']
    if attempt['seed'] != seed or cmd[2] != 'gazebo/capture_clocked_coverage.py':
        raise ValueError('Unexpected reference command')
    cmd[2:3] = ['-m', 'gazebo.capture_floor_junction', '--above-floor', '--buffered',
                '--retained-shortcut', '--short-switch', '--junction-replays', str(REPLAY)]
    for flag, path in (('--build', build), ('--output', run), ('--brake-capture', MOTION/'fault'),
                       ('--brake-audit', MOTION/'fault-brake.json'),
                       ('--heading-audit', MOTION/'fault-heading.json')):
        cmd[cmd.index(flag)+1] = str(path)
    return cmd


def preflight(template, configuration):
    from gazebo.capture_floor_junction import verify_replays

    args = SimpleNamespace(rear_seam=True, shared_verification=True)
    for key in ('brake_capture', 'brake_audit', 'heading_audit', 'map_replay', 'native_mapping_geometry'):
        setattr(args, key, Path(template[template.index('--'+key.replace('_', '-'))+1]))
    # The motion probe precedes mapper installation.
    motion = {k: v for k, v in configuration.items()
              if k not in ('native_mapping_geometry_sha256', 'rear_seam', 'shared_verification')}
    return verify_replays(REPLAY, args, motion, above_floor=True, buffered=True, timing=True,
                          interval=1000, retained_shortcut=True)


def freeze():
    baseline = read(MANIFEST)
    sources = dict(baseline['source_sha256'])
    for name in EXTRA:
        path = Path('gazebo') / (name + '.py')
        sources[str(path)] = digest(path)
    template = command(SEEDS[0], '{build}', '{run}')
    if any(command(seed, '{build}', '{run}') != template for seed in SEEDS):
        raise RuntimeError('Inconsistent flight commands')
    files = [MANIFEST, Path('gazebo/repeat_shortcut.py'), Path('gazebo/repeat_coverage.py'),
             SCORER, SAMPLER, BUILD/'build-metadata.json']
    evidence = preflight(template, baseline['configuration'])
    pins = {**sources, **read(REPLAY/'sources.json'), **evidence, **{str(p): digest(p) for p in files}}
    verify(sources)
    verify(pins)
    plan = dict(seeds=list(SEEDS), required_passes=len(SEEDS), command=template,
                sources=sources, pins=pins, configuration=baseline['configuration'])
    OUTPUT.mkdir(exist_ok=True)
    target = OUTPUT/'plan.json'
    if not target.exists():
        record(target, plan)
    if read(target) != plan:
        raise RuntimeError('Series definition changed')
    return plan


def capture(folder, seed, work, scratch, cmd):
    wrapper = work/'gz'
    wrapper.write_text('''#!/bin/sh
if [ "$1" = sim ] && [ "$2" = -s ]; then
    shift
    echo "$SEED" >> "$LAUNCH"
    exec /usr/bin/gz sim --seed "$SEED" "$@"
fi
exec /usr/bin/gz "$@"
''')
    wrapper.chmod(0o700)
    env = dict(os.environ, TMPDIR=scratch, LP_NUM_THREADS='2', SEED=str(seed),
               PATH=str(work)+os.pathsep+os.environ['PATH'], LAUNCH=str((folder/'seed.txt').resolve()))
    sampler = folder/SAMPLER.name
    shutil.copyfile(SAMPLER, sampler)
    record(folder/'attempt.json', dict(command=cmd, seed=seed, scratch=scratch))
    with (folder/'flight.log').open('x') as log, (folder/'sampler.log').open('x') as trace:
        with subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT) as flight:
            monitor = subprocess.Popen([sys.executable, str(sampler), str(flight.pid), str(work/'flight')],
                                       stdout=trace, stderr=subprocess.STDOUT)
            record(folder/'running.json', dict(pid=flight.pid, sampler=monitor.pid,
                   run=str(work/'flight'), sampler_sha256=digest(sampler)))
            flight.wait()
            record(folder/'sampler.json', dict(returncode=monitor.wait()))
    record(folder/'process.json', dict(returncode=flight.returncode))
    return flight.returncode


def run_trial(folder, seed, build, scratch, plan):
    # Keep the private work directory on archival failure.
    work = Path(tempfile.mkdtemp(prefix=f'series02-{seed}-'))
    run = work/'flight'
    cmd = [arg.format(build=build, run=run) for arg in plan['command']]
    status = capture(folder, seed, work, scratch, cmd)
    shutil.copytree(run, folder/'flight')
    if (folder/'seed.txt').read_text().splitlines() != [str(seed)]:
        raise RuntimeError('Missing or duplicate simulator launch')
    events = read(run/'capture-events.json')
    protocol = read(run/'declared-protocol.json')
    if (read(run/'source-hashes.json') != plan['sources'] or not events['source_hashes_unchanged']
            or any(events.get(k) != v for k, v in plan['configuration'].items())
            or not all(protocol.get(k) is True for k in ('simulation_only', 'retained_shortcut',
                       'distant_first', 'late_views', 'buffered', 'above_floor', 'clock_wake_timing'))
            or protocol.get('switch_interval_us') != 1000):
        raise RuntimeError('Capture differs from frozen configuration')
    verify(plan['pins'])
    with (folder/'score.log').open('x') as log:
        subprocess.run([sys.executable, SCORER, run, '--output', folder/'score'],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    score = summarize(read(folder/'score/qualification.json'))
    if status:
        score.update(passed=False, capture_exit=status)
    shutil.rmtree(work)
    return score


def main():
    plan = freeze()
    with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
        build = Path(tmp)
        shutil.copytree(BUILD/'bin', build/'bin', symlinks=True)
        shutil.copyfile(BUILD/'build-metadata.json', build/'build-metadata.json')
        (build/'runtime').symlink_to((BUILD/'runtime').resolve())
        for seed in SEEDS:
            folder = OUTPUT/str(seed)
            if (folder/'result.json').exists():
                continue
            if folder.exists():
                raise RuntimeError(f'Inspect interrupted or active attempt {seed}')
            verify(plan['pins'])
            if digest(build/'bin/px4') != plan['configuration']['px4_binary_sha256']:
                raise RuntimeError('PX4 mismatch')
            if shutil.disk_usage(ROOT).free < 10*1024**3 or shutil.disk_usage(build).free < 4*1024**3:
                raise RuntimeError('Insufficient storage')
            with tempfile.TemporaryDirectory(dir='/dev/shm') as scratch:
                folder.mkdir()
                print('Starting', seed, flush=True)
                result = run_trial(folder, seed, build, scratch, plan)
                record(folder/'result.json', result)
                print(seed, result, flush=True)
    print('Passed', sum(read(OUTPUT/str(s)/'result.json')['passed'] for s in SEEDS), 'of', len(SEEDS))


if __name__ == '__main__':
    main()
