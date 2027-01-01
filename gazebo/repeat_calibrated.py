"""Repeat the qualified calibrated-corner simulation with ten fresh launches."""
from pathlib import Path
import shutil
import tempfile

from gazebo.repeat_shortcut import BUILD, ROOT, SEEDS, digest, read, record, run_trial, verify
from gazebo.report_repeatability import trial


PILOT = ROOT/'calibrated-corners-audit/coverage-4108'
OUTPUT = ROOT/'reference-series-03'


def validate(folder, seed, plan):
    flight = folder/'flight'
    if (read(flight/'declared-protocol.json') != plan['protocol']
            or read(flight/'source-hashes.json') != plan['sources']
            or read(folder/'process.json')['returncode'] != read(folder/'result.json').get('capture_exit', 0)):
        raise RuntimeError(f'Unexpected capture configuration or status for {seed}')
    return trial(folder, seed)['passed']


def freeze():
    plan = read(PILOT/'plan.json')
    protocol = read(PILOT/'flight/declared-protocol.json')
    if (protocol.get('calibrated_corners') is not True or protocol.get('simulation_only') is not True
            or '--calibrated-corners' not in plan['command']):
        raise RuntimeError('Expected the calibrated simulator pilot')
    plan.update(protocol=protocol, seeds=list(SEEDS), required_passes=len(SEEDS))
    if not validate(PILOT, 4108, plan):
        raise RuntimeError('The pilot did not qualify')
    for path in (Path('gazebo/repeat_calibrated.py'), Path('gazebo/report_repeatability.py'),
                 PILOT/'plan.json', PILOT/'score/qualification.json', BUILD/'build-metadata.json'):
        plan['pins'][str(path)] = digest(path)
    verify(plan['pins'])
    OUTPUT.mkdir(exist_ok=True)
    target = OUTPUT/'plan.json'
    if not target.exists():
        record(target, plan)
    if read(target) != plan:
        raise RuntimeError('Series definition changed')
    return plan


def main():
    plan = freeze()
    passes = 0
    with tempfile.TemporaryDirectory(dir='/dev/shm') as tmp:
        build = Path(tmp)
        shutil.copytree(BUILD/'bin', build/'bin', symlinks=True)
        shutil.copyfile(BUILD/'build-metadata.json', build/'build-metadata.json')
        (build/'runtime').symlink_to((BUILD/'runtime').resolve())
        for seed in plan['seeds']:
            folder = OUTPUT/str(seed)
            if not (folder/'result.json').exists():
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
            passes += validate(folder, seed, plan)
    print('Passed', passes, 'of', plan['required_passes'])


if __name__ == '__main__':
    main()
