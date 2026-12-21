"""Run chronological mapping regressions in isolated workers on captured inputs."""
import argparse
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from drone_inspection import gps_free_map, lidar_odometry
from gazebo import fast_mapping_worker as worker, rear_seam
from gazebo.check_surface_seams import replay


def check(case):
    name, root, library, shared = case
    worker.install_geometry(worker.load_geometry(library))
    gps_free_map.surface_axes = lidar_odometry.surface_axes = worker.surface_axes
    rear_seam.install()
    if shared:
        from gazebo import shared_verification
        shared_verification.install()
    result = replay((name, name, root))
    folder = root/name
    rows = json.loads((folder/'checks.json').read_text())
    for i, row in enumerate(rows, 1):
        snap = json.loads((folder/f'handoff_map-{i:02}.json').read_text())
        if row['checkpoint'] != i or [3,10,4] in snap['ever_free']:
            raise ValueError((name, i))
        row.update(run=name, outcome=snap['outcome'])
    return result, rows


def hashes(files):
    return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('library',type=Path)
    parser.add_argument('runs',nargs='+')
    parser.add_argument('--shared-verification', action='store_true')
    args = parser.parse_args()
    args.root.mkdir()
    sources = [args.library,*Path('drone_inspection').glob('*.py'),
               *(Path('gazebo')/f'{name}.py' for name in
                 ('rear_seam','fast_mapping_worker','check_surface_seams','check_rear_seam'))]
    if args.shared_verification:
        sources.append(Path('gazebo/shared_verification.py'))
    pins = hashes(sources)
    (args.root/'sources.json').write_text(json.dumps(pins,indent=2))
    with ProcessPoolExecutor(max_workers=4, max_tasks_per_child=1) as pool:
        results = list(pool.map(check, [(name,args.root,args.library,args.shared_verification) for name in args.runs]))
    if hashes(sources) != pins:
        raise RuntimeError('Mapping sources changed during replay')
    (args.root/'summary.json').write_text(json.dumps([r for r,_ in results],indent=2))
    with (args.root/'map-replay.jsonl').open('x') as out:
        for result, rows in results:
            for row in rows:
                print(json.dumps(row),file=out)
