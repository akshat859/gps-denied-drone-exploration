"""Compare scored nearby and buffered control flights on the same reference layout."""
import argparse
import json
from pathlib import Path

from drone_inspection.multilevel import free_voxels, read_room
from gazebo.audit_nearby_exploration import inspect
from gazebo.repeat_coverage import read, summarize


def configuration(folder, nearby):
    run = folder / 'flight'
    protocol = read(run / 'declared-protocol.json')
    if (protocol.pop('nearby') is not nearby or not protocol['buffered']
            or not protocol['above_floor'] or not protocol['simulation_only']):
        raise ValueError(f'Unexpected planner or simulation mode in {folder}')
    capture = read(run / 'capture-events.json')
    sources = read(run / 'source-hashes.json')
    if nearby:
        sources.pop('gazebo/nearby_exploration.py')
    seed = read(folder / 'attempt.json')['seed']
    running = read(folder / 'running.json')
    if (not capture['source_hashes_unchanged']
            or (folder / 'seed.txt').read_text().splitlines() != [str(seed)]
            or read(folder / 'sampler.json')['returncode'] != 0
            or not (run / 'supervisor-schedule.csv').stat().st_size
            or running['pid'] != read(run / 'supervisor-tasks.json')['pid']
            or running['sampler_sha256'] != sources['gazebo/sample_supervisor_schedule.py']):
        raise ValueError(f'Unverified capture or trace in {folder}')
    keys = ('case', 'px4_binary_sha256', 'world_sha256', 'model_files_sha256',
            'requested_speed_factor', 'parameter_overrides', 'native_clock_reader_sha256',
            'native_mapping_geometry_sha256', 'simulator_cpu_partition', 'udp_arrival_probe_enabled')
    return dict(seed=seed, protocol=protocol, sources=sources, **{k: capture[k] for k in keys})


def load_flight(folder, reference):
    score = read(folder / 'score/qualification.json')
    coverage = score['coverage']
    files = sorted((folder / 'flight').glob('handoff_map-*.json'))
    if (not files or files[-1].name != coverage['checkpoint']
            or any(p.name != f'handoff_map-{i:02}.json' for i, p in enumerate(files, 1))):
        raise ValueError(f'Incomplete checkpoint sequence in {folder}')
    maps = [reference.intersection(map(tuple, read(p)['free'])) for p in files]
    if len(reference) != coverage['reference'] or len(maps[-1]) != coverage['final']:
        raise ValueError(f'Map and score disagree in {folder}')
    return summarize(score), maps


def differences(nearby, control):
    """Compare equal checkpoint numbers separately from each run's last map."""
    shared = [dict(checkpoint=i, nearby=len(a), control=len(b),
                   nearby_only=len(a - b), control_only=len(b - a))
              for i, (a, b) in enumerate(zip(nearby, control), 1)]
    return dict(shared_checkpoints=shared, last_checkpoints=[len(nearby), len(control)],
                nearby_only_final=sorted(nearby[-1] - control[-1]),
                control_only_final=sorted(control[-1] - nearby[-1]))


def target_status(cells, maps):
    """Track current membership separately from the first recorded confirmation."""
    return [dict(cell=cell, first_free=next((i for i, free in enumerate(maps, 1) if cell in free), None),
                 last_free=cell in maps[-1]) for cell in cells]


def compare(nearby, control):
    config = configuration(nearby, True)
    other = configuration(control, False)
    mismatch = [key for key in config if config[key] != other[key]]
    if mismatch:
        raise ValueError(f'Unmatched capture inputs: {mismatch}')
    reference = free_voxels(*read_room(Path('gazebo/worlds/partitioned_inspection.sdf')))
    first, a = load_flight(nearby, reference)
    second, b = load_flight(control, reference)
    substitutions = []
    for row in inspect(nearby / 'flight', nearby / 'score/leg_report.json'):
        cells = row['added_reference']
        substitutions.append(dict(decision=row['checkpoint'], nearby=target_status(cells, a),
                                  control=target_status(cells, b)))
    return dict(seed=config['seed'], nearby=first, control=second, substitutions=substitutions,
                **differences(a, b))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('nearby', type=Path)
    parser.add_argument('control', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.nearby, args.control), indent=2))
