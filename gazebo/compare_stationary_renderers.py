"""Compare local Gazebo rendering paths with a fixed LiDAR and no PX4 process."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.analyze_gazebo_step_timing import nanos
from gazebo.check_imu_ground import stop


def trial(case, output, model, px4, both_lidars):
    output.mkdir()
    world = ET.parse('gazebo/worlds/partitioned_inspection.sdf')
    world.find('.//real_time_factor').text = '0.5'
    if case == 'ogre1':
        world.find('.//render_engine').text = 'ogre'
    include = ET.SubElement(world.find('world'), 'include')
    for key, value in dict(uri=model.as_uri(), name='stationary_lidar', static='true',
                           pose='8.65 6.10 1.25 0 0 0.78539816').items():
        ET.SubElement(include, key).text = value
    world.write(output / 'world.sdf')
    env = dict(os.environ, GZ_PARTITION=f'inspection_renderer_{case}_{os.getpid()}',
               GZ_SIM_RESOURCE_PATH=f'{model.parent.parent}:{px4}/Tools/simulation/gz/models')
    command = ['gz', 'sim', '-s', '-r']
    if case == 'ogre1':
        env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    elif case != 'wslg':
        command.append('--headless-rendering')
        if case in ('egl-1', 'egl-2'):
            env['LP_NUM_THREADS'] = case[-1]
    else:
        env['GALLIUM_DRIVER'] = 'd3d12'
    commands = {'server': ['taskset','-c','0-3',*command,str(output / 'world.sdf')],
                'clock': ['taskset','-c','5','gz','topic','-e','-t','/clock','--json-output'],
                'scans': ['taskset','-c','5','gz','topic','-e','-t','/inspection/lidar_3d','--json-output']}
    if both_lidars:
        topic = '/world/partitioned_inspection/model/stationary_lidar/link/link/sensor/lidar_2d_v2/scan'
        commands['horizontal'] = ['taskset','-c','5','gz','topic','-e','-t',topic,'--json-output']
    ogre = Path.home() / '.gz/rendering' / ('ogre.log' if case == 'ogre1' else 'ogre2.log')
    previous = ogre.stat().st_mtime_ns if ogre.exists() else None
    with ExitStack() as scope:
        for name, cmd in commands.items():
            stream = scope.enter_context((output / f'{name}.log').open('x'))
            err = scope.enter_context((output / f'{name}-stderr.log').open('x'))
            proc = subprocess.Popen(cmd, env=env, stdout=stream, stderr=err, start_new_session=True)
            scope.callback(stop, proc)
            if name == 'server':
                server = proc
        deadline = time.monotonic() + 50
        while time.monotonic() < deadline and server.poll() is None:
            time.sleep(.5)
    if ogre.exists() and ogre.stat().st_mtime_ns != previous:
        shutil.copyfile(ogre, output / ogre.name)


def score(directory):
    # SIGINT may interrupt the final serialized message. Count incomplete rows.
    def capture(name):
        data = []
        bad = 0
        with (directory / (name + '.log')).open() as stream:
            for line in stream:
                try:
                    data.append(json.loads(line))
                except ValueError:
                    bad += 1
        return data, bad

    scans, bad_scans = capture('scans')
    clocks, bad_clocks = capture('clock')
    ogre = directory / 'ogre2.log'
    if not ogre.exists():
        ogre = directory / 'ogre.log'
    renderer = [s.strip() for s in ogre.read_text(errors='replace').splitlines() if 'GL_RENDERER =' in s] if ogre.exists() else []
    result = dict(renderer=renderer, scan_messages=len(scans), clock_messages=len(clocks),
                  incomplete_scan_rows=bad_scans, incomplete_clock_rows=bad_clocks)
    if scans:
        start = nanos(scans[0]['header']['stamp']) + 5_000_000_000
        end = start + 10_000_000_000
        selected = [r for r in scans if start <= nanos(r['header']['stamp']) < end]
        if (directory / 'horizontal.log').exists():
            horizontal, bad = capture('horizontal')
            result.update(horizontal_scans_in_window=sum(start <= nanos(r['header']['stamp']) < end for r in horizontal),
                          incomplete_horizontal_rows=bad)
        steps = [(nanos(r['sim']), nanos(r['real'])) for r in clocks if start <= nanos(r['sim']) <= end]
        durations = sorted((b[1]-a[1])/1e6 for a,b in zip(steps,steps[1:]) if b[0]-a[0] == 4_000_000)
        result.update(scored_scan_count=len(selected), consecutive_steps=len(durations),
                      complete_window=bool(steps and steps[-1][0] >= end-4_000_000),
                      finite_positive_returns=sum(math.isfinite(float(v)) and float(v)>0 for r in selected for v in r['ranges']),
                      beams_per_scan=sorted({len(r['ranges']) for r in selected}))
        if durations:
            result.update(p99_step_ms=durations[math.ceil(.99*len(durations))-1], max_step_ms=max(durations),
                          steps_at_least_100ms=sum(d>=100 for d in durations))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--cases', nargs='+', choices=('egl', 'wslg', 'egl-1', 'egl-2', 'ogre1'), default=('egl', 'wslg'))
    parser.add_argument('--both-lidars', action='store_true')
    args = parser.parse_args()
    base = args.output.resolve()
    base.mkdir(exist_ok=False, parents=True)
    for case in args.cases:
        trial(case, base / case, args.model.resolve(), Path.home() / 'PX4-Autopilot', args.both_lidars)
        result = score(base / case)
        (base / case / 'result.json').write_text(json.dumps(result, indent=2)+'\n')
        print(case, result, flush=True)
