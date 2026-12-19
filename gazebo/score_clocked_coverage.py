"""Score a new clock-aware simulator coverage recording without editing its inputs."""
import argparse
import contextlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drone_inspection.gps_denied_hover import score
from gazebo.analyze_clocked_hover import audit as audit_clock
from gazebo.capture_clocked_coverage import SECTIONS


WORLD = Path('gazebo/worlds/partitioned_inspection.sdf')


def read(path):
    return json.loads(path.read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run, output = args.run, args.output
    capture = read(run / 'capture-events.json')
    if not capture.get('coverage_flight') or not capture.get('simulation_only'):
        parser.error('Expected a new recording from the local coverage adapter')
    output.mkdir(parents=True, exist_ok=False)
    lifecycle = output / 'lifecycle' / 'qualification.json'
    with (output / 'lifecycle.log').open('w') as stream:
        subprocess.run([sys.executable, 'gazebo/analyze_supervised_lifecycle.py', str(run),
            '--output', str(lifecycle.parent), '--no-capture-qualification'], stdout=stream, check=True)
    clock = audit_clock(run, lifecycle)
    (output / 'clocked-flight.json').write_text(json.dumps(clock, indent=2) + '\n')

    # The historical writers publish alongside their inputs. Run them in a temporary view
    # and retain only the files generated in this analysis.
    coverage = None
    with TemporaryDirectory(prefix='inspection-coverage-score-') as directory:
        view = Path(directory)
        names = ('hover_events.json', 'poses.jsonl', 'flight.ulg', 'scans.jsonl')
        inputs = [run / name for name in names] + list(run.glob('handoff_map-*.json')) + list(run.glob('*turn_scans.json'))
        for path in inputs:
            if path.is_file():
                (view / path.name).symlink_to(path.resolve())
        with (output / 'flight.log').open('w') as stream, contextlib.redirect_stdout(stream):
            score(view, WORLD)
        if any(view.glob('handoff_map-*.json')):
            with (output / 'coverage.log').open('w') as stream:
                subprocess.run([sys.executable, 'gazebo/analyze_registered_flight.py', str(view)], stdout=stream, check=True)
            coverage = read(view / 'map-progress.json')
        for path in view.iterdir():
            if not path.is_symlink():
                shutil.copyfile(path, output / path.name)

    navigation = read(lifecycle)
    descent_clearance = navigation['landing_path'].get('minimum_side_ceiling_obstacle_extra_clearance_m')
    checks = dict(lifecycle=navigation['qualification_passed'], independent_clock_and_pose=clock['clocked_hover_qualified'],
        full_coverage_flight=bool(coverage and coverage.get('accepted_trial')
            and coverage.get('completed_routes') == coverage.get('requested_routes') == SECTIONS),
        confirmed_cell_floor=bool(coverage and coverage['reference'] == 1788 and coverage['final'] >= 1771),
        physical_descent_clearance=descent_clearance is not None and descent_clearance >= .150)
    result = dict(qualification_passed=all(checks.values()), checks=checks,
        descent_extra_clearance_m=descent_clearance, coverage=coverage,
        lifecycle_failed_checks=navigation['failed_checks'], controller_error=capture.get('controller_error'))
    (output / 'qualification.json').write_text(json.dumps(result, indent=2) + '\n')
    shutil.copyfile(Path(__file__), output / Path(__file__).name)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
