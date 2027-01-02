"""Test a smaller Gazebo CPU set in an isolated local SITL capture."""
import runpy
import sys

from gazebo.coverage_cpu_partition import coverage_cpu_partition


SOURCE = 'gazebo/capture_without_cpu0.py'
MODULES = {'motion': 'gazebo.capture_clock_wake_motion',
           'coverage': 'gazebo.capture_floor_junction'}


def partition(available, *, isolate_bulk=False, dual_supervisor=False):
    if set(available) != set(range(8)) or not dual_supervisor or isolate_bulk:
        raise ValueError('Expected the eight-CPU dual-supervisor configuration')
    groups = coverage_cpu_partition(available, dual_supervisor=True)
    groups['gazebo'].remove(0)
    return groups


def launch(mode):
    from unittest.mock import patch
    from gazebo import capture_supervised_lifecycle as lifecycle
    from gazebo import coverage_cpu_partition as placement

    original = lifecycle.main

    def capture(*, additional_sources, protocol, **options):
        return original(additional_sources=(*additional_sources, SOURCE),
                        protocol=dict(protocol, exclude_gazebo_cpu0=True), **options)

    # Both entry points import lifecycle.main at module load. Run one per
    # fresh interpreter so motion and coverage record the same placement.
    with patch.object(placement, 'coverage_cpu_partition', partition), patch.object(lifecycle, 'main', capture):
        runpy.run_module(MODULES[mode], run_name='__main__')


if __name__ == '__main__':
    if len(sys.argv) < 2 or sys.argv[1] not in MODULES:
        raise SystemExit('Expected motion or coverage')
    launch(sys.argv.pop(1))
