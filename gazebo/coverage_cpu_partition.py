"""CPU placement for the owned Gazebo coverage experiment on an eight-CPU host."""
import os


def coverage_cpu_partition(available, *, isolate_bulk=False, dual_supervisor=False):
    cpus = sorted(available)
    if len(cpus) < 8:
        raise ValueError('The coverage CPU placement experiment needs at least eight available CPUs')
    groups = dict(gazebo=cpus[:-4], mapper=cpus[-4:-3], px4=cpus[-3:-1], supervisor=cpus[-1:])
    if dual_supervisor:
        if isolate_bulk:
            raise ValueError('Dual supervision requires both PX4 CPUs')
        groups['supervisor'].insert(0, groups['gazebo'].pop())
    if isolate_bulk:
        groups['bulk'] = cpus[-3:-2]
        groups['px4'] = cpus[-2:-1]
    return groups


def place_capture_commands(commands, partition):
    for name, command, cwd in commands:
        group = name if name in ('gazebo', 'px4') else ('bulk' if 'bulk' in partition else 'gazebo')
        cpus = ','.join(map(str, partition[group]))
        yield name, ['taskset', '-c', cpus, *command], cwd


def place_mapper(worker, cpus):
    try:
        os.sched_setaffinity(worker.pid, cpus)
    except ProcessLookupError:
        if worker.poll() is None:
            raise
