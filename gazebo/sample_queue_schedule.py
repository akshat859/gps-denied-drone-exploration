"""Sample Linux scheduling counters for one owned simulation's clock path."""
import csv
from contextlib import ExitStack
import json
import os
from pathlib import Path
import sys
import time

from gazebo.sample_supervisor_schedule import now, targets as baseline_targets


# Long pthread names can leave a worker with its creator's name.
# Keep duplicate names separate by TID, without inferring their workload.
QUEUES = {'wq:INS0', 'wq:rate_ctrl', 'wq:nav_and_controllers'[:15], 'wq:manager'}
STATE_ROLES = QUEUES | {'owner', 'reader', 'native'}


def task_state(line):
    # The comm field can contain spaces and closing parentheses. The
    # suffix starts with state (field 3), processor is field 39.
    fields = line.rpartition(') ')[2].split()
    return fields[0], int(fields[36])


def cpu_ticks(stream):
    stream.seek(0)
    for line in stream:
        name, *values = line.split()
        if name == 'cpu':
            continue
        if not name.startswith('cpu'):
            break
        # Guest times are already included in user and nice.
        user, nice, system, idle, io, irq, softirq, steal = map(int, values[:8])
        yield int(name[3:]), user + nice + system + irq + softirq, idle, io, steal


def targets(parent, ids):
    result = baseline_targets(parent, ids)
    if not result:
        return result
    for task in (parent.parent/str(ids['px4'])/'task').iterdir():
        try:
            name = (task/'comm').read_text().strip()
        except (FileNotFoundError, ProcessLookupError):
            continue
        if name in QUEUES:
            result[task/'schedstat'] = name
    return result


def sample(parent, run):
    os.sched_setaffinity(0, {2})
    path = run/'supervisor-tasks.json'
    while not path.exists():
        if not parent.exists():
            return
        time.sleep(.1)
    ids = json.loads(path.read_text())
    with ((run/'supervisor-schedule.csv').open('x', newline='') as stream,
          (run/'cpu-ticks.csv').open('x', newline='') as cpu_stream,
          Path('/proc/stat').open() as system, ExitStack() as handles):
        writer = csv.writer(stream)
        writer.writerow(('before_ns','after_ns','tid','role','cpu_ns','wait_ns','slices','state','last_cpu'))
        cpus = csv.writer(cpu_stream)
        cpus.writerow(('before_ns','after_ns','hz','cpu','busy','idle','iowait','steal'))
        hz = os.sysconf('SC_CLK_TCK')
        refresh = 0
        while parent.exists():
            if now() >= refresh:
                handles.close()
                active = []
                try:
                    for file, role in targets(parent,ids).items():
                        counters = handles.enter_context(file.open())
                        stat = handles.enter_context((file.parent/'stat').open()) if role in STATE_ROLES else None
                        active.append((counters, file.parent.name, role, stat))
                except (FileNotFoundError,ProcessLookupError):
                    if not parent.exists():
                        return
                if not active:
                    return
                stream.flush()
                cpu_stream.flush()
                refresh = now()+2_000_000_000
            for file,tid,role,stat in active:
                start = now()
                try:
                    file.seek(0)
                    fields = file.readline().split()
                    state = processor = ''
                    if stat:
                        stat.seek(0)
                        line = stat.readline()
                        if not line:
                            continue
                        state, processor = task_state(line)
                except (FileNotFoundError,ProcessLookupError):
                    continue
                if len(fields)==3:
                    writer.writerow((start,now(),tid,role,*fields,state,processor))
            start = now()
            ticks = list(cpu_ticks(system))
            end = now()
            cpus.writerows((start, end, hz, *row) for row in ticks)
            time.sleep(.010)


if __name__ == '__main__':
    sample(Path('/proc')/str(int(sys.argv[1])),Path(sys.argv[2]))
