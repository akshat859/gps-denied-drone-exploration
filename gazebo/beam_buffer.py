"""In-memory intermediate beams for a single sequential simulation worker."""
import csv
import marshal
from contextlib import contextmanager, nullcontext

from drone_inspection import gps_free_map, lidar_heading, lidar_views, replay, voxel_coverage


class BeamTable:
    def __init__(self, parent):
        self.parent = parent
        self.blocks = []
        self.pending = []
        self.fieldnames = None

    def open(self, mode='r', **kwargs):
        if mode == 'w':
            self.blocks.clear()
            self.pending.clear()
            self.fieldnames = None
        elif mode != 'r' or self.fieldnames is None:
            raise ValueError('Invalid beam buffer access')
        return nullcontext(self)

    def writerow(self, values):
        if self.fieldnames is None:
            self.fieldnames = tuple(values)
        else:
            self.pending.append(values)
            if len(self.pending) == 1024:
                self._flush()

    def _flush(self):
        # Only decode private, in-process blocks created here. No external data
        # or files are ever passed to marshal.loads.
        if self.pending:
            self.blocks.append(marshal.dumps(self.pending))
            self.pending.clear()

    def writeheader(self):
        pass

    def writerows(self, rows):
        for row in rows:
            # CSV makes zero-valued axis and range fields truthy strings.
            for key in ('surface_axis', 'free_range_m'):
                if key in row:
                    row[key] = str(row[key])
            self.pending.append(row)
        self._flush()

    def __iter__(self):
        self._flush()
        for block in self.blocks:
            rows = marshal.loads(block)
            if isinstance(rows[0], dict):
                yield from rows
                continue
            for values in rows:
                row = dict(zip(self.fieldnames, values, strict=True))
                row['hit'] = str(row['hit'])
                yield row


class BeamCSV:
    @staticmethod
    def writer(stream):
        return stream if isinstance(stream, BeamTable) else csv.writer(stream)

    @staticmethod
    def DictReader(stream):
        return stream if isinstance(stream, BeamTable) else csv.DictReader(stream)

    @staticmethod
    def DictWriter(stream, fieldnames):
        if not isinstance(stream, BeamTable):
            return csv.DictWriter(stream, fieldnames=fieldnames)
        stream.fieldnames = tuple(fieldnames)
        return stream


class BeamScratch:
    def __init__(self, directory):
        self.directory = directory

    def __truediv__(self, name):
        if name in ('handoff_beams.csv', 'handoff_heading_beams.csv', 'handoff_registered_beams.csv'):
            return BeamTable(self.directory)
        return self.directory / name


@contextmanager
def buffered_beams(directory):
    """Use only around build_snapshot in a dedicated process without CSV tracing."""
    modules = (replay, lidar_heading, gps_free_map, lidar_views, voxel_coverage)
    previous = {module: module.csv for module in modules}
    try:
        for module in modules:
            module.csv = BeamCSV
        yield BeamScratch(directory)
    finally:
        for module, original in previous.items():
            module.csv = original


def buffered_snapshot(run, directory, checkpoint, **kwargs):
    from drone_inspection.registered_handoff import build_snapshot
    with buffered_beams(directory) as scratch:
        return build_snapshot(run, scratch, checkpoint, **kwargs)
