import unittest

from gazebo.coverage_cpu_partition import coverage_cpu_partition, place_capture_commands


class CoverageCpuPartitionTests(unittest.TestCase):
    def test_dual_supervisor_preserves_mapper_and_px4(self):
        cpus = list(range(1,17,2))
        groups = coverage_cpu_partition(cpus, dual_supervisor=True)
        self.assertEqual(groups, dict(gazebo=[1,3,5],mapper=[9],px4=[11,13],supervisor=[7,15]))
        self.assertEqual(sorted(sum(groups.values(),[])),cpus)
        with self.assertRaises(ValueError):
            coverage_cpu_partition(cpus, dual_supervisor=True, isolate_bulk=True)

    def test_isolates_launcher_processes_and_respects_available_cpus(self):
        cpus = {1, 3, 5, 7, 9, 11, 13, 15}
        placement = coverage_cpu_partition(cpus)
        self.assertEqual(set(cpu for group in placement.values() for cpu in group), cpus)
        self.assertEqual(sum(map(len, placement.values())), len(cpus))
        commands = [('px4', ['px4', '-d'], '/tmp'), ('scans', ['gz', 'topic'], None)]
        px4, scans = place_capture_commands(commands, placement)
        self.assertEqual(px4, ('px4', ['taskset', '-c', '11,13', 'px4', '-d'], '/tmp'))
        self.assertEqual(scans, ('scans', ['taskset', '-c', '1,3,5,7', 'gz', 'topic'], None))
        with self.assertRaises(ValueError):
            coverage_cpu_partition(range(7))

    def test_bulk_recorders_have_their_own_cpu(self):
        partition = coverage_cpu_partition(range(8), isolate_bulk=True)
        self.assertEqual(sorted(cpu for group in partition.values() for cpu in group), list(range(8)))
        commands = [(name, [name], None) for name in ('gazebo', 'px4', 'poses', 'gazebo-clock')]
        self.assertEqual([cmd[2] for _, cmd, _ in place_capture_commands(commands, partition)],
                         ['0,1,2,3', '6', '5', '5'])
