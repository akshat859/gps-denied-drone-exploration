"""Add SITL-only observations of ULog subscription and shutdown boundaries."""
from gazebo.build_imu_queue_variants import replace_once


HELPER = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#include <px4_platform_common/time.h>
#include <cstdio>

namespace
{
struct InspectionLoggerTopic {
	const char *name;
	unsigned registered{0};
	unsigned accepted{0};
	unsigned rejected{0};
	uint64_t first_timestamp{0};
	uint64_t last_timestamp{0};
};

InspectionLoggerTopic inspection_topics[] = {
	{"vehicle_visual_odometry"}, {"sensor_accel"}, {"sensor_gyro"}, {"sensor_combined"}
};

unsigned long long inspection_logger_host_ns()
{
	struct timespec now{};
	if (px4_clock_gettime(CLOCK_MONOTONIC_RAW, &now) != 0) { return 0; }
	return (unsigned long long)now.tv_sec * 1000000000ULL + (unsigned long long)now.tv_nsec;
}

InspectionLoggerTopic *inspection_logger_topic(const orb_metadata *topic, unsigned instance)
{
	if (instance != 0) { return nullptr; }
	for (auto &entry : inspection_topics) {
		if (strcmp(entry.name, topic->o_name) == 0) { return &entry; }
	}
	return nullptr;
}

void inspection_logger_boundary(const char *stage)
{
	PX4_INFO_RAW("ULOGTRACE,%s,%llu,%llu\n", stage, inspection_logger_host_ns(),
		     (unsigned long long)hrt_absolute_time());
	std::fflush(stdout);
}
}
#endif
'''

START = '''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	for (auto &entry : inspection_topics) { entry = InspectionLoggerTopic{entry.name}; }
	inspection_logger_boundary("start");
#endif
'''

REGISTER = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	if (type == LogType::Full && _writer.is_started(type, LogWriter::BackendFile)) {
		if (auto *entry = inspection_logger_topic(subscription.get_topic(), subscription.get_instance())) {
			entry->registered += inspection_added;
			PX4_INFO_RAW("ULOGTRACE,register,%llu,%llu,%s,%u\n", inspection_logger_host_ns(),
				     (unsigned long long)hrt_absolute_time(), entry->name, (unsigned)inspection_added);
			std::fflush(stdout);
		}
	}
#endif
'''

WRITE = '''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
					if (_writer.is_started(LogType::Full, LogWriter::BackendFile)) {
						if (auto *entry = inspection_logger_topic(sub.get_topic(), sub.get_instance())) {
							if (inspection_written) {
								// All four selected payloads begin with the uint64_t timestamp.
								uint64_t timestamp;
								memcpy(&timestamp, _msg_buffer + sizeof(ulog_message_data_s), sizeof(timestamp));
								if (entry->accepted++ == 0) { entry->first_timestamp = timestamp; }
								entry->last_timestamp = timestamp;
							} else {
								++entry->rejected;
							}
						}
					}
#endif
'''

EXIT = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	inspection_logger_boundary("sampling_exit");
	for (const auto &entry : inspection_topics) {
		PX4_INFO_RAW("ULOGTRACE,summary,%llu,%llu,%s,%u,%u,%u,%llu,%llu\n",
			     inspection_logger_host_ns(), (unsigned long long)hrt_absolute_time(), entry.name,
			     entry.registered, entry.accepted, entry.rejected,
			     (unsigned long long)entry.first_timestamp, (unsigned long long)entry.last_timestamp);
	}
	std::fflush(stdout);
#endif
'''

WRITER_STOPPED = '''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	inspection_logger_boundary("writer_stopped");
#endif
'''


def instrument_logger_boundaries(source):
    include = 'using namespace px4::logger;'
    source = replace_once(source, include, HELPER + '\n' + include)
    start = 'void Logger::run()\n{\n'
    source = replace_once(source, start, start + START)
    add = '\twrite_message(type, &msg, msg_size);\n\t_writer.set_need_reliable_transfer(prev_reliable);'
    source = replace_once(source, add,
        '\t[[maybe_unused]] const bool inspection_added = write_message(type, &msg, msg_size);\n'
        '\t_writer.set_need_reliable_transfer(prev_reliable);\n' + REGISTER)
    write = '\t\t\t\t\tif (write_message(LogType::Full, _msg_buffer, msg_size)) {'
    source = replace_once(source, write,
        '\t\t\t\t\tconst bool inspection_written = write_message(LogType::Full, _msg_buffer, msg_size);\n'
        + WRITE + '\t\t\t\t\tif (inspection_written) {')
    exit_loop = '\n\tpx4_lockstep_unregister_component(_lockstep_component);\n\n\tstop_log_file(LogType::Full);'
    source = replace_once(source, exit_loop, '\n' + EXIT + exit_loop)
    stop_writer = '\t_writer.thread_stop();\n'
    return replace_once(source, stop_writer, stop_writer + WRITER_STOPPED)
