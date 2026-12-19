"""Drain a bounded snapshot of queued, full-rate SITL logger topics on stop."""
from gazebo.build_imu_queue_variants import replace_once
from gazebo.logger_boundary_instrumentation import WRITE


INCLUDES = '''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#include <uORB/uORBDeviceMaster.hpp>
#include <uORB/uORBDeviceNode.hpp>
#include <uORB/uORBManager.hpp>
#endif
'''

DRAIN = r'''
	// Explicit logger stop reaches this path while the simulator can still publish.
	// Consume only generations queued at each topic's snapshot, and preserve errors.
	if (_writer.is_started(LogType::Full, LogWriter::BackendFile)) {
		auto *master = uORB::Manager::get_instance()->get_device_master();
		_writer.lock();

		for (int sub_idx = 0; sub_idx < _num_subscriptions; ++sub_idx) {
			LoggerSubscription &sub = _subscriptions[sub_idx];
			auto *topic = inspection_logger_topic(sub.get_topic(), sub.get_instance());
			const char *name = sub.get_topic()->o_name;
			if (!topic && !(sub.get_instance() == 0 && strcmp(name, "vehicle_imu") == 0)) { continue; }

			const auto *node = master ? master->getDeviceNode(sub.get_topic(), sub.get_instance()) : nullptr;
			const bool ready = node && sub.valid() && sub.get_interval_us() == 0 && sub.msg_id != MSG_ID_INVALID;
			const unsigned initial = sub.get_last_generation();
			const auto begin = inspection_logger_host_ns();
			const unsigned pending = ready ? node->updates_available(initial) : 0;
			const auto end = inspection_logger_host_ns();
			unsigned copied = 0;
			uint64_t first = 0;
			uint64_t last = 0;
			bool complete = ready && pending <= node->get_queue_size();

			while (complete && copied < pending) {
				if (!copy_if_updated(sub_idx, _msg_buffer + sizeof(ulog_message_data_s), false)
				    || sub.get_last_generation() != initial + copied + 1) {
					complete = false;
					break;
				}

				const size_t msg_size = sizeof(ulog_message_data_s) + sub.get_topic()->o_size_no_padding;
				ulog_message_data_s header{};
				header.msg_size = static_cast<uint16_t>(msg_size - ULOG_MSG_HEADER_LEN);
				header.msg_id = sub.msg_id;
				memcpy(_msg_buffer, &header, sizeof(header));
				const bool inspection_written = write_message(LogType::Full, _msg_buffer, msg_size);
''' + WRITE + r'''
				if (!inspection_written) {
					complete = false;
					break;
				}
				memcpy(&last, _msg_buffer + sizeof(ulog_message_data_s), sizeof(last));
				if (copied++ == 0) { first = last; }
			}

			PX4_INFO_RAW("ULOGDRAIN,%s,%llu,%llu,%u,%u,%u,%u,%llu,%llu\n", name,
				     begin, end, (unsigned)ready, pending, copied, (unsigned)complete,
				     (unsigned long long)first, (unsigned long long)last);
		}
		_writer.unlock();
		_writer.notify();
		std::fflush(stdout);
	}
'''


def add_final_topic_drain(source):
    source = replace_once(source, '#include <uORB/uORBMessageFields.hpp>',
        '#include <uORB/uORBMessageFields.hpp>' + INCLUDES)
    exit_trace = '\tinspection_logger_boundary("sampling_exit");'
    return replace_once(source, exit_trace, DRAIN + exit_trace)
