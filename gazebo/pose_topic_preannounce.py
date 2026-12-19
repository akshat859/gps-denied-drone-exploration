"""Prepare the SITL visual odometry topic before its first real publication."""
from gazebo.build_imu_queue_variants import replace_once


RECEIVER_START = 'void MavlinkReceiver::start()\n{\n'
PREANNOUNCE = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	if (_mavlink.get_instance_id() == 0) {
		// advertise() passes nullptr to uORB. The receive path publishes real data.
		const bool advertised = _visual_odometry_pub.advertise();
		PX4_INFO_RAW("POSEBOOT,A,%llu,%llu,%u\n", inspection_pose_host_ns(),
			     (unsigned long long)hrt_absolute_time(), (unsigned)advertised);
		std::fflush(stdout);
	}
#endif
'''


def preannounce_pose_topic(source):
    if 'INSPECTION_POSE_TRACE_HELPER_BEGIN' not in source:
        raise ValueError('The isolated receiver trace is required for the startup observation')
    return replace_once(source, RECEIVER_START, RECEIVER_START + PREANNOUNCE)
