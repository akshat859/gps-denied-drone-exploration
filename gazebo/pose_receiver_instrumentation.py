"""SITL observation-only ODOMETRY decode/publication trace; no filter changes."""
from gazebo.build_imu_queue_variants import replace_once


HELPER = '''
// INSPECTION_POSE_TRACE_HELPER_BEGIN
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#include <px4_platform_common/time.h>
#include <cstdio>
static unsigned long long inspection_pose_host_ns()
{
    struct timespec value{};
    if (px4_clock_gettime(CLOCK_MONOTONIC_RAW, &value) != 0) { return 0; }
    return (unsigned long long)value.tv_sec * 1000000000ULL + (unsigned long long)value.tv_nsec;
}
static unsigned long long inspection_pose_session()
{
    static const unsigned long long session = inspection_pose_host_ns();
    return session;
}
#endif
// INSPECTION_POSE_TRACE_HELPER_END
'''

RECEIVED = '''
// INSPECTION_POSE_RECEIVED_BEGIN
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
    PX4_INFO_RAW("POSETRACE,R,%llu,%llu,%llu,%.9g,%.9g,%.9g,%u,%u,%u\\n",
        inspection_pose_host_ns(), inspection_pose_session(), (unsigned long long)odom_in.time_usec,
        (double)odom_in.x, (double)odom_in.y, (double)odom_in.z,
        (unsigned)msg->seq, (unsigned)msg->sysid, (unsigned)msg->compid);
    std::fflush(stdout);
#endif
// INSPECTION_POSE_RECEIVED_END
'''

PUBLISHED = '''
// INSPECTION_POSE_PUBLISHED_BEGIN
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
        PX4_INFO_RAW("POSETRACE,P,%llu,%llu,%llu,%llu,%llu,%.9g,%.9g,%.9g,%u\\n",
            inspection_pose_host_ns(), inspection_pose_session(), (unsigned long long)odom_in.time_usec,
            (unsigned long long)odom.timestamp_sample, (unsigned long long)odom.timestamp,
            (double)odom.position[0], (double)odom.position[1], (double)odom.position[2],
            (unsigned)inspection_pose_published);
        std::fflush(stdout);
#endif
// INSPECTION_POSE_PUBLISHED_END
'''


def instrument_pose_receiver(text):
    text = replace_once(text, '#include "mavlink_receiver.h"', '#include "mavlink_receiver.h"\n'+HELPER)
    text = replace_once(text, '\tmavlink_msg_odometry_decode(msg, &odom_in);',
        '\tmavlink_msg_odometry_decode(msg, &odom_in);'+RECEIVED)
    return replace_once(text, '\t\t_visual_odometry_pub.publish(odom);',
        '\t\t{\n\t\tconst bool inspection_pose_published = _visual_odometry_pub.publish(odom);'+PUBLISHED+'\t\t}\n')


def remove_pose_trace(text):
    return (text.replace('\n'+HELPER, '').replace(RECEIVED, '')
        .replace('\t\t{\n\t\tconst bool inspection_pose_published = _visual_odometry_pub.publish(odom);'+PUBLISHED+'\t\t}\n',
                 '\t\t_visual_odometry_pub.publish(odom);'))
