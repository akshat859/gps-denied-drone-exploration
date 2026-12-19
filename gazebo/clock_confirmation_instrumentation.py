"""Diagnostic-only native clock confirmation; no Timesync decisions are changed."""
from gazebo.build_imu_queue_variants import replace_once


HELPER='''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#include <px4_platform_common/time.h>
#include <px4_platform_common/log.h>
#include <cstdio>
static unsigned long long inspection_clock_host_ns()
{
    struct timespec value{};
    if (px4_clock_gettime(CLOCK_MONOTONIC_RAW, &value) != 0) { return 0; }
    return (unsigned long long)value.tv_sec * 1000000000ULL + (unsigned long long)value.tv_nsec;
}
#endif
'''

EMIT='''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
        static const unsigned long long inspection_clock_session = inspection_clock_host_ns();
        PX4_INFO_RAW("CLOCKSYNC,S,%llu,%llu,%llu,%llu,%u,%u,%lld,%u\\n",
            inspection_clock_host_ns(),inspection_clock_session,
            (unsigned long long)tsync_status.timestamp,
            (unsigned long long)tsync_status.remote_timestamp,
            (unsigned)_sequence,(unsigned)sync_converged(),
            (long long)tsync_status.estimated_offset,(unsigned)tsync_status.round_trip_time);
        std::fflush(stdout);
#endif
'''


def instrument_clock_confirmation(text):
    text=replace_once(text,'#include "Timesync.hpp"','#include "Timesync.hpp"\n'+HELPER)
    return replace_once(text,'\t\t_timesync_status_pub.publish(tsync_status);',
        '\t\t_timesync_status_pub.publish(tsync_status);'+EMIT)
