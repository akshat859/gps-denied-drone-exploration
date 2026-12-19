"""Private SITL diagnostic transport; does not alter native sensor decisions."""
from gazebo.build_imu_queue_variants import replace_once


HOST_HELPER='''
#include <px4_platform_common/time.h>
#include <cstdio>
static unsigned long long inspection_host_ns()
{
    struct timespec value{};
    if (px4_clock_gettime(CLOCK_MONOTONIC_RAW, &value) != 0) { return 0; }
    return (unsigned long long)value.tv_sec * 1000000000ULL + (unsigned long long)value.tv_nsec;
}
'''


def instrument_ekf_supervisor(text):
    text=replace_once(text,'#include "EKF2.hpp"','#include "EKF2.hpp"\n'+HOST_HELPER)
    anchor="\t\timu_updated = _sensor_combined_sub.update(&sensor_combined);"
    emit='''
        if (imu_updated) {
            static bool inspection_begin = false;
            if (!inspection_begin) {
                inspection_begin = true;
                PX4_INFO_RAW("SUPERVISOR,B,%llu,%llu\\n",inspection_host_ns(),
                    (unsigned long long)sensor_combined.timestamp);
            }
            const unsigned inspection_reset_count = _ekf.get_quat_reset_count()
                + _ekf.get_velNE_reset_count() + _ekf.get_velD_reset_count()
                + _ekf.get_posNE_reset_count() + _ekf.get_posD_reset_count();
            PX4_INFO_RAW("SUPERVISOR,P,%llu,%llu,%u,%u,%u\\n",inspection_host_ns(),
                (unsigned long long)sensor_combined.timestamp,sensor_combined.gyro_integral_dt,
                sensor_combined.accelerometer_integral_dt,inspection_reset_count);
            std::fflush(stdout);
        }
'''
    return replace_once(text,anchor,anchor+emit)


def instrument_voter_supervisor(text):
    text=replace_once(text,'#include "voted_sensors_update.h"','#include "voted_sensors_update.h"\n'+HOST_HELPER)
    anchor="\t// write data for the best sensor to output variables"
    emit='''    PX4_INFO_RAW("SUPERVISOR,V,%llu,%llu,%d,%d,%u,%u\\n",inspection_host_ns(),
        (unsigned long long)time_now_us,accel_best_index,gyro_best_index,
        _accel.voter.get_sensor_state(0),_gyro.voter.get_sensor_state(0));
    std::fflush(stdout);
'''
    return replace_once(text,anchor,emit+anchor)
