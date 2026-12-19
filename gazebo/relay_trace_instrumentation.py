"""Add observational relay traces without changing voting or subscription calls."""
from gazebo.build_imu_queue_variants import replace_once


def instrument_voted(text):
    text=replace_once(text,"\t\tvehicle_imu_s imu_report;","\t\tvehicle_imu_s imu_report;\n        const unsigned inspection_generation_before = _vehicle_imu_sub[uorb_index].get_last_generation();")
    anchor="\t\t\t// copy corresponding vehicle_imu_status for accel & gyro error counts"
    trace='''            if (time_now_us >= 60000000 && time_now_us <= 66000000) {
                PX4_INFO_RAW("RELAY_TRACE,I,%llu,%llu,%d,%u,%u,%llu,%llu,%u,%u\\n",
                    (unsigned long long)time_now_us, (unsigned long long)hrt_absolute_time(), uorb_index,
                    inspection_generation_before, _vehicle_imu_sub[uorb_index].get_last_generation(),
                    (unsigned long long)imu_report.timestamp, (unsigned long long)imu_report.timestamp_sample,
                    imu_report.delta_velocity_dt, imu_report.delta_angle_dt);
            }
'''
    text=replace_once(text,anchor,trace+anchor)
    anchor="\t// write data for the best sensor to output variables"
    trace='''    if (time_now_us >= 60000000 && time_now_us <= 66000000) {
        PX4_INFO_RAW("RELAY_TRACE,V,%llu,%llu,%d,%d,%u,%u,%u,%u,%llu\\n",
            (unsigned long long)time_now_us,(unsigned long long)hrt_absolute_time(),accel_best_index,gyro_best_index,
            _accel.voter.get_sensor_state(0),_gyro.voter.get_sensor_state(0),
            (unsigned)_accel.last_best_vote,(unsigned)_gyro.last_best_vote,
            (unsigned long long)_last_sensor_data[0].timestamp);
    }
'''
    text=replace_once(text,anchor,trace+anchor)
    anchor="\t\t\t\tif (_vehicle_imu_sub[i].copy(&report)) {"
    trace='''                const unsigned inspection_copy_before = _vehicle_imu_sub[i].get_last_generation();
'''
    after='''
                    if (time_now_us >= 60000000 && time_now_us <= 66000000) {
                        PX4_INFO_RAW("RELAY_TRACE,C,%llu,%llu,%d,%u,%u,%llu\\n",
                            (unsigned long long)time_now_us,(unsigned long long)hrt_absolute_time(),i,
                            inspection_copy_before,_vehicle_imu_sub[i].get_last_generation(),
                            (unsigned long long)report.timestamp_sample);
                    }
'''
    text=replace_once(text,anchor,trace+anchor+after)
    return text


def instrument_sensors(text):
    anchor="\t\t_sensor_pub.publish(_sensor_combined);"
    trace='''        if (hrt_absolute_time() >= 60000000 && hrt_absolute_time() <= 66000000) {
            PX4_INFO_RAW("RELAY_TRACE,S,%llu,%llu,%u,%u\\n",(unsigned long long)hrt_absolute_time(),
                (unsigned long long)_sensor_combined.timestamp,
                _sensor_combined.accelerometer_integral_dt,_sensor_combined.gyro_integral_dt);
        }
'''
    return replace_once(text,anchor,trace+anchor)


def add_unarmed_delay(text):
    text=replace_once(text,'#include "sensors.hpp"','#include "sensors.hpp"\n#include <cstdlib>\n#include <unistd.h>')
    anchor="\t_voted_sensors_update.sensorsPoll(_sensor_combined);"
    delay='''    // Opt-in fault injection in a private diagnostic build; never while armed.
    static bool inspection_delay_done = false;
    static const char *inspection_delay_env = std::getenv("INSPECTION_RELAY_DELAY");
    if (!inspection_delay_done && inspection_delay_env && inspection_delay_env[0] == '1'
        && !_armed && hrt_absolute_time() >= 62500000 && _vehicle_imu_sub[0].updated()) {
        inspection_delay_done = true;
        PX4_INFO_RAW("RELAY_DELAY,B,%llu,%u\\n",(unsigned long long)hrt_absolute_time(),
            _vehicle_imu_sub[0].get_last_generation());
        ::usleep(120000);
        PX4_INFO_RAW("RELAY_DELAY,E,%llu,%u\\n",(unsigned long long)hrt_absolute_time(),
            _vehicle_imu_sub[0].get_last_generation());
    }
'''
    return replace_once(text,anchor,delay+anchor)
