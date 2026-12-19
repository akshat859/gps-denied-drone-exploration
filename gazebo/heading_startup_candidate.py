"""Private Gazebo uniform-field startup experiment for native PX4 mag fusion."""
from gazebo.build_imu_queue_variants import replace_once


MAG_CONTROL = 'src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp'

TRANSITION = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) && defined(CONFIG_EKF2_TERRAIN)
				// The owned inspection world models a uniform magnetic field.
				static const bool inspection_world = [] {
					const char *partition = std::getenv("GZ_PARTITION");
					const char *world = std::getenv("PX4_GZ_WORLD");
					constexpr char prefix[] = "inspection_supervised_lifecycle_";
					return partition && std::strncmp(partition, prefix, sizeof(prefix) - 1) == 0
					       && world && std::strcmp(world, "partitioned_inspection") == 0;
				}();
				const float height_m = getTerrainVPos() + _gpos.altitude();
				const float heading_innovation_rad = _mag_heading_innov_lpf.getState();
				if (inspection_world && _params.ekf2_mag_type == MagFuseType::AUTO
				    && _control_status.flags.in_air && !_control_status.flags.mag_aligned_in_flight
				    && _control_status.flags.mag_hdg && !_control_status.flags.yaw_manual
				    && _control_status.flags.ev_pos && starting_conditions_passing
				    && !aid_src.innovation_rejected && height_m >= 1.f && height_m <= 1.4f
				    && _state.vel.xy().norm() <= .05f && fabsf(heading_innovation_rad) <= .035f) {
					// Initialize magnetic field states using the current attitude.
					resetMagStates(_mag_lpf.getState(), false);
					_control_status.flags.mag_aligned_in_flight = true;
					_flt_mag_align_start_time = _time_delayed_us;
					aid_src.time_last_fuse = imu_sample.time_us;
					PX4_INFO_RAW("MAG_ALIGN,CONTINUOUS,%llu,%ld,%ld\n",
						     (unsigned long long)imu_sample.time_us, lroundf(height_m * 1000.f),
						     lroundf(heading_innovation_rad * 1000000.f));
				} else
#endif
'''


def add_heading_startup(source):
    source = replace_once(source, '#include "ekf.h"', '#include "ekf.h"\n'
        '#if defined(CONFIG_ARCH_BOARD_PX4_SITL) && defined(CONFIG_EKF2_TERRAIN)\n'
        '#include <cstdlib>\n#include <cstring>\n#include <px4_platform_common/log.h>\n#endif')
    anchor = '\t\t\t\tif ((checkHaglYawResetReq()'
    return replace_once(source, anchor, TRANSITION + anchor)
