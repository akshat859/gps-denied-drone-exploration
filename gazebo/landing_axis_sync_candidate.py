"""Isolated SITL candidate that synchronizes X and Y separately during AUTO_LAND."""
from gazebo.build_imu_queue_variants import replace_once


HEADER = 'src/lib/motion_planning/PositionSmoothing.hpp'
SMOOTHER = 'src/lib/motion_planning/PositionSmoothing.cpp'
AUTO_TASK = 'src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp'

ACTIVATION = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	static const bool inspection_owned_sim = [] {
		const char *partition = std::getenv("GZ_PARTITION");
		constexpr char prefix[] = "inspection_supervised_lifecycle_";
		return partition && std::strncmp(partition, prefix, sizeof(prefix) - 1) == 0;
	}();
	const bool inspection_land_xy_only = inspection_owned_sim && _type == WaypointType::land;
	_position_smoothing.setVerticalSynchronization(!inspection_land_xy_only);
	if (inspection_land_xy_only && _type_previous != WaypointType::land) {
		PX4_INFO_RAW("LAND_SYNC,XY_ONLY,%llu\n", (unsigned long long)hrt_absolute_time());
	}
#endif
'''


BRAKE_TARGET = r'''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	if (inspection_owned_sim && _type == WaypointType::land
	    && _sub_vehicle_status.get().nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND) {
		// Use the integrated stopping position while keeping the native descent request.
		_position_setpoint.xy() = Vector2f(NAN, NAN);
		_velocity_setpoint.xy() = Vector2f(0.f, 0.f);
		if (_type_previous != WaypointType::land) {
			PX4_INFO_RAW("LAND_BRAKE,XY_ZERO,%llu\n", (unsigned long long)hrt_absolute_time());
		}
	}
#endif
'''


def add_landing_brake_target(source):
    gate, sync = ACTIVATION.split('\tconst bool inspection_land_xy_only', 1)
    source = replace_once(source, ACTIVATION, '#if defined(CONFIG_ARCH_BOARD_PX4_SITL)\n'
        '\tconst bool inspection_land_xy_only' + sync)
    anchor = '\t_checkEmergencyBraking();\n\tVector3f waypoints[]'
    return replace_once(source, anchor, gate + '#endif\n' + BRAKE_TARGET + anchor)


def add_landing_axis_sync(path, source):
    if path == HEADER:
        source = replace_once(source, '\npublic:\n', '\npublic:\n'
            '\t// Keep the horizontal axes synchronized when vertical synchronization is disabled.\n'
            '\tinline void setVerticalSynchronization(bool enabled) { _sync_vertical = enabled; }\n\n')
        return replace_once(source, '\tVelocitySmoothing _trajectory[3];',
            '\tbool _sync_vertical{true};\n\tVelocitySmoothing _trajectory[3];')
    if path == SMOOTHER:
        return replace_once(source, 'VelocitySmoothing::timeSynchronization(_trajectory, 3);',
            'VelocitySmoothing::timeSynchronization(_trajectory, _sync_vertical ? 3 : 2);')
    if path == AUTO_TASK:
        source = replace_once(source, '#include "FlightTaskAuto.hpp"', '#include "FlightTaskAuto.hpp"\n'
            '#if defined(CONFIG_ARCH_BOARD_PX4_SITL)\n#include <cstdlib>\n#include <cstring>\n#endif')
        anchor = '\tPositionSmoothing::PositionSmoothingSetpoints smoothed_setpoints;'
        return replace_once(source, anchor, ACTIVATION + anchor)
    raise ValueError(f'Unexpected landing synchronization source: {path}')
