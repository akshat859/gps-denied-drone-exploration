"""Capture actual SITL IMU values in PID-specific kernel-backed evidence files."""
from gazebo.build_imu_queue_variants import replace_once


HEADER_PATH = 'src/lib/inspection_imu_evidence.hpp'
HEADER = r'''#pragma once
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace inspection_imu
{
// Fixed layout read by the offline analyzer. Each stream has a single writer.
struct Record {
	uint64_t sample_us;
	uint64_t publication_us;
	uint64_t host_ns;
	float accel[3];
	float gyro[3];
	uint32_t sequence;
	uint32_t status;
	uint32_t accel_dt;
	uint32_t gyro_dt;
};
static_assert(sizeof(Record) == 64);

class EvidenceFile
{
public:
	explicit EvidenceFile(const char *stream)
	{
		const char *partition = std::getenv("GZ_PARTITION");
		constexpr char scope[] = "inspection_supervised_lifecycle_";
		if (!partition || std::strncmp(partition, scope, sizeof(scope) - 1) != 0) { return; }
		char name[96];
		std::snprintf(name, sizeof(name), "../imu-evidence-%d-%s.bin", static_cast<int>(getpid()), stream);
		_fd = open(name, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
		if (_fd < 0) { PX4_ERR("could not open SITL IMU evidence file"); }
	}

	~EvidenceFile() { if (_fd >= 0) { close(_fd); } }

	void append(Record record)
	{
		if (_fd < 0) { return; }
		if (_count == 65536) {
			PX4_ERR("SITL IMU evidence capacity exhausted");
			close(_fd);
			_fd = -1;
			return;
		}
		struct timespec now{};
		if (px4_clock_gettime(CLOCK_MONOTONIC_RAW, &now) == 0) {
			record.host_ns = static_cast<uint64_t>(now.tv_sec) * 1000000000ULL + now.tv_nsec;
		}
		record.sequence = ++_count;
		// A completed write reaches the kernel independently of the PX4 logger.
		if (write(_fd, &record, sizeof(record)) != static_cast<ssize_t>(sizeof(record))) {
			PX4_ERR("short write in SITL IMU evidence stream");
			close(_fd);
			_fd = -1;
		}
	}

private:
	int _fd{-1};
	uint32_t _count{0};
};
}
#endif
'''


def instrument_raw(source):
    include = '#include "GZBridge.hpp"'
    source = replace_once(source, include, include + '\n#include "../../../lib/inspection_imu_evidence.hpp"')
    source = replace_once(source, '\t_sensor_accel_pub.publish(accel);', '''#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	const bool accel_published = _sensor_accel_pub.publish(accel);
#else
	_sensor_accel_pub.publish(accel);
#endif''')
    return replace_once(source, '\t_sensor_gyro_pub.publish(gyro);', '''#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	const bool gyro_published = _sensor_gyro_pub.publish(gyro);
	static inspection_imu::EvidenceFile evidence("raw");
	evidence.append({timestamp, timestamp, 0, {accel.x, accel.y, accel.z}, {gyro.x, gyro.y, gyro.z},
		0, static_cast<uint32_t>(accel_published) | (static_cast<uint32_t>(gyro_published) << 1), 0, 0});
#else
	_sensor_gyro_pub.publish(gyro);
#endif''')


def instrument_integrator(source):
    include = '#include "VehicleIMU.hpp"'
    source = replace_once(source, include, include + '\n#include "../../../lib/inspection_imu_evidence.hpp"')
    return replace_once(source, '\t\t\t_vehicle_imu_pub.publish(imu);', '''#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			const bool published = _vehicle_imu_pub.publish(imu);
			if (_instance == 0) {
				static inspection_imu::EvidenceFile evidence("integrator");
				evidence.append({imu.timestamp_sample, imu.timestamp, 0,
					{imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]},
					{imu.delta_angle[0], imu.delta_angle[1], imu.delta_angle[2]},
					0, static_cast<uint32_t>(published), imu.delta_velocity_dt, imu.delta_angle_dt});
			}
#else
			_vehicle_imu_pub.publish(imu);
#endif''')


def instrument_estimator(source):
    include = '#include "EKF2.hpp"'
    source = replace_once(source, include, include + '\n#include "../../lib/inspection_imu_evidence.hpp"')
    anchor = '\t\timu_updated = _sensor_combined_sub.update(&sensor_combined);'
    return replace_once(source, anchor, anchor + '''
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (imu_updated) {
			static inspection_imu::EvidenceFile evidence("estimator");
			evidence.append({sensor_combined.timestamp, 0, 0,
				{sensor_combined.accelerometer_m_s2[0], sensor_combined.accelerometer_m_s2[1],
				 sensor_combined.accelerometer_m_s2[2]},
				{sensor_combined.gyro_rad[0], sensor_combined.gyro_rad[1], sensor_combined.gyro_rad[2]},
				0, 1, sensor_combined.accelerometer_integral_dt, sensor_combined.gyro_integral_dt});
		}
#endif
''')
