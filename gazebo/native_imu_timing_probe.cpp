// Isolated test of the installed PX4 estimator IMU interface. No vehicle I/O.
#include <estimator_interface.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

class ImuInterfaceProbe : public EstimatorInterface {
public:
    ~ImuInterfaceProbe() override = default;
protected:
    bool init(uint64_t) override
    {
        _obs_buffer_length = 12;
        return _imu_buffer.allocate(12) && _output_predictor.allocate(12);
    }
};

int main(int argc, char **argv)
{
    const int gap_index = argc > 1 ? std::atoi(argv[1]) : 501;
    const int gap_us = argc > 2 ? std::atoi(argv[2]) : 36000;
    const bool split = argc > 3 && std::strcmp(argv[3], "split") == 0;
    if (gap_index < 20 || gap_index > 600 || gap_us < 4000 || gap_us % 4000 != 0) {
        return 2;
    }
    ImuInterfaceProbe ekf;
    ekf.getParamHandle()->ekf2_predict_us = 10000;
    uint64_t stamp = 1000000;
    uint64_t previous_output = 0;
    std::puts("input_index,input_time_us,raw_dt_us,buffer_time_us,buffer_dt_s,buffer_delta_z_m_s,level_gravity_step_m_s");
    for (int i = 0; i < 650; ++i) {
        const int parts = split && i == gap_index ? gap_us / 4000 : 1;
        for (int part = 0; part < parts; ++part) {
        const int dt_us = i == gap_index && !split ? gap_us : 4000;
        stamp += dt_us;
        imuSample sample{};
        sample.time_us = stamp;
        sample.delta_ang_dt = static_cast<float>(dt_us) * 1e-6f;
        sample.delta_vel_dt = sample.delta_ang_dt;
        sample.delta_vel = Vector3f{0.f, 0.f, -9.80665f * sample.delta_vel_dt};
        ekf.setIMUData(sample);
        const auto &buffered = ekf.get_imu_sample_delayed();
        if ((buffered.time_us != previous_output || i == 649) && i >= gap_index - 20) {
            std::printf("%d,%llu,%d,%llu,%.9g,%.9g,%.9g\n", i,
                static_cast<unsigned long long>(stamp), dt_us,
                static_cast<unsigned long long>(buffered.time_us),
                static_cast<double>(buffered.delta_vel_dt),
                static_cast<double>(buffered.delta_vel(2)),
                static_cast<double>(buffered.delta_vel(2) + 9.80665f * buffered.delta_vel_dt));
        }
        previous_output = buffered.time_us;
        }
    }
    return 0;
}
