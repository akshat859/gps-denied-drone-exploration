// Native PX4 integrator/coning/downsampler conservation test; no vehicle I/O.
#include <estimator_interface.h>
#include <sensors/Integrator.hpp>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

class InterfaceProbe : public EstimatorInterface {
protected:
    bool init(uint64_t) override
    {
        _obs_buffer_length = 12;
        return _imu_buffer.allocate(12) && _output_predictor.allocate(12);
    }
};

struct ResultRow { uint64_t time; std::array<float,7> values; };
struct Result { std::vector<ResultRow> rows; int dropped{0}; int max_queue{0}; };

Result run(int profile, int capacity, bool over_capacity)
{
    InterfaceProbe ekf;
    ekf.getParamHandle()->ekf2_predict_us = 10000;
    sensors::Integrator accel;
    sensors::IntegratorConing gyro;
    accel.set_reset_interval(4000);
    gyro.set_reset_interval(4000);
    std::deque<int> queue;
    Result result;
    uint64_t last_source = 1000000;
    uint64_t last_output = 0;
    auto consume = [&](int i) {
        const uint64_t stamp = 1000000 + static_cast<uint64_t>(i+1)*4000;
        const float dt = static_cast<float>(stamp-last_source)*1e-6f;
        const double t = static_cast<double>(i)*.004;
        Vector3f a{}, w{};
        if (profile == 0) {
            a = Vector3f{static_cast<float>(.7*std::sin(1.3*t)), static_cast<float>(.5*std::cos(.9*t)),
                static_cast<float>(-9.80665+.3*std::sin(.7*t))};
            w = Vector3f{static_cast<float>(.6*std::sin(2.1*t)), static_cast<float>(.5*std::cos(1.7*t)),
                static_cast<float>(.4*std::sin(.8*t))};
        } else if (profile == 1) {
            a = Vector3f{static_cast<float>(.8*std::sin(.07*t*t)),static_cast<float>(.6*std::cos(.11*t*t)),
                static_cast<float>(-9.80665+.4*std::sin(.05*t*t))};
            w = Vector3f{static_cast<float>(.5*std::sin(.09*t*t)),static_cast<float>(.7*std::cos(.13*t*t)),
                static_cast<float>(.3*std::sin(.17*t*t))};
        } else {
            const float sign = (i/11)%2 ? 1.f : -1.f;
            a = Vector3f{sign*.9f, static_cast<float>((i%7)-3)*.1f, -9.80665f+sign*.4f};
            w = Vector3f{sign*.7f,static_cast<float>((i%5)-2)*.2f,-sign*.5f};
        }
        accel.put(a,dt);
        gyro.put(w,dt);
        imuSample input{};
        uint32_t da_dt = 0, dv_dt = 0;
        if (!accel.reset(input.delta_vel,dv_dt) || !gyro.reset(input.delta_ang,da_dt)) { std::abort(); }
        input.time_us = stamp;
        input.delta_vel_dt = static_cast<float>(dv_dt)*1e-6f;
        input.delta_ang_dt = static_cast<float>(da_dt)*1e-6f;
        ekf.setIMUData(input);
        const auto &output = ekf.get_imu_sample_delayed();
        if (output.time_us && output.time_us != last_output) {
            result.rows.push_back({output.time_us,{output.delta_vel_dt,output.delta_ang(0),output.delta_ang(1),
                output.delta_ang(2),output.delta_vel(0),output.delta_vel(1),output.delta_vel(2)}});
        }
        last_output = output.time_us;
        last_source = stamp;
    };
    for (int i=0;i<20000;++i) {
        if (!capacity) { consume(i); continue; }
        if (static_cast<int>(queue.size()) == capacity) { queue.pop_front(); ++result.dropped; }
        queue.push_back(i);
        if (static_cast<int>(queue.size()) > result.max_queue) { result.max_queue = static_cast<int>(queue.size()); }
        bool paused = false;
        const std::array<int,5> starts{5000,7500,10000,12500,15000};
        const std::array<int,5> lengths{5,15,over_capacity ? 80 : 25,45,60};
        for (unsigned k=0;k<starts.size();++k) {
            paused = paused || (i>=starts[k] && i<starts[k]+lengths[k]);
        }
        if (!paused) {
            while (!queue.empty()) { const int next=queue.front(); queue.pop_front(); consume(next); }
        }
    }
    return result;
}

bool equal(const Result &a,const Result &b)
{
    if (a.rows.size()!=b.rows.size()) { return false; }
    for (unsigned i=0;i<a.rows.size();++i) {
        if (a.rows[i].time!=b.rows[i].time || std::memcmp(a.rows[i].values.data(),b.rows[i].values.data(),7*sizeof(float))) { return false; }
    }
    return true;
}

int main()
{
    std::puts("{\"passed\":true,\"offline_only\":true,\"cases\":12,\"synthetic_profiles\":3,\"rows\":[");
    bool first=true;
    for (int profile=0;profile<3;++profile) {
        const auto baseline=run(profile,0,false);
        for (int mode=0;mode<4;++mode) {
            const int capacity=mode==0 ? 0 : mode==2 ? 8 : 64;
            const auto result=run(profile,capacity,mode==3);
            const bool identical=equal(baseline,result);
            const bool expected=mode<2;
            if (identical!=expected || (expected ? result.dropped!=0 : result.dropped<=0)) { return 2; }
            if (!first) { std::puts(","); }
            first=false;
            std::printf("{\"profile\":%d,\"mode\":%d,\"capacity\":%d,\"max_queue\":%d,\"dropped\":%d,\"native_output_rows\":%zu,\"bitwise_equal_to_direct\":%s}",
                profile,mode,capacity,result.max_queue,result.dropped,result.rows.size(),identical ? "true" : "false");
        }
    }
    std::puts("]}");
    return 0;
}
