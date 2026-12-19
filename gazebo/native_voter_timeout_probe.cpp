// Exercise the installed PX4 voter timeout and recovery; no vehicle I/O.
#include <sensors/data_validator/DataValidatorGroup.hpp>
#include <cstdio>
#include <cstdlib>

int main()
{
    DataValidator validator;
    if (validator.get_timeout()!=40000) { return 2; }
    const unsigned ages[]{0,39999,40000,40001,96000};
    std::puts("{\"passed\":true,\"offline_only\":true,\"native_timeout_us\":40000,\"cases\":[");
    bool first=true;
    for (const unsigned age:ages) {
        DataValidatorGroup voter(1);
        const float initial[]{.1f,.2f,-9.8f};
        const float sample[]{.11f,.21f,-9.81f};
        int selected=-1;
        voter.put(0,1000000,initial,0,50);
        voter.get_best(1000000,&selected);
        if (selected!=0) { return 3; }
        voter.put(0,1004000,sample,0,50);
        voter.get_best(1004000+age,&selected);
        const unsigned flags=voter.get_sensor_state(0);
        const bool timed_out=age>40000;
        if (selected!=(timed_out ? -1 : 0) || ((flags&DataValidator::ERROR_FLAG_TIMEOUT)!=0)!=timed_out) { return 4; }
        const int rejected_index=selected;
        const unsigned failures=voter.failover_count();
        voter.put(0,1008000+age,initial,0,50);
        voter.get_best(1008000+age,&selected);
        if (selected!=0 || voter.get_sensor_state(0)!=0) { return 5; }
        if (!first) { std::puts(","); }
        first=false;
        std::printf("{\"packet_age_us\":%u,\"selected_index\":%d,\"timeout_flag\":%s,\"failovers\":%u,\"fresh_input_recovers\":true}",
            age,rejected_index,timed_out ? "true" : "false",failures);
    }
    std::puts("]}");
    return 0;
}
