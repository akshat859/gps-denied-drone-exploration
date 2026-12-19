// Stream real /clock observations from an owned Gazebo partition.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>

namespace {
void clock_message(const gz::msgs::Clock &message)
{
    timespec received{};
    if (clock_gettime(CLOCK_MONOTONIC_RAW, &received) != 0 || !message.has_sim()) {
        std::exit(1);
    }
    const auto &stamp = message.sim();
    if (stamp.sec() < 0 || stamp.nsec() < 0 || stamp.nsec() >= 1000000000) {
        std::exit(1);
    }
    const long long sim_ns = stamp.sec() * 1000000000LL + stamp.nsec();
    const long long receive_ns = received.tv_sec * 1000000000LL + received.tv_nsec;
    if (std::printf("%lld %lld\n", sim_ns, receive_ns) < 0 || std::fflush(stdout) != 0) {
        std::exit(1);
    }
}
}

int main()
{
    const char *partition = std::getenv("GZ_PARTITION");
    constexpr char prefix[] = "inspection_supervised_lifecycle_";
    if (!partition || std::strncmp(partition, prefix, sizeof(prefix) - 1) != 0) {
        return 2;
    }
    gz::transport::Node node;
    if (!node.Subscribe("/clock", clock_message)) {
        return 1;
    }
    gz::transport::waitForShutdown();
}
