// Read-only comparison probe. No Python, no ROS, no command sockets.
#include <arpa/inet.h>
#include <unistd.h>

#include <cstdlib>
#include <iomanip>
#include <iostream>

#include "feedback.hpp"

int main(int argc, char **argv) try {
    if (argc != 3) throw std::invalid_argument("usage: m1_observe IPV4 SECONDS");
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(30004);
    if (inet_pton(AF_INET, argv[1], &addr.sin_addr) != 1)
        throw std::invalid_argument("expected IPv4 address");
    char *end = nullptr;
    const long duration = strtol(argv[2], &end, 10);
    if (*end || duration < 1 || duration > 3600)
        throw std::invalid_argument("duration must be 1..3600 seconds");
    int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd < 0) throw std::system_error(errno, std::generic_category(), "socket");
    timeval timeout{2, 0};
    if (setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
        connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
        throw std::system_error(errno, std::generic_category(), "connect");
    m1::Packet packet{}, previous{};
    m1::Clock clock;
    const double begin = m1::monotonic();
    double next_flush = begin + 1;
    int count = 0, repeats = 0, type = 0;
    bool recovered = false;
    std::cout << "host_s,source_ms,mode,source_dt_ms,arrival_ms,identical,repeat_ms,j4_rad,issue\n"
              << std::fixed << std::setprecision(9);
    while (m1::monotonic() - begin < duration) {
        double now = m1::receive(fd, packet);
        auto s = m1::decode(packet);
        if ((type && type != s.type) || s.mode != 4 || s.enabled || s.alarm || s.drag || s.jog)
            throw std::runtime_error("disabled idle observation ended");
        type = s.type;
        const bool same = count && previous == packet;
        ++count;
        const char *event = "";
        bool invalid = false, advanced = false;
        try {
            advanced = clock.accept(s.stamp, now);
        } catch (const std::invalid_argument &) {
            invalid = true;
        }
        if (clock.issue) event = clock.issue;
        std::cout << now << ',' << s.stamp << ',' << s.mode << ',' << clock.stats.delta << ','
                  << clock.stats.arrival_ms << ',' << same << ',' << clock.stats.frozen_ms << ','
                  << s.positions[3] << ',' << event << '\n';
        if (now >= next_flush || !advanced) {
            std::cout.flush();
            next_flush = now + 1;
        }
        if (invalid) {
            // Record the first post-freeze discontinuity, then end the observation.
            std::cerr << event << " delta_ms=" << clock.stats.delta << '\n';
            break;
        }
        if (!advanced) {
            if (!same) throw std::runtime_error("packet changed without advancing time");
            ++repeats;
        } else if (repeats) {
            recovered = true;
            break;
        }
        previous = packet;
    }
    close(fd);
    std::cerr << "frames=" << count << " repeats=" << repeats
              << " elapsed=" << m1::monotonic() - begin << " advanced_after_repeat=" << recovered
              << '\n';
    return (clock.stats.gaps || clock.stats.freeze_faults) ? 2 : 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
