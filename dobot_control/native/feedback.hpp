// Fixed-size, little-endian M1 Pro TCP feedback. No ROS or Python dependencies.
#pragma once

#include <poll.h>
#include <sys/socket.h>
#include <time.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>

namespace m1 {
using Packet = std::array<std::uint8_t, 1440>;
using Joints = std::array<double, 4>;
constexpr double kRad = 3.14159265358979323846 / 180.;
constexpr double kStale = .120;
constexpr double kFreezeLimit = .500;

inline double monotonic() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1.e-9;
}

// One deadline for the complete frame, including fragmented reads and EINTR.
inline double receive(int fd, Packet &packet) {
    const double deadline = monotonic() + .2;
    std::size_t used = 0;
    while (used < packet.size()) {
        const double left = deadline - monotonic();
        if (left <= 0) throw std::runtime_error("incomplete feedback");
        pollfd p{fd, POLLIN, 0};
        const int n = poll(&p, 1, static_cast<int>(std::ceil(left * 1000)));
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) throw std::system_error(errno, std::generic_category(), "poll");
        if (!n || monotonic() >= deadline) throw std::runtime_error("incomplete feedback");
        const auto got = recv(fd, packet.data() + used, packet.size() - used, MSG_DONTWAIT);
        if (got < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        if (got < 0) throw std::system_error(errno, std::generic_category(), "recv");
        if (!got) throw std::runtime_error("feedback closed");
        used += static_cast<std::size_t>(got);
    }
    return monotonic();
}

template <typename T>
inline T field(const Packet &p, std::size_t off) {
    T value;
    std::memcpy(&value, p.data() + off, sizeof(T));
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    auto b = reinterpret_cast<unsigned char *>(&value);
    std::reverse(b, b + sizeof(T));
#endif
    return value;
}

struct IdentityError : std::invalid_argument {
    using std::invalid_argument::invalid_argument;
};

struct Frame {
    std::int64_t stamp;
    int mode, type;
    Joints positions, velocities, efforts, target, xyzr, payload;
    double scaling;
    std::uint64_t inputs, outputs;
    int speed, acceleration, hand, linear_speed, linear_acceleration, user, tool, brake;
    bool enabled, queue, paused, drag, running, jog, alarm, zero_frames;
};

inline double number(const Packet &p, std::size_t off) {
    const double v = field<double>(p, off);
    if (!std::isfinite(v)) throw std::invalid_argument("non-finite feedback value");
    return v;
}

inline Joints quad(const Packet &p, std::size_t off) {
    return {number(p, off), number(p, off + 8), number(p, off + 16), number(p, off + 24)};
}

inline Joints si(Joints q) {
    for (int i = 0; i < 4; ++i) q[i] *= i == 2 ? .001 : kRad;
    return q;
}

inline Frame decode(const Packet &p) {
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
    if (field<std::uint16_t>(p, 0) != p.size() ||
        field<std::uint64_t>(p, 48) != 0x0123456789abcdefULL)
        throw std::invalid_argument("bad 1440-byte feedback header");
    if (p[1031] != 2 && p[1031] != 4)
        throw IdentityError("not M1 Pro: robot type " + std::to_string(p[1031]));
    auto mode = field<std::uint64_t>(p, 24);
    auto stamp = field<std::int64_t>(p, 32);
    if (mode < 1 || mode > 11 || stamp <= 0)
        throw std::invalid_argument("invalid M1 Pro mode or timestamp");
    for (const int i : {1014, 1015, 1026, 1027, 1028, 1029, 1030})
        if (p[i] > 1) throw std::invalid_argument("invalid M1 Pro flags");
    const auto user_offset = quad(p, 1200), tool_offset = quad(p, 1248);
    return {stamp,
            static_cast<int>(mode),
            p[1031],
            si(quad(p, 432)),
            si(quad(p, 480)),
            quad(p, 1120),
            si(quad(p, 192)),
            quad(p, 624),
            quad(p, 1168),
            number(p, 64),
            field<std::uint64_t>(p, 8),
            field<std::uint64_t>(p, 16),
            p[1016],
            p[1017],
            p[1008],
            p[1019],
            p[1021],
            p[1012],
            p[1013],
            p[1025],
            bool(p[1026]),
            bool(p[1014]),
            bool(p[1015]),
            bool(p[1027]),
            bool(p[1028]),
            bool(p[1030]),
            mode == 9 || p[1029],
            !p[1012] && !p[1013] && user_offset == Joints{} && tool_offset == Joints{}};
}

struct Stats {
    std::int64_t delta = 0;
    double arrival_ms = 0, backlog_ms = 0, frozen_ms = 0, max_frozen_ms = 0;
    std::uint64_t duplicates = 0, gaps = 0, resumes = 0, freeze_faults = 0;
};

struct Clock {
    Stats stats{};
    std::int64_t stamp = 0;
    double arrival = 0, origin = 0, last_new = 0;
    const char *issue = nullptr;
    std::int64_t issue_stamp = 0;
    Stats issue_stats{};

    bool accept(std::int64_t next, double now) {
        if (next <= 0 || !std::isfinite(now)) throw std::invalid_argument("invalid feedback time");
        const auto delta = stamp ? next - stamp : 0;
        const double elapsed = stamp ? now - arrival : 0;
        arrival = now;
        const double offset = now - next * .001;
        // Cap drift compensation at 100 ppm so it cannot mask a growing queue.
        origin = stamp ? std::min(offset, origin + elapsed * 1e-4) : offset;
        const double lag = offset - origin;
        stats.delta = delta;
        stats.arrival_ms = elapsed * 1000;
        stats.backlog_ms = lag * 1000;
        // Packet delivery and measurement progress are different clocks.
        // A missing packet stream must never qualify for the repeat allowance.
        const double duration = now - last_new;
        const bool resume = stats.frozen_ms > 0 && delta > 0 &&
                            std::abs(duration - delta * .001) < .04;
        if (elapsed >= kStale || elapsed < 0) {
            ++stats.gaps;
            remember("arrival_gap", next);
            throw std::invalid_argument("arrival_gap");
        }
        if (stamp && delta == 0) {
            ++stats.duplicates;
            freeze(duration, stamp);
            return false;  // Never advance the measurement time on a repeat.
        }
        const char *error = nullptr;
        if (delta < 0)
            error = "source_timestamp_reversed";
        else if (delta > 120 && !resume)
            error = "source_timestamp_gap";
        else if (lag >= kStale)
            error = "network_backlog";
        if (error) {
            ++stats.gaps;
            remember(error, next);
            throw std::invalid_argument(error);
        }
        if (resume) {
            // Include the final interval, even when no duplicate landed on the
            // threshold. A long freeze faults the measurement, not the socket.
            freeze(duration, stamp);
            ++stats.resumes;
        }
        stats.frozen_ms = 0;
        stamp = next;
        last_new = now;
        return true;
    }

    void freeze(double seconds, std::int64_t source) {
        const bool already_faulted = stats.frozen_ms > kFreezeLimit * 1000;
        stats.frozen_ms = seconds * 1000;
        stats.max_frozen_ms = std::max(stats.max_frozen_ms, stats.frozen_ms);
        if (seconds > kFreezeLimit) {
            if (!already_faulted) ++stats.freeze_faults;
            remember("source_timestamp_frozen", source);
        }
    }

    void remember(const char *reason, std::int64_t source) {
        issue = reason;
        issue_stamp = source;
        issue_stats = stats;
    }
};
}  // namespace m1
