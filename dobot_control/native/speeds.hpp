#pragma once
#include "feedback.hpp"

namespace m1 {
// Same 3-point median and 4-interval secant as the independent offline report.
struct SpeedWindow {
    struct Point {
        std::int64_t stamp;
        Joints q;
    };
    std::array<Point, 7> points{};
    std::uint64_t count = 0;
    std::int64_t start, last, max_gap = 0;
    Joints peak{}, filtered{};
    bool seen = false, linear = false;
    int speed, acceleration;

    SpeedWindow(std::int64_t stamp, Joints q, int v, int a)
        : start(stamp), last(stamp), speed(v), acceleration(a) {
        points[0] = {stamp, q};
    }

    const Point &at(unsigned i) const {
        return points[(count + 1 + i) % points.size()];
    }

    double median(unsigned j, unsigned i) const {
        double a = at(j).q[i], b = at(j + 1).q[i], c = at(j + 2).q[i];
        return std::clamp(c, std::min(a, b), std::max(a, b));
    }

    bool observe(std::int64_t stamp, Joints q, Joints dq, int v, int a) {
        if (stamp <= last) return false;
        max_gap = std::max(max_gap, stamp - last);
        last = stamp;
        ++count;
        points[count % points.size()] = {stamp, q};
        seen = seen || (v == speed && a == acceleration);
        for (unsigned i = 0; i < 4; ++i) {
            peak[i] = std::max(peak[i], std::abs(dq[i]));
            if (count >= 6) {
                double dt = (at(5).stamp - at(1).stamp) * .001;
                filtered[i] = std::max(filtered[i], std::abs(median(4, i) - median(0, i)) / dt);
            }
        }
        return true;
    }
};
}  // namespace m1
