#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "receiver.hpp"
#include "speeds.hpp"

namespace py = pybind11;
using namespace pybind11::literals;
using namespace m1;

static py::dict timing(const Stats &s) {
    auto rounded = [](double x) { return std::round(x * 1000.) / 1000.; };
    return py::dict("device_delta_ms"_a = s.delta, "arrival_delta_ms"_a = rounded(s.arrival_ms),
                    "backlog_ms"_a = rounded(s.backlog_ms), "duplicates"_a = s.duplicates,
                    "source_gap_count"_a = s.gaps, "freeze_ms"_a = rounded(s.frozen_ms),
                    "max_freeze_ms"_a = rounded(s.max_frozen_ms),
                    "freeze_resumes"_a = s.resumes, "freeze_faults"_a = s.freeze_faults,
                    "freeze_over_500ms"_a = s.freeze_faults > 0);
}

static py::dict state(const Frame &s) {
    static constexpr const char *modes[] = {"unknown",   "initializing", "brake_open", "power_off",
                                            "disabled",  "idle",         "drag",       "running",
                                            "recording", "error",        "paused",     "jog"};
    py::list errors;
    if (s.alarm) errors.append("controller alarm");
    if (!s.zero_frames) errors.append("only zero User/Tool frames supported");
    py::object tcp = py::none();
    if (s.zero_frames) {
        double half = s.xyzr[3] * kRad * .5;
        tcp = py::dict("position"_a = std::array<double, 3>{s.xyzr[0] / 1000, s.xyzr[1] / 1000,
                                                            s.xyzr[2] / 1000},
                       "orientation"_a = Joints{0, 0, std::sin(half), std::cos(half)});
    }
    return py::dict(
        "robot_type"_a = s.type, "timestamp_ms"_a = s.stamp, "robot_mode"_a = s.mode,
        "mode"_a = modes[s.mode], "enabled"_a = s.enabled, "positions"_a = s.positions,
        "velocities"_a = s.velocities, "efforts"_a = s.efforts, "target_positions"_a = s.target,
        "tcp_pose"_a = tcp, "native_xyzr"_a = s.xyzr, "speed_scaling"_a = s.scaling,
        "joint_speed_ratio"_a = s.speed, "joint_acceleration_ratio"_a = s.acceleration,
        "hand_type"_a = s.hand, "linear_speed_ratio"_a = s.linear_speed,
        "linear_acceleration_ratio"_a = s.linear_acceleration,
        "payload_kg"_a = s.payload[0],
        "payload_center_mm"_a = std::array<double, 3>{s.payload[1], s.payload[2], s.payload[3]},
        "user"_a = s.user, "tool"_a = s.tool, "queue_running"_a = s.queue, "paused"_a = s.paused,
        "drag"_a = s.drag, "running"_a = s.running, "jog"_a = s.jog, "brake"_a = s.brake,
        "digital_inputs"_a = s.inputs, "digital_outputs"_a = s.outputs, "errors"_a = errors);
}

PYBIND11_MODULE(_native, m) {
    m.doc() = "M1 Pro native 30004 receiver, clock and motion telemetry";
    m.attr("STALE") = kStale;
    m.attr("FREEZE_LIMIT") = kFreezeLimit;
    py::register_exception<IdentityError>(m, "IdentityError", PyExc_ValueError);
    py::class_<Clock>(m, "FeedbackClock")
        .def(py::init<>())
        .def("accept", [](Clock &clock, std::int64_t stamp, double now) {
            auto faults = clock.stats.freeze_faults;
            bool advanced = clock.accept(stamp, now);
            if (clock.stats.freeze_faults != faults)
                throw std::invalid_argument("source_timestamp_frozen over 500 ms");
            return advanced;
        }, "stamp"_a, "now"_a)
        .def_readonly("arrival", &Clock::arrival)
        .def_property_readonly("stats", [](const Clock &c) { return timing(c.stats); })
        .def_property_readonly("issue", [](const Clock &c) -> py::object {
            if (!c.issue) return py::none();
            auto result = timing(c.issue_stats);
            result["reason"] = c.issue;
            result["source_ms"] = c.issue_stamp;
            return result;
        });
    m.def("decode", [](py::bytes raw) {
        Packet p;
        if (PyBytes_GET_SIZE(raw.ptr()) != static_cast<Py_ssize_t>(p.size()))
            throw std::invalid_argument("bad 1440-byte feedback header");
        std::memcpy(p.data(), PyBytes_AS_STRING(raw.ptr()), p.size());
        return state(decode(p));
    });
    py::class_<Receiver>(m, "Receiver")
        .def(py::init<int, bool>(), "fd"_a, "read_only"_a = false)
        .def("next",
             [](Receiver &rx) {
                 Sample sample;
                 try {
                     py::gil_scoped_release release;
                     sample = rx.next();
                 } catch (const std::runtime_error &e) {
                     PyErr_SetString(PyExc_OSError, e.what());
                     throw py::error_already_set();
                 }
                 return py::make_tuple(state(sample.frame), sample.received, sample.clock,
                                       sample.advanced);
             })
        .def_property_readonly("healthy", &Receiver::healthy)
        .def_property_readonly("error_clock", &Receiver::error_clock)
        .def("start_meter", &Receiver::start_meter)
        .def("finish_meter", &Receiver::finish_meter)
        .def("close", &Receiver::close, py::call_guard<py::gil_scoped_release>());
    py::class_<SpeedWindow>(m, "SpeedWindow")
        .def(py::init<std::int64_t, Joints, int, int>())
        .def_readwrite("linear", &SpeedWindow::linear)
        .def("observe", &SpeedWindow::observe)
        .def("snapshot", [](const SpeedWindow &s, int repeats) {
            return py::dict(
                "source"_a = "30004", "samples"_a = s.count, "elapsed_ms"_a = s.last - s.start,
                "max_gap_ms"_a = s.max_gap, "repeated"_a = repeats, "peak_si"_a = s.peak,
                "robust_peak_si"_a = (s.count >= 6 ? py::cast(s.filtered) : py::none()),
                "speed_j"_a = s.speed, "acc_j"_a = s.acceleration, "override_seen"_a = s.seen);
        });
}
