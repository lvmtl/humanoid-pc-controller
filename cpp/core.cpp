#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <thread>
#include <exception>
#include <stdexcept>
#include <vector>

using Vec = std::vector<double>;

struct Joint {
    double lower, upper, kp, kd, max_torque, max_speed;
    Joint(double lo, double hi, double p, double d, double torque, double speed)
        : lower(lo), upper(hi), kp(p), kd(d), max_torque(torque), max_speed(speed) {
        for (double x : {lo, hi, p, d, torque, speed})
            if (!std::isfinite(x)) throw std::invalid_argument("non-finite joint parameter");
        if (lo >= hi || p <= 0 || d < 0 || torque <= 0 || speed <= 0)
            throw std::invalid_argument("invalid joint range, gain or limit");
    }
};

class Controller {
    std::vector<Joint> joints;
public:
    explicit Controller(std::vector<Joint> specs) : joints(std::move(specs)) {
        if (joints.empty()) throw std::invalid_argument("no joints");
    }

    Vec compute(const Vec& q, const Vec& dq, const Vec& target, const Vec& bias) const {
        const auto n = joints.size();
        if (q.size() != n || dq.size() != n || target.size() != n || bias.size() != n)
            throw std::invalid_argument("joint vector length mismatch");
        Vec result(n);
        for (size_t i = 0; i < n; ++i) {
            const auto& j = joints[i];
            if (!std::isfinite(target[i]) || target[i] < j.lower || target[i] > j.upper)
                throw std::invalid_argument("target outside limits at index " + std::to_string(i));
            // Allow small excursions at MuJoCo's compliant joint stops.
            if (!std::isfinite(q[i]) || !std::isfinite(dq[i]) || !std::isfinite(bias[i]) ||
                q[i] < j.lower - 0.02 || q[i] > j.upper + 0.02 || std::abs(dq[i]) > j.max_speed)
                throw std::runtime_error("state fault at index " + std::to_string(i));
            const double tau = j.kp * (target[i] - q[i]) - j.kd * dq[i] + bias[i];
            if (!std::isfinite(tau)) throw std::runtime_error("non-finite torque");
            result[i] = std::clamp(tau, -j.max_torque, j.max_torque);
        }
        return result;
    }
};

// Optional wall-clock pacing for simulation. Each callback holds the GIL.
// Deadlines use a monotonic clock. Rebase after overruns to avoid catch-up bursts.
static pybind11::dict periodic(int hz, int steps, pybind11::function tick) {
    namespace py = pybind11;
    using Clock = std::chrono::steady_clock;
    if (hz < 1 || hz > 10000 || steps < 1)
        throw std::invalid_argument("invalid periodic run");
    const auto period = std::chrono::nanoseconds(1000000000 / hz);
    int misses = 0;
    double max_us = 0;
    std::exception_ptr error;
    const auto start = Clock::now();
    {
        py::gil_scoped_release release;
        std::thread worker([&] {
            try {
                auto next = Clock::now();
                for (int i = 0; i < steps; ++i) {
                    std::this_thread::sleep_until(next);
                    const auto begin = Clock::now();
                    {
                        py::gil_scoped_acquire acquire;
                        tick(i);
                    }
                    const auto end = Clock::now();
                    max_us = std::max(max_us, std::chrono::duration<double, std::micro>(end - begin).count());
                    next += period;
                    if (end > next) {
                        ++misses;
                        next = end + period;
                    }
                }
            } catch (...) {
                error = std::current_exception();
            }
        });
        worker.join();
    }
    if (error) std::rethrow_exception(error);
    py::dict result;
    result["steps"] = steps;
    result["deadline_misses"] = misses;
    result["max_callback_us"] = max_us;
    result["elapsed_s"] = std::chrono::duration<double>(Clock::now() - start).count();
    return result;
}

PYBIND11_MODULE(_core, m) {
    m.def("periodic", &periodic);
    namespace py = pybind11;
    py::class_<Joint>(m, "Joint")
        .def(py::init<double, double, double, double, double, double>());
    py::class_<Controller>(m, "Controller")
        .def(py::init<std::vector<Joint>>())
        .def("compute", &Controller::compute);
}
