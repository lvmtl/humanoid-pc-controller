// Direct MuJoCo walking. Keep operation order identical to portable_walk.py.
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <mujoco/mujoco.h>
#include <dlfcn.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <vector>

namespace py = pybind11;
using Array = py::array_t<double, py::array::c_style>;
using Vec = std::vector<double>;

// Resolve the library already loaded by Python, never a system-wide copy.
struct Engine {
    std::unique_ptr<void, decltype(&dlclose)> handle;
    template <class T> T symbol(const char *name) {
        auto fn = reinterpret_cast<T>(dlsym(handle.get(), name));
        if (!fn)
            throw std::runtime_error(name);
        return fn;
    }
#define BIND(name) decltype(&name) name##_fn = symbol<decltype(&name)>(#name)
    BIND(mj_version);
    BIND(mj_step);
    BIND(mj_forward);
    BIND(mj_jac);
    BIND(mj_contactForce);
    BIND(mj_kinematics);
    BIND(mj_comPos);
    BIND(mj_jacBody);
    BIND(mj_jacSubtreeCom);
    BIND(mju_subQuat);
    BIND(mj_integratePos);
#undef BIND
    static void *open(const std::string &path) {
        auto h = dlopen(path.c_str(), RTLD_NOW | RTLD_NOLOAD);
        if (!h)
            throw std::runtime_error("MuJoCo library is not loaded");
        return h;
    }
    explicit Engine(const std::string &path) : handle(open(path), dlclose) {
        if (mj_version_fn() != mjVERSION_HEADER)
            throw std::runtime_error("MuJoCo header/runtime mismatch");
    }
};

template <typename T> T *address(py::object obj, const char *name) {
    auto cls = py::module_::import("mujoco").attr(name);
    if (!py::type::of(obj).is(cls))
        throw py::type_error(name);
    return reinterpret_cast<T *>(obj.attr("_address").cast<uintptr_t>());
}

double smooth(double t) {
    const double u = std::clamp(t, 0., 1.);
    return std::pow(u, 3.) * (10 + u * (-15 + 6 * u));
}

struct Plan {
    double shift = 0;
    double advance[2] = {}, lift[2] = {};
};

Plan plan(int tick, double height, int steps, const std::vector<std::array<double, 2>> &offsets) {
    double t = tick * .002;
    int active = std::clamp(int(std::floor((t - 1) / 4.5)), 0, steps);
    int start = std::max(0, active - 1);
    Plan p;
    std::copy_n(offsets[start].data(), 2, p.advance);
    for (int k = start; k < std::min(steps, active + 1); ++k) {
        double a = t - 1 - k * 4.5;
        int j = k % 2;
        p.shift += (j ? -1 : 1) * (smooth(a / 3.1) - smooth((a - 4.5) / 3.1));
        p.lift[j] += .035 * height * (smooth((a - 3.1) / .7) - smooth((a - 3.8) / .7));
        p.advance[j] +=
            .028 * height * ((k == 0 || k == steps - 1) ? 1 : 2) * smooth((a - 3.2) / 1.2);
    }
    return p;
}

void run(const std::string &path, py::object walker, Array rows, Array torque, py::function solve,
         py::function flush) {
    Engine api(path);
    auto robot = walker.attr("robot");
    auto model = robot.attr("model"), live = robot.attr("data"), ik = walker.attr("ik");
    if (!live.attr("model").is(model) || !ik.attr("model").is(model))
        throw py::value_error("Mismatched simulation data");
    auto m = address<mjModel>(model, "MjModel");
    auto d = address<mjData>(live, "MjData");
    auto q = address<mjData>(ik, "MjData");
    int nv = m->nv, n = m->nu, steps = walker.attr("steps").cast<int>();
    auto feet = robot.attr("foot_ids").cast<std::array<int, 2>>();
    int floor = robot.attr("floor").cast<int>();
    auto limits = robot.attr("limits").cast<Vec>();
    auto bounds = robot.attr("bounds").cast<std::vector<std::array<double, 2>>>();
    auto locked = walker.attr("locked").cast<std::vector<int>>();
    auto positions = walker.attr("feet").cast<std::array<std::array<double, 3>, 2>>();
    auto rotations = walker.attr("orientation").cast<std::array<std::array<double, 4>, 2>>();
    auto com = walker.attr("com").cast<std::array<double, 3>>();
    double height = walker.attr("height").cast<double>(),
           weight = walker.attr("weight").cast<double>();
    double kp = walker.attr("kp").cast<double>(), kd = walker.attr("kd").cast<double>();
    double crouch = walker.attr("crouch").cast<double>();
    if (steps < 2 || steps > 100 || n <= 0 || nv != n + 6 || m->nq != n + 7 ||
        limits.size() != size_t(n) || bounds.size() != size_t(n) || rows.ndim() != 2 ||
        rows.shape(0) != 3500 + 2250 * steps || rows.shape(1) != 12 || torque.ndim() != 2 ||
        torque.shape(0) != rows.shape(0) || torque.shape(1) != n)
        throw py::value_error("Unsupported walking layout");
    for (int i : feet)
        if (i < 1 || i >= m->nbody)
            throw py::value_error("Invalid foot");
    for (int i : locked)
        if (i < 0 || i >= nv)
            throw py::value_error("Invalid DOF");
    auto out = rows.mutable_unchecked<2>();
    auto commands = torque.mutable_unchecked<2>();
    Array matrix({15, nv}), residual(15);
    double *A = matrix.mutable_data(), *e = residual.mutable_data();
    std::fill_n(A, 15 * nv, 0.);
    A[14 * nv + 2] = 1;
    Vec jac(3 * nv), force(nv), target(n);
    std::vector<std::array<double, 2>> offsets(steps + 1);
    for (int k = 0; k < steps; ++k) {
        offsets[k + 1] = offsets[k];
        offsets[k + 1][k % 2] += .028 * height * ((k == 0 || k == steps - 1) ? 1 : 2);
    }
    double error = 0;
    int start = 0;
    for (int tick = 0; tick < rows.shape(0); ++tick) {
        auto p = plan(tick, height, steps, offsets);
        // Refresh IK at 100 Hz. The 500 Hz feedback and simulation loop
        // below still executes on every tick.
        if (tick % 5 == 0) {
            double lateral = (positions[1][1] - com[1]) * p.shift;
            error = d->subtree_com[4] - (d->xpos[3 * feet[0] + 1] + d->xpos[3 * feet[1] + 1]) * .5 -
                    com[1] + (positions[0][1] + positions[1][1]) * .5 - lateral;
            lateral -= std::clamp(.65 * error, -.035 * height, .035 * height);
            for (int iter = 0; iter < 12; ++iter) {
                api.mj_kinematics_fn(m, q);
                api.mj_comPos_fn(m, q);
                for (int j = 0; j < 2; ++j) {
                    int b = feet[j], s = 6 * j;
                    api.mj_jacBody_fn(m, q, A + s * nv, A + (s + 3) * nv, b);
                    e[s] = positions[j][0] + p.advance[j] - q->xpos[3 * b];
                    e[s + 1] = positions[j][1] - q->xpos[3 * b + 1];
                    e[s + 2] = positions[j][2] + p.lift[j] - q->xpos[3 * b + 2];
                    api.mju_subQuat_fn(e + s + 3, rotations[j].data(), q->xquat + 4 * b);
                }
                api.mj_jacSubtreeCom_fn(m, q, jac.data(), 1);
                std::copy_n(jac.data(), 2 * nv, A + 12 * nv);
                e[12] = com[0] + (p.advance[0] + p.advance[1]) * .5 - q->subtree_com[3];
                e[13] = com[1] + lateral - q->subtree_com[4];
                e[14] = height * (1 - crouch * smooth(tick * .002)) - q->qpos[2];
                for (int i : locked)
                    for (int j = 0; j < 15; ++j)
                        A[j * nv + i] = 0;
                auto result = solve(matrix, residual);
                if (result.is_none())
                    break;
                auto update = result.cast<Array>();
                if (update.size() != nv)
                    throw py::value_error("Invalid IK update");
                api.mj_integratePos_fn(m, q->qpos, update.data(), 1.);
                for (int i = 0; i < n; ++i)
                    q->qpos[i + 7] = std::clamp(q->qpos[i + 7], bounds[i][0], bounds[i][1]);
            }
            std::copy_n(q->qpos + 7, n, target.data());
        }
        double x = d->subtree_com[3] + .05 * d->qvel[0] + .18 * d->xmat[11] + .05 * d->qvel[4];
        double y = std::clamp(1.5 * error + .3 * d->qvel[1], -.023 * height, .023 * height);
        for (int i = 0; i < nv; ++i)
            force[i] = d->qfrc_bias[i] - d->qfrc_passive[i];
        for (int j = 0; j < 2; ++j) {
            double point[] = {x, d->xpos[3 * feet[j] + 1] + y, 0};
            api.mj_jac_fn(m, d, jac.data(), nullptr, point, feet[j]);
            double share = (1 + (j ? p.shift : -p.shift)) * .5;
            for (int i = 6; i < nv; ++i)
                force[i] -= jac[2 * nv + i] * weight * share;
        }
        for (int i = 0; i < n; ++i) {
            double raw = force[i + 6] +
                         limits[i] * (kp * (target[i] - d->qpos[i + 7]) - kd * d->qvel[i + 6]);
            commands(tick, i) = d->ctrl[i] = std::clamp(raw, -limits[i], limits[i]);
        }
        api.mj_step_fn(m, d);
        api.mj_forward_fn(m, d);
        for (auto &warning : d->warning)
            if (warning.number)
                throw std::runtime_error("simulation fault");
        for (int i = 0; i < m->nq; ++i)
            if (!std::isfinite(d->qpos[i]))
                throw std::runtime_error("simulation fault");
        out(tick, 0) = d->time;
        out(tick, 1) = d->qpos[0];
        out(tick, 2) = d->qpos[1];
        for (int j = 0; j < 2; ++j) {
            out(tick, 3 + j) = d->xpos[3 * feet[j]];
            out(tick, 5 + j) = d->xpos[3 * feet[j] + 2];
        }
        out(tick, 7) = out(tick, 8) = out(tick, 11) = 0;
        for (int i = 0; i < d->ncon; ++i) {
            auto g = d->contact[i].geom;
            if (g[0] != floor && g[1] != floor)
                continue;
            int b = m->geom_bodyid[g[g[0] == floor ? 1 : 0]];
            if (b == feet[0] || b == feet[1]) {
                double wrench[6];
                api.mj_contactForce_fn(m, d, i, wrench);
                out(tick, b == feet[0] ? 7 : 8) += wrench[0];
            } else
                out(tick, 11) = 1;
        }
        auto v = d->qvel;
        out(tick, 9) = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        out(tick, 10) = std::clamp(d->xmat[17], -1., 1.);
        // Near the tilt stop, let the Python scorer check every sample.
        // 0.966 is just above cos(15 degrees), so no possible stop is batched.
        if (tick - start >= 1023 || tick + 1 == rows.shape(0) || out(tick, 10) < .966) {
            if (flush(start, tick + 1).cast<bool>())
                break;
            start = tick + 1;
        }
    }
}
// Match CPython float repr, including signed zero and exponent formatting.
// Avoid allocating a Python float and list slot for every exported sample.
std::string csv_block(Array block) {
    if (block.ndim() != 2 || block.shape(1) != 12)
        throw py::value_error("Invalid trace");
    auto data = block.unchecked<2>();
    std::string csv;
    csv.reserve(block.shape(0) * 220);
    for (py::ssize_t i = 0; i < block.shape(0); ++i) {
        for (int j = 0; j < 11; ++j) {
            auto value = PyOS_double_to_string(data(i, j), 'r', 0, Py_DTSF_ADD_DOT_0, nullptr);
            if (!value)
                throw py::error_already_set();
            csv.append(value);
            PyMem_Free(value);
            csv.push_back(',');
        }
        csv.append(data(i, 11) ? "1\r\n" : "0\r\n");
    }
    return csv;
}

PYBIND11_MODULE(_fast, module) {
    module.def("csv_block", &csv_block);
    module.def("run", &run);
}
