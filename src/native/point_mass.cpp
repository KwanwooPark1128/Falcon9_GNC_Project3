#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace py = pybind11;

namespace {
using State = std::array<double, 7>;
using Force = std::array<double, 3>;
using Row = std::array<double, 11>;

struct Model {
    double area, cd, isp, exit_area, g0, p0, t0, gas, lapse, geo_radius, mu, radius;

    explicit Model(const py::dict& p)
        : area(p["reference_area_m2"].cast<double>()),
          cd(p["drag_coefficient"].cast<double>()),
          isp(p["vacuum_specific_impulse_s"].cast<double>()),
          exit_area(p["nozzle_exit_area_m2"].cast<double>()),
          g0(p["standard_gravity_mps2"].cast<double>()),
          p0(p["sea_level_pressure_pa"].cast<double>()),
          t0(p["sea_level_temperature_k"].cast<double>()),
          gas(p["gas_constant_jpkgk"].cast<double>()),
          lapse(p["temperature_lapse_kpm"].cast<double>()),
          geo_radius(p["geopotential_radius_m"].cast<double>()),
          mu(p["gravity_mu_m3ps2"].cast<double>()),
          radius(p["gravity_radius_m"].cast<double>()) {}
};

State rates(const State& x, const Force& force, const Model& m) {
    const double altitude = x[2], mass = x[6];
    if (altitude < -1000 || altitude > 11000 || mass <= 0)
        throw py::value_error("Point-mass trial outside atmosphere or positive-mass domain");
    const double height = m.geo_radius * altitude / (m.geo_radius + altitude);
    const double temperature = m.t0 - m.lapse * height;
    const double pressure = m.p0 * std::pow(temperature / m.t0, m.g0 / (m.gas * m.lapse));
    const double density = pressure / (m.gas * temperature);
    const double speed = std::sqrt(x[3]*x[3] + x[4]*x[4] + x[5]*x[5]);
    const double drag = 0.5 * density * m.cd * m.area * speed;
    const double thrust = std::sqrt(force[0]*force[0] + force[1]*force[1] + force[2]*force[2]);
    const double gravity = m.mu / ((m.radius + altitude) * (m.radius + altitude));
    return {x[3], x[4], x[5], (force[0]-drag*x[3])/mass, (force[1]-drag*x[4])/mass,
            (force[2]-drag*x[5])/mass-gravity,
            thrust == 0 ? 0 : -(thrust + pressure*m.exit_area)/(m.isp*m.g0)};
}

State shifted(const State& x, const State& rate, double step) {
    State result{};
    for (std::size_t j=0; j<7; ++j) result[j] = x[j] + step*rate[j];
    return result;
}

void advance(State& x, const Force& force, double step, const Model& model) {
    const State a = rates(x, force, model);
    const State b = rates(shifted(x,a,step/2), force, model);
    const State c = rates(shifted(x,b,step/2), force, model);
    const State d = rates(shifted(x,c,step), force, model);
    for (std::size_t j=0; j<7; ++j) x[j] += step*(a[j]+2*b[j]+2*c[j]+d[j])/6;
}

void append(std::vector<Row>& rows, double time, const State& x, const Force& force) {
    Row row{};
    row[0] = time;
    std::copy(x.begin(), x.end(), row.begin()+1);
    std::copy(force.begin(), force.end(), row.begin()+8);
    rows.push_back(row);
}

py::array_t<double> rollout(const py::dict& parameters, State state,
                           const std::vector<double>& times,
                           const std::vector<Force>& forces, double step) {
    if (forces.empty() || times.size() != forces.size()+1 || !std::isfinite(step) || step <= 0)
        throw py::value_error("Invalid held-force rollout dimensions or step");
    for (double value : state)
        if (!std::isfinite(value)) throw py::value_error("Nonfinite initial state");
    const Model model(parameters);
    std::vector<Row> rows;
    for (std::size_t k=0; k<forces.size(); ++k) {
        if (!std::isfinite(times[k]) || !std::isfinite(times[k+1]) || times[k+1] <= times[k])
            throw py::value_error("Rollout times must be finite and increasing");
        for (double value : forces[k])
            if (!std::isfinite(value)) throw py::value_error("Nonfinite force");
        double time = times[k];
        while (time < times[k+1]-1e-10) {
            append(rows, time, state, forces[k]);
            const double dt = std::min(step, times[k+1]-time);
            advance(state, forces[k], dt, model);
            time += dt;
        }
    }
    append(rows, times.back(), state, forces.back());
    py::array_t<double> output({static_cast<py::ssize_t>(rows.size()), py::ssize_t{11}});
    double* data = output.mutable_data();
    for (const Row& row : rows) {
        std::copy(row.begin(), row.end(), data);
        data += 11;
    }
    return output;
}
}  // namespace

void bind_native_point_mass(py::module_& module) {
    module.def("rollout_point_mass", &rollout, py::arg("model"), py::arg("state"),
               py::arg("times"), py::arg("forces"), py::arg("step"));
}
