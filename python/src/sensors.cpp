// bitsim.sensors: simulated sensors: a magnetometer, a GPS receiver and a battery monitor
#include "common.h"

#include "bitsim/sensors/backends/sim_battery_monitor_backend.h"
#include "bitsim/sensors/backends/sim_gps_backend.h"
#include "bitsim/sensors/backends/sim_magnetometer_backend.h"
#include "bitsim/sensors/battery_monitor_sensor.h"
#include "bitsim/sensors/gps_sensor.h"
#include "bitsim/sensors/magnetometer_sensor.h"

#include <pybind11/eigen.h>
#include <pybind11/functional.h>

#include <memory>

namespace bitsim::python
{

void bind_sensors(py::module_ m)
{
    using namespace bitsim::sensors;
    using backends::MagnetometerBackendBase;
    using backends::SIM_MagnetometerBackend;

    py::class_<MagnetometerBackendBase, std::shared_ptr<MagnetometerBackendBase>>(
        m, "MagnetometerBackendBase")
        .def("read_values", &MagnetometerBackendBase::read_values, "The field [uT]")
        .def_property("sampling_period", &MagnetometerBackendBase::sampling_period,
                      &MagnetometerBackendBase::set_sampling_period)
        .def_property_readonly("sensor_units", &MagnetometerBackendBase::sensor_units);

    py::class_<SIM_MagnetometerBackend, MagnetometerBackendBase,
               std::shared_ptr<SIM_MagnetometerBackend>>
        sim(m, "SIM_MagnetometerBackend",
            "A simulated three axis magnetometer: the Earth's field in the body, distorted by soft "
            "and hard iron and a disturbance, with noise and a resolution");
    py::class_<SIM_MagnetometerBackend::Errors>(sim, "Errors")
        .def(py::init<>())
        .def_readwrite("soft_iron", &SIM_MagnetometerBackend::Errors::soft_iron, "S, 3 x 3")
        .def_readwrite("hard_iron", &SIM_MagnetometerBackend::Errors::hard_iron, "h [uT]")
        .def_readwrite("noise", &SIM_MagnetometerBackend::Errors::noise, "[uT]")
        .def_readwrite("resolution", &SIM_MagnetometerBackend::Errors::resolution, "[uT]")
        .def_readwrite("seed", &SIM_MagnetometerBackend::Errors::seed);
    sim.def(py::init<const SIM_MagnetometerBackend::Vector &>(),
            py::arg("earth_field") = SIM_MagnetometerBackend::Vector{20.0, 0.0, -45.0},
            "The Earth's field in the world [uT]: by default 20 north along x and 45 down")
        .def_property("earth_field", &SIM_MagnetometerBackend::earth_field,
                      &SIM_MagnetometerBackend::set_earth_field)
        .def_property("orientation", &SIM_MagnetometerBackend::orientation,
                      &SIM_MagnetometerBackend::set_orientation,
                      "The rotation from the body to the world, 3 x 3")
        .def("set_orientation_source", &SIM_MagnetometerBackend::set_orientation_source,
             py::arg("source"), "A function of no arguments that gives the orientation each read")
        .def_property("disturbance", &SIM_MagnetometerBackend::disturbance,
                      &SIM_MagnetometerBackend::set_disturbance,
                      "A field added along the body's axes [uT]")
        .def_property("errors", &SIM_MagnetometerBackend::errors,
                      &SIM_MagnetometerBackend::set_errors)
        .def("true_field", &SIM_MagnetometerBackend::true_field,
             "The Earth's field along the body's axes, without error [uT]");

    py::class_<MagnetometerSensor, std::shared_ptr<MagnetometerSensor>>(
        m, "MagnetometerSensor", "A three axis magnetometer, with a backend")
        .def(py::init<std::shared_ptr<MagnetometerBackendBase>, const std::string &>(),
             py::arg("backend"), py::arg("name") = "magnetometer")
        .def("init", &MagnetometerSensor::init)
        .def("read_values", &MagnetometerSensor::read_values)
        .def_property_readonly("field", &MagnetometerSensor::field, "At the last read [uT]")
        .def_property_readonly("name", &MagnetometerSensor::sensor_name)
        .def_property_readonly("sensor_units", &MagnetometerSensor::sensor_units);

    using backends::GPSBackendBase;
    using backends::SIM_GPSBackend;
    py::class_<GPSFix>(m, "GPSFix", "A fix of a GPS receiver")
        .def(py::init<>())
        .def_readwrite("valid", &GPSFix::valid)
        .def_readwrite("time", &GPSFix::time, "When it was measured [s]")
        .def_readwrite("position", &GPSFix::position, "A bitsim.geometry.Geodetic")
        .def_readwrite("velocity", &GPSFix::velocity, "East, north and up [m/s]")
        .def("values", &GPSFix::values)
        .def_static("from_values", &GPSFix::from_values, py::arg("values"), py::arg("time") = 0.0);

    py::class_<GPSBackendBase, std::shared_ptr<GPSBackendBase>>(m, "GPSBackendBase")
        .def("read_values", &GPSBackendBase::read_values)
        .def_property_readonly("fix", &GPSBackendBase::fix)
        .def_property("sampling_period", &GPSBackendBase::sampling_period,
                      &GPSBackendBase::set_sampling_period)
        .def_property_readonly("sensor_units", &GPSBackendBase::sensor_units);

    py::class_<SIM_GPSBackend, GPSBackendBase, std::shared_ptr<SIM_GPSBackend>> gps(
        m, "SIM_GPSBackend",
        "A simulated GPS receiver: fixes at its update rate, late by its latency, off by a slow "
        "drift and noise. Give it the truth every step with update()");
    py::class_<SIM_GPSBackend::Errors>(gps, "Errors")
        .def(py::init<>())
        .def_readwrite("horizontal_noise", &SIM_GPSBackend::Errors::horizontal_noise, "[m]")
        .def_readwrite("vertical_noise", &SIM_GPSBackend::Errors::vertical_noise, "[m]")
        .def_readwrite("horizontal_drift", &SIM_GPSBackend::Errors::horizontal_drift, "[m]")
        .def_readwrite("vertical_drift", &SIM_GPSBackend::Errors::vertical_drift, "[m]")
        .def_readwrite("drift_time", &SIM_GPSBackend::Errors::drift_time, "[s]")
        .def_readwrite("velocity_noise", &SIM_GPSBackend::Errors::velocity_noise, "[m/s]")
        .def_readwrite("latency", &SIM_GPSBackend::Errors::latency, "[s]")
        .def_readwrite("seed", &SIM_GPSBackend::Errors::seed);
    gps.def(py::init<const geometry::Geodetic &, real_t>(),
            py::arg("origin") = geometry::Geodetic{51.4779, -0.0015, 45.0},
            py::arg("update_rate") = 5.0)
        .def_property_readonly("plane", &SIM_GPSBackend::plane)
        .def_property_readonly("update_rate", &SIM_GPSBackend::update_rate)
        .def_property("errors", &SIM_GPSBackend::errors, &SIM_GPSBackend::set_errors)
        .def_property("outage", &SIM_GPSBackend::is_in_outage, &SIM_GPSBackend::set_outage)
        .def("update", &SIM_GPSBackend::update, py::arg("time"), py::arg("position"),
             py::arg("velocity"), "The truth: east, north and up [m], and the velocity [m/s]")
        .def("fix_position", &SIM_GPSBackend::fix_position,
             "The last fix east, north and up from the origin [m]")
        .def_property_readonly("drift", &SIM_GPSBackend::drift);

    py::class_<GPSSensor, std::shared_ptr<GPSSensor>>(m, "GPSSensor",
                                                      "A GPS receiver, with a "
                                                      "backend")
        .def(py::init<std::shared_ptr<GPSBackendBase>, const std::string &>(), py::arg("backend"),
             py::arg("name") = "gps")
        .def("init", &GPSSensor::init)
        .def("read_values", &GPSSensor::read_values)
        .def_property_readonly("fix", &GPSSensor::fix)
        .def_property_readonly("name", &GPSSensor::sensor_name)
        .def_property_readonly("sensor_units", &GPSSensor::sensor_units);

    using backends::BatteryMonitorBackendBase;
    using backends::SIM_BatteryMonitorBackend;
    py::class_<BatteryMonitorBackendBase, std::shared_ptr<BatteryMonitorBackendBase>>(
        m, "BatteryMonitorBackendBase")
        .def("read_values", &BatteryMonitorBackendBase::read_values,
             "The voltage [V], the current [A], the state of charge or NaN, and 1 if cut off")
        .def_property("sampling_period", &BatteryMonitorBackendBase::sampling_period,
                      &BatteryMonitorBackendBase::set_sampling_period)
        .def_property_readonly("sensor_units", &BatteryMonitorBackendBase::sensor_units);

    py::class_<SIM_BatteryMonitorBackend, BatteryMonitorBackendBase,
               std::shared_ptr<SIM_BatteryMonitorBackend>>
        monitor(m, "SIM_BatteryMonitorBackend",
                "A battery monitor, such as an INA219, on a simulated Battery, with noise");
    py::class_<SIM_BatteryMonitorBackend::Errors>(monitor, "Errors")
        .def(py::init<>())
        .def_readwrite("voltage_noise", &SIM_BatteryMonitorBackend::Errors::voltage_noise, "[V]")
        .def_readwrite("current_noise", &SIM_BatteryMonitorBackend::Errors::current_noise, "[A]")
        .def_readwrite("report_soc", &SIM_BatteryMonitorBackend::Errors::report_soc,
                       "Whether the monitor knows the state of charge")
        .def_readwrite("seed", &SIM_BatteryMonitorBackend::Errors::seed);
    monitor.def(py::init<>())
        .def_property("battery", &SIM_BatteryMonitorBackend::battery,
                      &SIM_BatteryMonitorBackend::set_battery, "The bitsim.actuators.Battery read")
        .def_property("errors", &SIM_BatteryMonitorBackend::errors,
                      &SIM_BatteryMonitorBackend::set_errors);

    py::class_<BatteryMonitorSensor, std::shared_ptr<BatteryMonitorSensor>>(
        m, "BatteryMonitorSensor", "A battery monitor, with a backend")
        .def(py::init<std::shared_ptr<BatteryMonitorBackendBase>, const std::string &>(),
             py::arg("backend"), py::arg("name") = "battery")
        .def("init", &BatteryMonitorSensor::init)
        .def("read_values", &BatteryMonitorSensor::read_values)
        .def_property_readonly("voltage", &BatteryMonitorSensor::voltage, "At the last read [V]")
        .def_property_readonly("current", &BatteryMonitorSensor::current, "At the last read [A]")
        .def_property_readonly("state_of_charge", &BatteryMonitorSensor::state_of_charge,
                               "At the last read, or None if the monitor does not know it")
        .def_property_readonly("is_cut_off", &BatteryMonitorSensor::is_cut_off)
        .def_property_readonly("name", &BatteryMonitorSensor::sensor_name)
        .def_property_readonly("sensor_units", &BatteryMonitorSensor::sensor_units);
}

} // namespace bitsim::python
