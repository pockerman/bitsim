// bitsim.sensors: simulated sensors. For now the magnetometer
#include "common.h"

#include "bitsim/sensors/backends/sim_magnetometer_backend.h"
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
}

} // namespace bitsim::python
