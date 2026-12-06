// bitsim.trajectory: time scalings and the rounded-rectangle track
#include "common.h"

#include "bitsim/trajectory/rounded_rectangle.h"
#include "bitsim/trajectory/time_scaling.h"

namespace bitsim::python
{

void bind_trajectory(py::module_ m)
{
    using namespace bitsim::trajectory;

    py::class_<TimeScaling>(m, "TimeScaling",
                            "s(t) from s(0) = 0 to s(T) = 1, with its rates ds and dds")
        .def_property_readonly("duration", &TimeScaling::duration)
        .def("s", &TimeScaling::s, py::arg("t"))
        .def("ds", &TimeScaling::ds, py::arg("t"))
        .def("dds", &TimeScaling::dds, py::arg("t"));
    py::class_<CubicTimeScaling, TimeScaling>(m, "CubicTimeScaling")
        .def(py::init<real_t>(), py::arg("duration"));
    py::class_<QuinticTimeScaling, TimeScaling>(m, "QuinticTimeScaling")
        .def(py::init<real_t>(), py::arg("duration"));
    py::class_<TrapezoidalTimeScaling, TimeScaling>(m, "TrapezoidalTimeScaling")
        .def(py::init<real_t, real_t>(), py::arg("duration"), py::arg("cruise_speed"))
        .def_static("with_accel_share", &TrapezoidalTimeScaling::with_accel_share,
                    py::arg("duration"), py::arg("accel_share"))
        .def_property_readonly("cruise_speed", &TrapezoidalTimeScaling::cruise_speed)
        .def_property_readonly("acceleration", &TrapezoidalTimeScaling::acceleration)
        .def_property_readonly("accel_time", &TrapezoidalTimeScaling::accel_time);

    py::class_<RoundedRectangle>(m, "RoundedRectangle",
                                 "A track: a rectangle with rounded corners, centred at the "
                                 "origin")
        .def(py::init<real_t, real_t, real_t>(), py::arg("half_length"), py::arg("half_width"),
             py::arg("corner_radius"))
        .def_property_readonly("half_length", &RoundedRectangle::half_length)
        .def_property_readonly("half_width", &RoundedRectangle::half_width)
        .def_property_readonly("corner_radius", &RoundedRectangle::corner_radius)
        .def("distance", &RoundedRectangle::distance, py::arg("x"), py::arg("y"))
        .def("signed_distance", &RoundedRectangle::signed_distance, py::arg("x"), py::arg("y"))
        .def_property_readonly("perimeter", &RoundedRectangle::perimeter);
}

} // namespace bitsim::python
