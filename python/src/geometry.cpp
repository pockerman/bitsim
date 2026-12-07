// bitsim.geometry: rotation matrices, the elementary rotations, their checks, and yaw, pitch and
// roll angles
#include "common.h"

#include "bitsim/geometry/rotations.h"

namespace bitsim::python
{

void bind_geometry(py::module_ m)
{
    using namespace bitsim::geometry;

    m.def("rot_x", &rot_x, py::arg("angle"), "The rotation by angle [rad] about the x axis");
    m.def("rot_y", &rot_y, py::arg("angle"), "The rotation by angle [rad] about the y axis");
    m.def("rot_z", &rot_z, py::arg("angle"), "The rotation by angle [rad] about the z axis");
    m.def("is_rotation", &is_rotation, py::arg("R"), py::arg("tolerance") = 1.0e-9,
          "Whether R^T R = I and det R = +1, to within tolerance");
    m.def("same_matrix", &same_matrix, py::arg("A"), py::arg("B"), py::arg("tolerance") = 1.0e-9,
          "Whether A and B are equal to within tolerance, in the Frobenius norm");

    py::class_<YawPitchRoll>(m, "YawPitchRoll",
                             "Yaw, pitch and roll [rad]: the rotation Rz(yaw) Ry(pitch) Rx(roll)")
        .def(py::init(
                 [](real_t yaw, real_t pitch, real_t roll) {
                     return YawPitchRoll{yaw, pitch, roll};
                 }),
             py::arg("yaw") = 0.0, py::arg("pitch") = 0.0, py::arg("roll") = 0.0)
        .def_readwrite("yaw", &YawPitchRoll::yaw)
        .def_readwrite("pitch", &YawPitchRoll::pitch)
        .def_readwrite("roll", &YawPitchRoll::roll)
        .def("__iter__",
             [](const YawPitchRoll &a) { return py::iter(py::make_tuple(a.yaw, a.pitch, a.roll)); })
        .def("__repr__",
             [](const YawPitchRoll &a)
             {
                 std::ostringstream out;
                 out << "YawPitchRoll(yaw=" << a.yaw << ", pitch=" << a.pitch << ", roll=" << a.roll
                     << ")";
                 return out.str();
             });
    m.def("from_yaw_pitch_roll", &from_yaw_pitch_roll, py::arg("angles"),
          "The rotation Rz(yaw) Ry(pitch) Rx(roll)");
    m.def("to_yaw_pitch_roll", &to_yaw_pitch_roll, py::arg("R"),
          "The yaw, pitch and roll of R, with the pitch in [-90, 90] degrees; not defined at a "
          "pitch of +-90 degrees, gimbal lock");
}

} // namespace bitsim::python
