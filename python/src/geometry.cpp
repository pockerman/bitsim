// bitsim.geometry: rotation matrices, the elementary rotations, their checks, and yaw, pitch and
// roll angles; straight segments and paths in the plane
#include "common.h"

#include "bitsim/geometry/path.h"
#include "bitsim/geometry/path_json.h"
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

    py::class_<Segment>(m, "Segment", "A straight segment in the plane, from a to b, points (x, y)")
        .def(py::init(
                 [](const Segment::Point &a, const Segment::Point &b) {
                     return Segment{a, b};
                 }),
             py::arg("a"), py::arg("b"))
        .def_readwrite("a", &Segment::a)
        .def_readwrite("b", &Segment::b)
        .def("length", &Segment::length)
        .def("middle", &Segment::middle)
        .def("heading", &Segment::heading, "[rad] the direction from a to b")
        .def("closest_point", &Segment::closest_point, py::arg("p"))
        .def("distance", &Segment::distance, py::arg("p"))
        .def("__repr__",
             [](const Segment &s)
             {
                 std::ostringstream out;
                 out << "Segment(a=(" << s.a[0] << ", " << s.a[1] << "), b=(" << s.b[0] << ", "
                     << s.b[1] << "))";
                 return out.str();
             });

    py::class_<Path> path(m, "Path", "A path in the plane: straight segments in order");
    py::class_<Path::Nearest>(path, "Nearest")
        .def_readonly("segment", &Path::Nearest::segment)
        .def_readonly("distance", &Path::Nearest::distance);
    path.def(py::init<>())
        .def(py::init<std::vector<Segment>>(), py::arg("segments"))
        .def("add", &Path::add, py::arg("segment"))
        .def("nearest", &Path::nearest, py::arg("p"),
             "The nearest segment and its distance; the first if several are as near")
        .def("distance", &Path::distance, py::arg("p"),
             "[m] to the nearest segment; infinity if the path is empty")
        .def("length", &Path::length)
        .def("__len__", &Path::size)
        .def("__getitem__",
             [](const Path &p, uint_t i)
             {
                 if (i >= p.size())
                 {
                     throw py::index_error();
                 }
                 return p[i];
             })
        .def_property_readonly("segments", &Path::segments);

    // a path in a JSON file: {"segments": [{"a": [x, y], "b": [x, y]}, ...]}
    m.def("read_path", &read_path, py::arg("filename"),
          "The path in a JSON file, {\"segments\": [{\"a\": [x, y], \"b\": [x, y]}, ...]}. "
          "Raises ValueError if it is not JSON or not a path, RuntimeError if it can't be read");
    m.def(
        "write_path", &write_path, py::arg("filename"), py::arg("path"),
        "Write the path to a JSON file, as read_path reads it. Raises RuntimeError if it can't be "
        "written");
}

} // namespace bitsim::python
