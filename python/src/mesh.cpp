// bitsim.mesh: 2D meshes of quadrilateral elements, on which the planning grids are built
#include "common.h"

#include "bitsim/mesh/quad_mesh.h"

#include <pybind11/operators.h>

#include <optional>

namespace bitsim::python
{

void bind_mesh(py::module_ m)
{
    using namespace bitsim::mesh;

    py::class_<CellIndex>(m, "CellIndex",
                          "A cell of a structured array: column (x) and row (y). It is also "
                          "bitsim.planning.GridCell")
        .def(py::init(
                 [](int_t col, int_t row) {
                     return CellIndex{col, row};
                 }),
             py::arg("col"), py::arg("row"))
        .def(py::init(
                 [](const py::tuple &t)
                 {
                     if (t.size() != 2)
                     {
                         throw py::value_error("a cell is (col, row)");
                     }
                     return CellIndex{t[0].cast<int_t>(), t[1].cast<int_t>()};
                 }),
             py::arg("cell"))
        .def_readwrite("col", &CellIndex::col)
        .def_readwrite("row", &CellIndex::row)
        .def(py::self == py::self)
        .def(py::self != py::self)
        .def("__hash__", [](const CellIndex &c) { return std::hash<CellIndex>()(c); })
        .def("__iter__", [](const CellIndex &c) { return py::iter(py::make_tuple(c.col, c.row)); })
        .def("__repr__", [](const CellIndex &c)
             { return "CellIndex(" + std::to_string(c.col) + ", " + std::to_string(c.row) + ")"; });
    py::implicitly_convertible<py::tuple, CellIndex>();

    py::enum_<Side>(m, "Side", "A side of a quadrilateral element")
        .value("X_MIN", Side::X_MIN)
        .value("X_MAX", Side::X_MAX)
        .value("Y_MIN", Side::Y_MIN)
        .value("Y_MAX", Side::Y_MAX);

    py::class_<QuadElement>(m, "QuadElement", "A quadrilateral element of a QuadMesh")
        .def_readonly("nodes", &QuadElement::nodes,
                      "The ids of its nodes, counter-clockwise from the smallest x and y")
        .def_readonly("root", &QuadElement::root, "The root element it is, or descends from")
        .def_readonly("level", &QuadElement::level,
                      "How many times its root was split: 0 for a root");

    py::class_<QuadMesh>(m, "QuadMesh",
                         "A rectangle cut into quadrilateral elements with axis-aligned sides")
        .def_static("rectangle", &QuadMesh::rectangle, py::arg("n_x"), py::arg("n_y"),
                    py::arg("h_x"), py::arg("h_y"), py::arg("origin") = Point{0.0, 0.0},
                    "n_x by n_y elements, each h_x by h_y, with the lower left corner at origin")
        .def_property_readonly("n_nodes", &QuadMesh::n_nodes)
        .def_property_readonly("n_elements", &QuadMesh::n_elements)
        .def_property_readonly("n_x", &QuadMesh::n_x)
        .def_property_readonly("n_y", &QuadMesh::n_y)
        .def_property_readonly("h_x", &QuadMesh::h_x)
        .def_property_readonly("h_y", &QuadMesh::h_y)
        .def_property_readonly("origin", &QuadMesh::origin)
        .def("node", &QuadMesh::node, py::arg("id"), "The (x, y) of a node")
        .def("element", &QuadMesh::element, py::arg("id"))
        .def("bounds", &QuadMesh::bounds, py::arg("id"),
             "The corners of an element at the smallest and the largest x and y")
        .def("centre", &QuadMesh::centre, py::arg("id"))
        .def("neighbours", &QuadMesh::neighbours, py::arg("id"), py::arg("side"),
             "The elements across a side, empty on the boundary")
        .def(
            "find_element",
            [](const QuadMesh &mesh, const Point &p) -> std::optional<uint_t>
            {
                const uint_t id = mesh.find_element(p);
                return id == INVALID_ID ? std::nullopt : std::optional<uint_t>(id);
            },
            py::arg("point"), "The id of the element that contains the point, or None outside")
        .def("in_bounds", &QuadMesh::in_bounds, py::arg("root"))
        .def("root_index", &QuadMesh::root_index, py::arg("point"))
        .def("root_centre", &QuadMesh::root_centre, py::arg("root"))
        .def("root_element", &QuadMesh::root_element, py::arg("root"));
}

} // namespace bitsim::python
