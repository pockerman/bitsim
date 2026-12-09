// bitsim.fem: finite elements on a QuadMesh: quadrature, hanging-node constraints, a bilinear
// function from its nodal values, and the diffusion-reaction equation
#include "common.h"

#include "bitsim/bitsim_config.h"

// built only with the finite elements, ENABLE_FEM=ON
#ifdef BITSIM_FEM

#include "bitsim/fem/fe_function.h"
#include "bitsim/fem/poisson.h"
#include "bitsim/fem/quadrature.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <pybind11/functional.h>
#include <pybind11/numpy.h>

#include <utility>
#include <vector>

namespace bitsim::python
{
namespace
{
using bitsim::mesh::NodeField;
using bitsim::mesh::Point;
using bitsim::mesh::QuadMesh;

// The nodal values given from Python, an array or a list, as a field on the mesh
using Values = py::array_t<real_t, py::array::c_style | py::array::forcecast>;

NodeField<real_t> to_field(const QuadMesh &mesh, const Values &values)
{
    if (values.ndim() != 1 || static_cast<uint_t>(values.size()) != mesh.n_nodes())
    {
        throw py::value_error("the values must have one entry per node of the mesh");
    }
    NodeField<real_t> field(mesh);
    const real_t *data = values.data();
    for (uint_t n = 0; n < mesh.n_nodes(); ++n)
    {
        field[n] = data[n];
    }
    return field;
}

py::array_t<real_t> to_array(const NodeField<real_t> &field)
{
    py::array_t<real_t> a(static_cast<py::ssize_t>(field.size()));
    auto r = a.mutable_unchecked<1>();
    for (uint_t n = 0; n < field.size(); ++n)
    {
        r(static_cast<py::ssize_t>(n)) = field[n];
    }
    return a;
}
} // namespace

void bind_fem(py::module_ m)
{
    using namespace bitsim::fem;

    m.def(
        "gauss_legendre",
        [](uint_t n)
        {
            std::vector<std::pair<real_t, real_t>> rule;
            for (const auto &q : gauss_legendre(n))
            {
                rule.emplace_back(q.x, q.weight);
            }
            return rule;
        },
        py::arg("n"), "The n-point Gauss-Legendre rule on [-1, 1]: (point, weight) pairs");

    m.def(
        "node_constraints",
        [](const QuadMesh &mesh)
        {
            std::vector<std::vector<std::pair<uint_t, real_t>>> result;
            for (const auto &terms : node_constraints(mesh))
            {
                std::vector<std::pair<uint_t, real_t>> node;
                for (const auto &t : terms)
                {
                    node.emplace_back(t.node, t.weight);
                }
                result.push_back(std::move(node));
            }
            return result;
        },
        py::arg("mesh"),
        "For each node, the (node, weight) pairs of the nodes that are not hanging that its "
        "value is a combination of");
    m.def(
        "apply_constraints",
        [](const QuadMesh &mesh, const Values &values)
        {
            NodeField<real_t> field = to_field(mesh, values);
            apply_constraints(mesh, field);
            return to_array(field);
        },
        py::arg("mesh"), py::arg("values"),
        "The values with those at the hanging nodes set from their constraints");
    m.def(
        "evaluate",
        [](const QuadMesh &mesh, const Values &values, const Point &p)
        { return evaluate(mesh, to_field(mesh, values), p); },
        py::arg("mesh"), py::arg("values"), py::arg("point"),
        "The bilinear function with the nodal values at the point; NaN outside the mesh");
    m.def(
        "gradient",
        [](const QuadMesh &mesh, const Values &values, const Point &p)
        { return gradient(mesh, to_field(mesh, values), p); },
        py::arg("mesh"), py::arg("values"), py::arg("point"));
    m.def(
        "l2_error",
        [](const QuadMesh &mesh, const Values &values,
           const std::function<real_t(const Point &)> &exact, uint_t order)
        { return l2_error(mesh, to_field(mesh, values), exact, order); },
        py::arg("mesh"), py::arg("values"), py::arg("exact"), py::arg("order") = 3);
    m.def(
        "h1_seminorm_error",
        [](const QuadMesh &mesh, const Values &values,
           const std::function<Point(const Point &)> &exact_gradient, uint_t order)
        { return h1_seminorm_error(mesh, to_field(mesh, values), exact_gradient, order); },
        py::arg("mesh"), py::arg("values"), py::arg("exact_gradient"), py::arg("order") = 3);

    py::class_<PoissonProblem>(m, "PoissonProblem",
                               "-div(k grad u) + c u = f on a QuadMesh, by bilinear finite "
                               "elements")
        .def(py::init<const QuadMesh &>(), py::arg("mesh"), py::keep_alive<1, 2>())
        .def("set_conductivity", &PoissonProblem::set_conductivity, py::arg("k"),
             "k(point), positive; by default 1")
        .def("set_reaction", &PoissonProblem::set_reaction, py::arg("c"),
             "c(point), not negative; by default 0")
        .def("set_source", &PoissonProblem::set_source, py::arg("f"), "f(point); by default 0")
        .def("set_dirichlet", &PoissonProblem::set_dirichlet, py::arg("side"), py::arg("g"),
             "u = g(point) on the side")
        .def("set_neumann", &PoissonProblem::set_neumann, py::arg("side"), py::arg("q"),
             "k du/dn = q(point) on the side, n the outward normal")
        .def("fix_node", &PoissonProblem::fix_node, py::arg("node"), py::arg("value"))
        .def("set_quadrature_order", &PoissonProblem::set_quadrature_order, py::arg("n"))
        .def_property_readonly("n_unknowns", &PoissonProblem::n_unknowns)
        .def(
            "solve", [](const PoissonProblem &problem) { return to_array(problem.solve()); },
            "The value at each node of the mesh, hanging nodes included");
}

} // namespace bitsim::python

#endif // BITSIM_FEM
