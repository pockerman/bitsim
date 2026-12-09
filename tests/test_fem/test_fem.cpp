#include "bitsim/bitsim_types.h"
#include "bitsim/fem/fe_function.h"
#include "bitsim/fem/poisson.h"
#include "bitsim/fem/q1_element.h"
#include "bitsim/fem/quadrature.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::mesh::NodeField;
using bitsim::mesh::Point;
using bitsim::mesh::QuadMesh;
using bitsim::mesh::Side;
using namespace bitsim::fem;

const real_t PI = 3.14159265358979323846;

// A unit square refined near its lower left corner, three levels deep, so it has hanging nodes
QuadMesh refined_square()
{
    QuadMesh mesh = QuadMesh::rectangle(4, 4, 0.25, 0.25);
    for (int i = 0; i < 3; ++i)
    {
        mesh.refine({mesh.find_element({0.01, 0.01})});
    }
    return mesh;
}

void all_dirichlet(PoissonProblem &problem, const PoissonProblem::Function &g)
{
    for (const Side side : {Side::X_MIN, Side::X_MAX, Side::Y_MIN, Side::Y_MAX})
    {
        problem.set_dirichlet(side, g);
    }
}

// u = sin(pi x) sin(pi y) on the unit square: -laplacian u = 2 pi^2 u, and u = 0 on the sides
real_t sine(const Point &p) { return std::sin(PI * p[0]) * std::sin(PI * p[1]); }
Point sine_gradient(const Point &p)
{
    return {PI * std::cos(PI * p[0]) * std::sin(PI * p[1]),
            PI * std::sin(PI * p[0]) * std::cos(PI * p[1])};
}

NodeField<real_t> solve_sine(const QuadMesh &mesh)
{
    PoissonProblem problem(mesh);
    problem.set_source([](const Point &p) { return 2.0 * PI * PI * sine(p); });
    all_dirichlet(problem, [](const Point &) { return 0.0; });
    return problem.solve();
}
} // namespace

TEST(TestQuadrature, GaussLegendreIsExactToDegreeTwoNMinusOne)
{
    for (uint_t n = 1; n <= 4; ++n)
    {
        const auto rule = gauss_legendre(n);
        ASSERT_EQ(rule.size(), n);
        for (uint_t degree = 0; degree <= 2 * n - 1; ++degree)
        {
            real_t sum = 0.0;
            for (const auto &q : rule)
            {
                sum += q.weight * std::pow(q.x, static_cast<real_t>(degree));
            }
            // the integral of x^d over [-1, 1]: 2 / (d + 1) for even d, 0 for odd
            const real_t exact = degree % 2 == 0 ? 2.0 / (degree + 1) : 0.0;
            EXPECT_NEAR(sum, exact, 1.0e-14) << "n " << n << ", degree " << degree;
        }
    }
    EXPECT_THROW(gauss_legendre(0), std::invalid_argument);
    EXPECT_THROW(gauss_legendre(5), std::invalid_argument);

    real_t area = 0.0;
    for (const auto &q : gauss_legendre_2d(3))
    {
        area += q.weight;
    }
    EXPECT_NEAR(area, 4.0, 1.0e-14);
}

TEST(TestQ1Element, ShapeFunctions)
{
    // each is 1 at its own corner and 0 at the others
    for (std::size_t i = 0; i < 4; ++i)
    {
        const auto n = q1::values(q1::CORNERS[i][0], q1::CORNERS[i][1]);
        for (std::size_t j = 0; j < 4; ++j)
        {
            EXPECT_DOUBLE_EQ(n[j], i == j ? 1.0 : 0.0);
        }
    }
    // they sum to 1 and their gradients to 0 everywhere
    for (const real_t xi : {-0.7, 0.0, 0.3})
    {
        for (const real_t eta : {-0.2, 0.9})
        {
            const auto n = q1::values(xi, eta);
            const auto g = q1::reference_gradients(xi, eta);
            EXPECT_NEAR(n[0] + n[1] + n[2] + n[3], 1.0, 1.0e-15);
            EXPECT_NEAR(g[0][0] + g[1][0] + g[2][0] + g[3][0], 0.0, 1.0e-15);
            EXPECT_NEAR(g[0][1] + g[1][1] + g[2][1] + g[3][1], 0.0, 1.0e-15);
        }
    }
}

TEST(TestNodeConstraints, HangingNodesTakeTheMeanOfTheirSide)
{
    const QuadMesh mesh = refined_square();
    ASSERT_FALSE(mesh.hanging_nodes().empty());
    const auto constraints = node_constraints(mesh);
    ASSERT_EQ(constraints.size(), mesh.n_nodes());

    std::vector<bool> hanging(mesh.n_nodes(), false);
    for (const auto &h : mesh.hanging_nodes())
    {
        hanging[h.node] = true;
    }
    for (uint_t node = 0; node < mesh.n_nodes(); ++node)
    {
        real_t weights = 0.0;
        for (const ConstraintTerm &t : constraints[node])
        {
            EXPECT_FALSE(hanging[t.node]);
            weights += t.weight;
        }
        EXPECT_NEAR(weights, 1.0, 1.0e-15);
        if (!hanging[node])
        {
            ASSERT_EQ(constraints[node].size(), 1u);
            EXPECT_EQ(constraints[node][0].node, node);
        }
    }

    // a constrained field is continuous: the same on both sides of every hanging side
    NodeField<real_t> values(mesh, 0.0);
    for (uint_t node = 0; node < mesh.n_nodes(); ++node)
    {
        const Point &p = mesh.node(node);
        values[node] = std::sin(3.0 * p[0]) + p[1] * p[1];
    }
    apply_constraints(mesh, values);
    for (const auto &h : mesh.hanging_nodes())
    {
        const Point &a = mesh.node(h.ends[0]);
        const Point &b = mesh.node(h.ends[1]);
        // a point a quarter along the side, just on either side of it
        const Point on{0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]};
        const real_t nx = a[1] == b[1] ? 0.0 : 1.0e-9;
        const real_t ny = a[1] == b[1] ? 1.0e-9 : 0.0;
        EXPECT_NEAR(evaluate(mesh, values, {on[0] - nx, on[1] - ny}),
                    evaluate(mesh, values, {on[0] + nx, on[1] + ny}), 1.0e-7);
    }
}

TEST(TestPoisson, PatchTestOnARefinedMesh)
{
    // a linear u solves -laplacian u = 0 and is bilinear, so it is reproduced exactly, hanging
    // nodes and all
    const QuadMesh mesh = refined_square();
    const auto exact = [](const Point &p) { return 1.0 + 2.0 * p[0] - 3.0 * p[1]; };
    PoissonProblem problem(mesh);
    all_dirichlet(problem, exact);
    const NodeField<real_t> u = problem.solve();
    for (uint_t node = 0; node < mesh.n_nodes(); ++node)
    {
        EXPECT_NEAR(u[node], exact(mesh.node(node)), 1.0e-12) << "node " << node;
    }
    for (const Point &p : {Point{0.013, 0.021}, Point{0.4, 0.77}, Point{0.99, 0.5}})
    {
        EXPECT_NEAR(evaluate(mesh, u, p), exact(p), 1.0e-12);
        const Point g = gradient(mesh, u, p);
        EXPECT_NEAR(g[0], 2.0, 1.0e-10);
        EXPECT_NEAR(g[1], -3.0, 1.0e-10);
    }
    EXPECT_NEAR(l2_error(mesh, u, exact), 0.0, 1.0e-12);
    EXPECT_TRUE(std::isnan(evaluate(mesh, u, {2.0, 0.5})));
}

TEST(TestPoisson, ConvergesAtSecondOrderInL2AndFirstInH1)
{
    std::vector<real_t> l2;
    std::vector<real_t> h1;
    for (const uint_t n : {4u, 8u, 16u, 32u})
    {
        const QuadMesh mesh = QuadMesh::rectangle(n, n, 1.0 / n, 1.0 / n);
        const NodeField<real_t> u = solve_sine(mesh);
        l2.push_back(l2_error(mesh, u, sine));
        h1.push_back(h1_seminorm_error(mesh, u, sine_gradient));
    }
    for (std::size_t i = 1; i < l2.size(); ++i)
    {
        // halving h divides the L2 error by 4 and the H1 error by 2
        EXPECT_NEAR(std::log2(l2[i - 1] / l2[i]), 2.0, 0.1) << "step " << i;
        EXPECT_NEAR(std::log2(h1[i - 1] / h1[i]), 1.0, 0.1) << "step " << i;
    }
    EXPECT_LT(l2.back(), 2.0e-3);
}

TEST(TestPoisson, ConvergesOnALocallyRefinedMesh)
{
    // refining everywhere but near the lower left corner, which then has hanging nodes, still
    // reduces the error, and the solution stays exact to the order of the mesh
    QuadMesh mesh = QuadMesh::rectangle(4, 4, 0.25, 0.25);
    real_t previous = l2_error(mesh, solve_sine(mesh), sine);
    for (int step = 0; step < 3; ++step)
    {
        std::vector<uint_t> away;
        for (uint_t e = 0; e < mesh.n_elements(); ++e)
        {
            const Point c = mesh.centre(e);
            if (c[0] + c[1] > 0.3)
            {
                away.push_back(e);
            }
        }
        mesh.refine(away);
        ASSERT_FALSE(mesh.hanging_nodes().empty());
        const real_t error = l2_error(mesh, solve_sine(mesh), sine);
        EXPECT_LT(error, 0.5 * previous) << "step " << step;
        previous = error;
    }
}

TEST(TestPoisson, NeumannSidesAndAReaction)
{
    // u = x^2 + y: -laplacian u = -2, k du/dn = 2x = 2 on x = 1, and u on the other sides
    const auto exact = [](const Point &p) { return p[0] * p[0] + p[1]; };
    std::vector<real_t> errors;
    for (const uint_t n : {8u, 16u})
    {
        const QuadMesh mesh = QuadMesh::rectangle(n, n, 1.0 / n, 1.0 / n);
        PoissonProblem problem(mesh);
        problem.set_source([](const Point &) { return -2.0; });
        all_dirichlet(problem, exact);
        problem.set_neumann(Side::X_MAX, [](const Point &) { return 2.0; });
        errors.push_back(l2_error(mesh, problem.solve(), exact));
    }
    EXPECT_LT(errors[1], 1.0e-3);
    EXPECT_NEAR(std::log2(errors[0] / errors[1]), 2.0, 0.2);

    // u = cos(pi x): insulated on every side, so the reaction fixes it. -u'' + u = (pi^2 + 1) u
    const auto cosine = [](const Point &p) { return std::cos(PI * p[0]); };
    const QuadMesh mesh = QuadMesh::rectangle(32, 8, 1.0 / 32, 1.0 / 8);
    PoissonProblem insulated(mesh);
    insulated.set_reaction([](const Point &) { return 1.0; });
    insulated.set_source([&](const Point &p) { return (PI * PI + 1.0) * cosine(p); });
    EXPECT_EQ(insulated.n_unknowns(), mesh.n_nodes());
    EXPECT_LT(l2_error(mesh, insulated.solve(), cosine), 2.0e-3);
}

TEST(TestPoisson, ConductivityScalesTheSolution)
{
    // with k = 4 the solution of the same source is a quarter as large
    const QuadMesh mesh = QuadMesh::rectangle(8, 8, 0.125, 0.125);
    PoissonProblem problem(mesh);
    problem.set_source([](const Point &p) { return 2.0 * PI * PI * sine(p); });
    problem.set_conductivity([](const Point &) { return 4.0; });
    all_dirichlet(problem, [](const Point &) { return 0.0; });
    const NodeField<real_t> quarter = problem.solve();
    const NodeField<real_t> full = solve_sine(mesh);
    for (uint_t node = 0; node < mesh.n_nodes(); ++node)
    {
        EXPECT_NEAR(quarter[node], 0.25 * full[node], 1.0e-12);
    }
}

TEST(TestPoisson, FixedNodesAndErrors)
{
    const QuadMesh mesh = refined_square();
    // insulated all round, with one node held at 3: the solution is 3 everywhere
    PoissonProblem held(mesh);
    held.fix_node(0, 3.0);
    for (const real_t v : held.solve())
    {
        EXPECT_NEAR(v, 3.0, 1.0e-10);
    }
    EXPECT_EQ(held.n_unknowns(), mesh.n_nodes() - mesh.hanging_nodes().size() - 1);

    EXPECT_THROW(held.fix_node(mesh.n_nodes(), 0.0), std::out_of_range);
    EXPECT_THROW(held.fix_node(mesh.hanging_nodes().front().node, 0.0), std::invalid_argument);
    EXPECT_THROW(held.set_quadrature_order(5), std::invalid_argument);

    // nothing holds the solution: it is only fixed up to a constant
    PoissonProblem floating(mesh);
    EXPECT_THROW(floating.solve(), std::logic_error);

    // a negative conductivity makes the matrix negative definite
    PoissonProblem negative(mesh);
    negative.set_conductivity([](const Point &) { return -1.0; });
    all_dirichlet(negative, [](const Point &) { return 0.0; });
    negative.set_source([](const Point &) { return 1.0; });
    EXPECT_THROW(negative.solve(), std::runtime_error);

    // a field from another mesh
    const NodeField<real_t> other(QuadMesh::rectangle(1, 1, 1.0, 1.0));
    EXPECT_THROW(evaluate(mesh, other, {0.5, 0.5}), std::invalid_argument);
}
