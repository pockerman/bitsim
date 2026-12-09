#include "bitsim/fem/fe_function.h"

#include "bitsim/fem/q1_element.h"
#include "bitsim/fem/quadrature.h"

#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace bitsim
{
namespace fem
{

namespace
{
// The reference coordinates (xi, eta) of a point of the element
std::array<real_t, 2> to_reference(const std::array<mesh::Point, 2> &b, const mesh::Point &p)
{
    return {2.0 * (p[0] - b[0][0]) / (b[1][0] - b[0][0]) - 1.0,
            2.0 * (p[1] - b[0][1]) / (b[1][1] - b[0][1]) - 1.0};
}

void check_size(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values)
{
    if (values.size() != mesh.n_nodes())
    {
        throw std::invalid_argument("fem: the field is not on this mesh");
    }
}

// The integral over the mesh of integrand(element, point, (xi, eta)) by the order-point rule
template <typename Integrand>
real_t integrate(const mesh::QuadMesh &mesh, uint_t order, const Integrand &integrand)
{
    const auto rule = gauss_legendre_2d(order);
    real_t total = 0.0;
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        const auto b = mesh.bounds(e);
        const real_t w = b[1][0] - b[0][0];
        const real_t h = b[1][1] - b[0][1];
        for (const auto &q : rule)
        {
            const mesh::Point p{b[0][0] + 0.5 * (1.0 + q.x[0]) * w,
                                b[0][1] + 0.5 * (1.0 + q.x[1]) * h};
            total += q.weight * 0.25 * w * h * integrand(e, p, q.x);
        }
    }
    return total;
}
} // namespace

std::vector<std::vector<ConstraintTerm>> node_constraints(const mesh::QuadMesh &mesh)
{
    std::vector<std::array<uint_t, 2>> ends(mesh.n_nodes(), {mesh::INVALID_ID, mesh::INVALID_ID});
    for (const auto &h : mesh.hanging_nodes())
    {
        ends[h.node] = h.ends;
    }

    std::vector<std::vector<ConstraintTerm>> constraints(mesh.n_nodes());
    std::vector<bool> done(mesh.n_nodes(), false);
    // an end of a side is on a coarser level than the node hanging on it, so the recursion ends
    std::function<const std::vector<ConstraintTerm> &(uint_t)> resolve =
        [&](uint_t node) -> const std::vector<ConstraintTerm> &
    {
        if (done[node])
        {
            return constraints[node];
        }
        if (ends[node][0] == mesh::INVALID_ID)
        {
            constraints[node] = {{node, 1.0}};
        }
        else
        {
            std::map<uint_t, real_t> terms;
            for (const uint_t end : ends[node])
            {
                for (const ConstraintTerm &t : resolve(end))
                {
                    terms[t.node] += 0.5 * t.weight;
                }
            }
            for (const auto &[n, w] : terms)
            {
                constraints[node].push_back({n, w});
            }
        }
        done[node] = true;
        return constraints[node];
    };
    for (uint_t node = 0; node < mesh.n_nodes(); ++node)
    {
        resolve(node);
    }
    return constraints;
}

void apply_constraints(const mesh::QuadMesh &mesh, mesh::NodeField<real_t> &values)
{
    check_size(mesh, values);
    const auto constraints = node_constraints(mesh);
    for (const auto &h : mesh.hanging_nodes())
    {
        real_t value = 0.0;
        for (const ConstraintTerm &t : constraints[h.node])
        {
            value += t.weight * values[t.node];
        }
        values[h.node] = value;
    }
}

real_t evaluate(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                const mesh::Point &p)
{
    check_size(mesh, values);
    const uint_t e = mesh.find_element(p);
    if (e == mesh::INVALID_ID)
    {
        return std::numeric_limits<real_t>::quiet_NaN();
    }
    const auto xi = to_reference(mesh.bounds(e), p);
    const auto n = q1::values(xi[0], xi[1]);
    const auto &nodes = mesh.element(e).nodes;
    real_t u = 0.0;
    for (std::size_t i = 0; i < 4; ++i)
    {
        u += n[i] * values[nodes[i]];
    }
    return u;
}

mesh::Point gradient(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                     const mesh::Point &p)
{
    check_size(mesh, values);
    const uint_t e = mesh.find_element(p);
    if (e == mesh::INVALID_ID)
    {
        const real_t nan = std::numeric_limits<real_t>::quiet_NaN();
        return {nan, nan};
    }
    const auto b = mesh.bounds(e);
    const auto xi = to_reference(b, p);
    const auto g = q1::reference_gradients(xi[0], xi[1]);
    const auto &nodes = mesh.element(e).nodes;
    const real_t sx = 2.0 / (b[1][0] - b[0][0]);
    const real_t sy = 2.0 / (b[1][1] - b[0][1]);
    mesh::Point grad{0.0, 0.0};
    for (std::size_t i = 0; i < 4; ++i)
    {
        grad[0] += g[i][0] * sx * values[nodes[i]];
        grad[1] += g[i][1] * sy * values[nodes[i]];
    }
    return grad;
}

real_t l2_error(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                const std::function<real_t(const mesh::Point &)> &exact, uint_t order)
{
    check_size(mesh, values);
    const real_t squared =
        integrate(mesh, order,
                  [&](uint_t e, const mesh::Point &p, const std::array<real_t, 2> &xi)
                  {
                      const auto n = q1::values(xi[0], xi[1]);
                      const auto &nodes = mesh.element(e).nodes;
                      real_t u = 0.0;
                      for (std::size_t i = 0; i < 4; ++i)
                      {
                          u += n[i] * values[nodes[i]];
                      }
                      const real_t d = u - exact(p);
                      return d * d;
                  });
    return std::sqrt(squared);
}

real_t h1_seminorm_error(const mesh::QuadMesh &mesh, const mesh::NodeField<real_t> &values,
                         const std::function<mesh::Point(const mesh::Point &)> &exact_gradient,
                         uint_t order)
{
    check_size(mesh, values);
    const real_t squared =
        integrate(mesh, order,
                  [&](uint_t e, const mesh::Point &p, const std::array<real_t, 2> &xi)
                  {
                      const auto b = mesh.bounds(e);
                      const real_t sx = 2.0 / (b[1][0] - b[0][0]);
                      const real_t sy = 2.0 / (b[1][1] - b[0][1]);
                      const auto g = q1::reference_gradients(xi[0], xi[1]);
                      const auto &nodes = mesh.element(e).nodes;
                      real_t gx = 0.0;
                      real_t gy = 0.0;
                      for (std::size_t i = 0; i < 4; ++i)
                      {
                          gx += g[i][0] * sx * values[nodes[i]];
                          gy += g[i][1] * sy * values[nodes[i]];
                      }
                      const auto exact = exact_gradient(p);
                      const real_t dx = gx - exact[0];
                      const real_t dy = gy - exact[1];
                      return dx * dx + dy * dy;
                  });
    return std::sqrt(squared);
}

} // namespace fem
} // namespace bitsim
