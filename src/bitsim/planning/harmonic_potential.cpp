// Built only with the finite elements, ENABLE_FEM: see CMakeLists.txt
#include "bitsim/planning/harmonic_potential.h"

#include "bitsim/fem/fe_function.h"
#include "bitsim/fem/poisson.h"

#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace bitsim
{
namespace planning
{

namespace
{
using mesh::Point;

real_t distance(const Point &a, const Point &b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

// The change of the potential across an element below which it is flat: the potential is from 0
// to 1, and its rounding in the solution is about 1e-15
constexpr real_t FLAT = 1.0e-11;

// How well an obstacle conducts, next to the free space's 1, when it is insulated: little enough
// that next to no flux crosses it, enough to keep the matrix positive definite
constexpr real_t INSULATION = 1.0e-6;

mesh::NodeField<real_t> solve(const AdaptiveOccupancyMap &map, const Point &start,
                              const Point &goal, HarmonicPotential::Obstacles obstacles)
{
    const mesh::QuadMesh &mesh = map.mesh();
    const uint_t goal_element = map.find_element(goal);
    if (!map.is_free(goal_element))
    {
        throw std::invalid_argument("HarmonicPotential: the goal is not in a free element");
    }

    std::vector<bool> hanging(mesh.n_nodes(), false);
    for (const auto &h : mesh.hanging_nodes())
    {
        hanging[h.node] = true;
    }
    // a hanging node is set by its constraint, from the nodes at the ends of its side, so only
    // the others are held
    fem::PoissonProblem laplace(mesh);
    const auto hold = [&](uint_t element, real_t value)
    {
        for (const uint_t node : mesh.element(element).nodes)
        {
            if (!hanging[node])
            {
                laplace.fix_node(node, value);
            }
        }
    };
    if (obstacles == HarmonicPotential::Obstacles::HELD)
    {
        for (uint_t e = 0; e < mesh.n_elements(); ++e)
        {
            if (!map.is_free(e))
            {
                hold(e, 1.0);
            }
        }
    }
    else
    {
        // the quadrature points are inside the elements, so each sees its own element's
        laplace.set_conductivity([&map](const Point &p)
                                 { return map.is_free(p) ? 1.0 : INSULATION; });
        // the start's corner nearest the start, not hanging: with the whole element held, the
        // potential would be flat there, with no way out of it
        const uint_t start_element = map.find_element(start);
        if (map.is_free(start_element))
        {
            uint_t nearest = mesh::INVALID_ID;
            for (const uint_t node : mesh.element(start_element).nodes)
            {
                if (!hanging[node] &&
                    (nearest == mesh::INVALID_ID ||
                     distance(mesh.node(node), start) < distance(mesh.node(nearest), start)))
                {
                    nearest = node;
                }
            }
            laplace.fix_node(nearest, 1.0);
        }
    }
    // the goal's element at 0 last, also where it touches the start's element or an obstacle,
    // so the goal is never cut off
    hold(goal_element, 0.0);
    return laplace.solve();
}
} // namespace

HarmonicPotential::HarmonicPotential(const AdaptiveOccupancyMap &map, const Point &start,
                                     const Point &goal, Obstacles obstacles)
    : map_(map), start_(start), goal_(goal), obstacles_(obstacles),
      values_(solve(map, start, goal, obstacles))
{
}

real_t HarmonicPotential::value(const Point &p) const
{
    return fem::evaluate(map_.mesh(), values_, p);
}

HarmonicPotential::Point HarmonicPotential::gradient(const Point &p) const
{
    return fem::gradient(map_.mesh(), values_, p);
}

HarmonicPotential::Result HarmonicPotential::plan(const Parameters &parameters) const
{
    const Point &start = start_;
    Result result;
    result.path.push_back(start);
    if (!map_.is_free(start))
    {
        result.status = Status::NOT_FREE;
        return result;
    }
    const mesh::QuadMesh &mesh = map_.mesh();
    const uint_t goal_element = map_.find_element(goal_);

    Point p = start;
    const auto advance = [&](const Point &q)
    {
        result.length += distance(p, q);
        result.path.push_back(q);
        p = q;
    };
    for (;;)
    {
        // in the goal's element, or close to the goal: straight there if it is in sight
        if ((map_.find_element(p) == goal_element ||
             distance(p, goal_) <= parameters.goal_tolerance) &&
            map_.line_of_sight(p, goal_))
        {
            if (distance(p, goal_) > 0.0)
            {
                advance(goal_);
            }
            result.status = Status::REACHED;
            return result;
        }
        if (result.n_steps >= parameters.max_steps)
        {
            result.status = Status::MAX_STEPS;
            return result;
        }

        const Point g = gradient(p);
        const real_t norm = std::hypot(g[0], g[1]);
        const auto b = mesh.bounds(map_.find_element(p));
        const real_t width = b[1][0] - b[0][0];
        // flat: the potential changes across the element by no more than its rounding, so the
        // gradient has no direction to follow
        if (!std::isfinite(norm) || norm * width < FLAT)
        {
            result.status = Status::STUCK;
            return result;
        }
        // downhill, or, where that would leave the free elements, along the wall in the way: the
        // obstacles are made of axis-aligned elements, so along x or along y, the larger first.
        // Either still goes downhill. Each is tried at the full step and at shorter ones
        const Point down{-g[0] / norm, -g[1] / norm};
        const bool x_first = std::abs(down[0]) >= std::abs(down[1]);
        const std::array<Point, 3> directions{down,
                                              x_first ? Point{down[0], 0.0} : Point{0.0, down[1]},
                                              x_first ? Point{0.0, down[1]} : Point{down[0], 0.0}};
        const real_t full = parameters.step_fraction * width;
        bool moved = false;
        Point q = p;
        for (const Point &d : directions)
        {
            const real_t along = std::hypot(d[0], d[1]);
            if (moved || along < 1.0e-3)
            {
                continue; // a direction almost square to downhill hardly goes down
            }
            for (real_t step = full; step >= full / 256.0 && !moved; step *= 0.5)
            {
                q = {p[0] + step * d[0] / along, p[1] + step * d[1] / along};
                moved = map_.line_of_sight(p, q);
            }
        }
        if (!moved)
        {
            result.status = Status::STUCK;
            return result;
        }
        advance(q);
        ++result.n_steps;
    }
}

} // namespace planning
} // namespace bitsim
