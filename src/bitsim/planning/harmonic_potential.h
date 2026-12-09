#ifndef BITSIM_PLANNING_HARMONIC_POTENTIAL_H
#define BITSIM_PLANNING_HARMONIC_POTENTIAL_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/node_field.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/planning/adaptive_occupancy_map.h"

#include <vector>

namespace bitsim
{
namespace planning
{

/**
 * @class HarmonicPotential
 * @ingroup bitsim_planning
 * @brief A potential with no local minima, from Laplace's equation on an AdaptiveOccupancyMap,
 * and a planner that rolls down it from a start to a goal.
 *
 * The potential \f$\phi\f$ is harmonic, \f$\nabla^2 \phi = 0\f$, in the free space, with
 * \f$\phi = 0\f$ at the goal. A harmonic function has its extremes only on the boundary of the
 * region it is harmonic on, never inside it, so from the start the potential falls all the way to
 * the goal: the planner cannot be trapped in a local minimum, as PotentialField can. The
 * obstacles are one of two kinds of boundary:
 *
 * - Obstacles::INSULATED, the default: no flux crosses them, \f$\partial\phi/\partial n = 0\f$,
 *   and \f$\phi = 1\f$ at the start. The potential is that of a current flowing through a plate
 *   cut to the shape of the free space, from the start to the goal: it falls steadily along the
 *   way, and the path follows the flow round the obstacles (Connolly and Grupen, The applications
 *   of harmonic functions to robotics, 1993).
 * - Obstacles::HELD: \f$\phi = 1\f$ on every obstacle (Connolly, Burns and Weiss, Path planning
 *   using Laplace's equation, 1990). The one potential serves every start, but away from the goal
 *   it differs from 1 by an amount that falls exponentially with the distance, through doors and
 *   along corridors especially. In double precision it can become exactly 1, with no gradient to
 *   follow, and plan() then stops: it suits open spaces.
 *
 * The potential is solved for with the bilinear finite elements of fem::PoissonProblem on the
 * map's mesh, its sides insulated. The nodes of the goal's element are held at 0. With held
 * obstacles the nodes of the occupied elements are held at 1; with insulated ones the corner of
 * the start's element nearest the start is, and the occupied elements conduct a millionth as well
 * as the free ones.
 *
 * plan() follows \f$-\nabla\phi\f$ from the start, in steps of a fraction of the size of the
 * element it is in, so the steps are short where the mesh is fine, near obstacles, and long
 * across open floor. Every step is checked with AdaptiveOccupancyMap::line_of_sight(), so the
 * path stays in free elements. Where the step downhill would leave them, the planner slides along
 * the wall in the way instead, along x or y, as the obstacles are made of axis-aligned elements:
 * the bilinear potential's gradient points a little into an insulated wall, where the exact one
 * runs along it.
 *
 * Needs the finite elements, ENABLE_FEM. The map must outlive the potential.
 */
class HarmonicPotential
{
  public:
    using Point = mesh::Point;

    /// What the obstacles are to the potential
    enum class Obstacles
    {
        INSULATED, ///< no flux crosses them, and the start is held at 1
        HELD       ///< they are held at 1
    };

    struct Parameters
    {
        real_t step_fraction{0.25};  ///< a step is this fraction of the width of its element
        real_t goal_tolerance{0.05}; ///< close enough to the goal to go straight to it [m]
        uint_t max_steps{10000};     ///< steps before giving up
    };

    enum class Status
    {
        REACHED,   ///< at the goal
        STUCK,     ///< the potential is flat, to within rounding, or a step would leave the free
                   ///< elements
        MAX_STEPS, ///< out of steps
        NOT_FREE   ///< the start is not in a free element
    };

    struct Result
    {
        Status status{Status::NOT_FREE};
        std::vector<Point> path; ///< every point the robot visited, the start first
        real_t length{0.0};      ///< of the path [m]
        uint_t n_steps{0};       ///< steps down the gradient
    };

    ///
    /// @brief Solve for the potential from the start to the goal. Throws std::invalid_argument
    /// if the goal is not in a free element; a start that is not gives a plan() that is NOT_FREE
    ///
    HarmonicPotential(const AdaptiveOccupancyMap &map, const Point &start, const Point &goal,
                      Obstacles obstacles = Obstacles::INSULATED);

    const Point &start() const noexcept { return start_; }
    const Point &goal() const noexcept { return goal_; }
    Obstacles obstacles() const noexcept { return obstacles_; }

    /// The potential at the point: 1 at the start or on the obstacles, 0 at the goal; NaN
    /// outside the map
    real_t value(const Point &p) const;

    /// The gradient of the potential at the point; NaN outside the map
    Point gradient(const Point &p) const;

    /// The potential at each node of the map's mesh
    const mesh::NodeField<real_t> &values() const noexcept { return values_; }

    ///
    /// @brief Roll down the potential from the start to the goal
    ///
    Result plan(const Parameters &parameters) const;
    Result plan() const { return plan(Parameters{}); }

  private:
    const AdaptiveOccupancyMap &map_;
    Point start_;
    Point goal_;
    Obstacles obstacles_;
    mesh::NodeField<real_t> values_;
};

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_HARMONIC_POTENTIAL_H
