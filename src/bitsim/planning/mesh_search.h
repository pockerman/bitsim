#ifndef BITSIM_PLANNING_MESH_SEARCH_H
#define BITSIM_PLANNING_MESH_SEARCH_H

#include "bitsim/bitsim_types.h"
#include "bitsim/planning/adaptive_occupancy_map.h"

#include <vector>

namespace bitsim
{
namespace planning
{

///
/// @ingroup bitsim_planning
/// @brief What a search on an AdaptiveOccupancyMap found
///
struct MeshPath
{
    bool found{false}; ///< whether the goal was reached

    ///
    /// The elements of the path, from the one with the start to the one with the goal: every
    /// element it passes through for A* and breadth-first search, the elements it turns in for
    /// Theta*. Empty if not found
    ///
    std::vector<uint_t> elements;

    ///
    /// The path itself: the start, the centres of the elements, and the goal. Where the start
    /// or the goal can see the next point directly, the centre of its own element is left out
    ///
    std::vector<mesh::Point> points;

    real_t length{0.0};   ///< the length of points [m]
    uint_t n_expanded{0}; ///< how many elements the search took off its open list
};

///
/// @ingroup bitsim_planning
/// @brief A* from start to goal on an AdaptiveOccupancyMap.
///
/// The search moves from an element to the free elements across its sides. The cost of a move
/// is the distance between the element centres, and the heuristic, the straight-line distance
/// to the centre of the goal's element, never guesses too high, so with a weight of 1 the path
/// through the centres is a shortest one. Large elements make the search cheap across open
/// floor; the small ones near obstacles resolve the gaps between them.
///
/// @param map The map to search
/// @param start Where to start [m]. Not found if it is not in a free element
/// @param goal Where to go [m]. Not found if it is not in a free element
/// @param weight The weight of the heuristic, as for a_star()
///
MeshPath a_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                     const mesh::Point &goal, real_t weight = 1.0);

///
/// @ingroup bitsim_planning
/// @brief Breadth-first search on an AdaptiveOccupancyMap: the path with the fewest moves across
/// sides of elements, whatever their size
///
MeshPath bfs_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                  const mesh::Point &goal);

///
/// @ingroup bitsim_planning
/// @brief Theta*, any-angle search, on an AdaptiveOccupancyMap.
///
/// Like a_star_mesh(), but each time it reaches an element it checks with
/// AdaptiveOccupancyMap::line_of_sight() whether the element's centre can see the centre of
/// the parent of the element it came from, and if it can links the two directly. The path
/// leaves the centres of the elements in between and goes straight, at any angle.
///
MeshPath theta_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                         const mesh::Point &goal);

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_MESH_SEARCH_H
