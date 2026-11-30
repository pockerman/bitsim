#ifndef BITSIM_PLANNING_GRID_SEARCH_H
#define BITSIM_PLANNING_GRID_SEARCH_H

#include "bitsim/bitsim_types.h"
#include "bitsim/planning/a_star_search.h" // SearchResult
#include "bitsim/planning/occupancy_grid.h"

namespace bitsim
{
namespace planning
{

///
/// @ingroup bitsim_planning
/// @brief Breadth-first search on an occupancy grid.
///
/// Explores the grid outward from the start in rings of equal move count, so the path it finds
/// has the fewest moves to the goal. Every move counts the same, straight or diagonal, so the
/// path is not the shortest in metres, and the search fans out in every direction like
/// Dijkstra's. SearchResult::cost is the length of the path in metres, for comparison with the
/// other searches; SearchResult::n_expanded is how many cells were taken off the queue.
///
SearchResult<GridCell> bfs_grid(const OccupancyGrid &grid, const GridCell &start,
                                const GridCell &goal, bool diagonal = true);

///
/// @ingroup bitsim_planning
/// @brief Theta*: any-angle search on an occupancy grid.
///
/// Like A*, but each time it reaches a cell it checks whether that cell has a clear line of sight
/// to the parent of the cell it came from. If it does, the cell's parent is set to that
/// grandparent, so the path takes a straight shortcut at any angle instead of following the grid.
/// The path returned is a list of corner cells with a clear straight segment between each pair,
/// so it is shorter and smoother than the grid path of A*. The cost is the length in metres.
///
SearchResult<GridCell> theta_star_grid(const OccupancyGrid &grid, const GridCell &start,
                                       const GridCell &goal);

///
/// @ingroup bitsim_planning
/// @brief Whether the straight segment between the centres of cells a and b stays clear: every
/// cell the segment passes through is free, and it does not cut between two obstacles that meet
/// at a corner. Used by theta_star_grid, and for drawing an any-angle path
///
bool line_of_sight(const OccupancyGrid &grid, const GridCell &a, const GridCell &b);

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_GRID_SEARCH_H
