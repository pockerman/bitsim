#ifndef BITSIM_PLANNING_ADAPTIVE_OCCUPANCY_MAP_H
#define BITSIM_PLANNING_ADAPTIVE_OCCUPANCY_MAP_H

#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/element_field.h"
#include "bitsim/mesh/quad_mesh.h"

#include <cstdint>
#include <vector>

namespace bitsim
{
namespace planning
{

/**
 * @class AdaptiveOccupancyMap
 * @ingroup bitsim_planning
 * @brief A map of free and occupied space on a mesh that is fine only near the obstacles.
 *
 * The map is a rectangle of n_cols by n_rows square root elements, each root_size wide, on a
 * mesh::QuadMesh. Adding an obstacle refines just the elements that its boundary passes
 * through, splitting each into four until it is min_size or smaller. So the open floor stays a
 * few large elements, and the mesh is fine only where it has to resolve an obstacle.
 *
 * An element is occupied when an obstacle covers it entirely, or covers any part of it once it
 * is min_size or smaller. Occupancy is conservative: every point of a free element is clear of
 * every obstacle, so a path through free elements never enters one. Obstacles that only touch
 * an element along its sides do not occupy it. To keep a robot of radius r clear of the
 * obstacles, grow them by r when adding them, as with OccupancyGrid.
 *
 * A planner moves from an element to the free elements across its sides: see a_star_mesh(),
 * bfs_mesh() and theta_star_mesh().
 */
class AdaptiveOccupancyMap
{
  public:
    using Point = mesh::Point;

    ///
    /// @param n_cols The number of root elements along x
    /// @param n_rows The number of root elements along y
    /// @param root_size The side of a root element [m]
    /// @param min_size Elements are split until they are this size or smaller where an obstacle
    /// boundary passes through them [m]. At most root_size, and at least root_size divided by
    /// 2 to the power mesh::QuadMesh::MAX_LEVEL
    /// @param x0 The x of the lower left corner of the map [m]
    /// @param y0 The y of the lower left corner of the map [m]
    ///
    AdaptiveOccupancyMap(uint_t n_cols, uint_t n_rows, real_t root_size, real_t min_size,
                         real_t x0 = 0.0, real_t y0 = 0.0);

    const mesh::QuadMesh &mesh() const noexcept { return mesh_; }
    real_t min_size() const noexcept { return min_size_; }

    ///
    /// @brief Add the rectangle [x_min, x_max] x [y_min, y_max] as an obstacle
    ///
    void add_rectangle(real_t x_min, real_t y_min, real_t x_max, real_t y_max);

    ///
    /// @brief Add the disc of the radius around (x, y) as an obstacle
    ///
    void add_circle(real_t x, real_t y, real_t radius);

    ///
    /// @brief Whether the element is free. False for an id that is not an element
    ///
    bool is_free(uint_t element) const noexcept;

    ///
    /// @brief Whether the point is in the map and in a free element
    ///
    bool is_free(const Point &p) const noexcept;

    ///
    /// @brief The element that contains the point, or mesh::INVALID_ID outside the map
    ///
    uint_t find_element(const Point &p) const noexcept { return mesh_.find_element(p); }

    ///
    /// @brief The free elements across the sides of an element, the moves a planner can make
    ///
    std::vector<uint_t> neighbours(uint_t element) const;

    ///
    /// @brief The number of occupied elements
    ///
    uint_t n_occupied() const;

    ///
    /// @brief Whether the straight segment from a to b stays in free elements. A segment that
    /// passes exactly through a corner where elements meet also needs the elements on either
    /// side of the corner to be free, so it never slips between two obstacles
    ///
    bool line_of_sight(const Point &a, const Point &b) const;

  private:
    template <typename Overlaps, typename Covers>
    void add_obstacle_(const Overlaps &overlaps, const Covers &covers);

    mesh::QuadMesh mesh_;
    real_t min_size_;
    // 1 where occupied
    mesh::ElementField<std::uint8_t> occupied_;
};

} // namespace planning
} // namespace bitsim

#endif // BITSIM_PLANNING_ADAPTIVE_OCCUPANCY_MAP_H
