#ifndef BITSIM_MESH_QUAD_MESH_H
#define BITSIM_MESH_QUAD_MESH_H

#include "bitsim/bitsim_types.h"

#include <array>
#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

namespace bitsim
{
namespace mesh
{

/// @ingroup bitsim_mesh
/// @brief A point of the plane, (x, y) [m]
using Point = std::array<real_t, 2>;

/// @ingroup bitsim_mesh
/// @brief The id of no node or element
inline constexpr uint_t INVALID_ID = std::numeric_limits<uint_t>::max();

///
/// @ingroup bitsim_mesh
/// @brief A cell of a structured array: its column, along x, and its row, along y. The
/// coordinates may be negative or past the end, for a cell outside the array
///
struct CellIndex
{
    int_t col{0};
    int_t row{0};

    bool operator==(const CellIndex &other) const noexcept
    {
        return col == other.col && row == other.row;
    }

    bool operator!=(const CellIndex &other) const noexcept { return !(*this == other); }
};

///
/// @ingroup bitsim_mesh
/// @brief The four sides of a quadrilateral element, which are parallel to the axes
///
enum class Side : uint_t
{
    X_MIN = 0, ///< the side at the smallest x
    X_MAX = 1, ///< the side at the largest x
    Y_MIN = 2, ///< the side at the smallest y
    Y_MAX = 3  ///< the side at the largest y
};

///
/// @ingroup bitsim_mesh
/// @brief A quadrilateral element of a QuadMesh
///
struct QuadElement
{
    /// The ids of its nodes, counter-clockwise from the corner at the smallest x and y
    std::array<uint_t, 4> nodes{INVALID_ID, INVALID_ID, INVALID_ID, INVALID_ID};

    /// The root element it is, or descends from by refinement
    CellIndex root;

    /// How many times its root was split to make it: 0 for a root
    uint_t level{0};
};

/**
 * @class QuadMesh
 * @ingroup bitsim_mesh
 * @brief A rectangle of the plane cut into quadrilateral elements with axis-aligned sides.
 *
 * The rectangle is a structured array of n_x by n_y root elements, each h_x wide and h_y high.
 * Root (0, 0) has its lower left corner at the origin; columns grow with x and rows with y. Each
 * root will be the root of a quadtree once elements can be refined locally, so the mesh is
 * finer where it needs to be, such as around obstacles. For now every element is a root, and
 * element (col, row) has the id row * n_x + col.
 *
 * The nodes are the corners of the elements: node (i, j), for i in [0, n_x] and j in [0, n_y],
 * has the id j * (n_x + 1) + i.
 */
class QuadMesh
{
  public:
    ///
    /// @brief A rectangle of n_x by n_y elements, each h_x by h_y, with its lower left corner at
    /// origin
    ///
    static QuadMesh rectangle(uint_t n_x, uint_t n_y, real_t h_x, real_t h_y,
                              const Point &origin = {0.0, 0.0});

    uint_t n_nodes() const noexcept { return static_cast<uint_t>(nodes_.size()); }
    uint_t n_elements() const noexcept { return static_cast<uint_t>(elements_.size()); }

    const Point &node(uint_t id) const { return nodes_.at(id); }
    const QuadElement &element(uint_t id) const { return elements_.at(id); }

    ///
    /// @brief The corners of an element at the smallest and at the largest x and y [m]
    ///
    std::array<Point, 2> bounds(uint_t id) const;

    ///
    /// @brief The centre of an element [m]
    ///
    Point centre(uint_t id) const;

    ///
    /// @brief The elements across one side of an element, in order of increasing x or y along
    /// the side. Empty on the boundary of the mesh
    ///
    std::vector<uint_t> neighbours(uint_t id, Side side) const;

    ///
    /// @brief The element that contains the point, or INVALID_ID if the point is outside the
    /// mesh. An element contains its sides at the smallest x and y, and the elements on the
    /// boundary at the largest x or y also contain that side, so every point of the closed
    /// rectangle is in exactly one element
    ///
    uint_t find_element(const Point &p) const noexcept;

    /// @name The structured array of root elements
    /// @{
    uint_t n_x() const noexcept { return n_x_; }
    uint_t n_y() const noexcept { return n_y_; }
    real_t h_x() const noexcept { return h_x_; }
    real_t h_y() const noexcept { return h_y_; }
    const Point &origin() const noexcept { return origin_; }

    /// Whether the root is in the array
    bool in_bounds(const CellIndex &root) const noexcept;

    ///
    /// @brief The root whose cell contains the point: the cell [x0, x0 + h_x) x [y0, y0 + h_y).
    /// It is outside the array when the point is outside the mesh, or on its sides at the
    /// largest x or y
    ///
    CellIndex root_index(const Point &p) const noexcept;

    ///
    /// @brief The centre of a root's cell [m], also for a root outside the array
    ///
    Point root_centre(const CellIndex &root) const noexcept;

    ///
    /// @brief The id of the element that is the root. Throws std::out_of_range for a root
    /// outside the array
    ///
    uint_t root_element(const CellIndex &root) const;
    /// @}

  private:
    QuadMesh() = default;

    std::size_t root_offset_(const CellIndex &root) const noexcept;

    uint_t n_x_{0};
    uint_t n_y_{0};
    real_t h_x_{0.0};
    real_t h_y_{0.0};
    Point origin_{0.0, 0.0};
    std::vector<Point> nodes_;
    std::vector<QuadElement> elements_;
    // the element that is each root, indexed row * n_x + col
    std::vector<uint_t> root_elements_;
};

} // namespace mesh
} // namespace bitsim

/// \cond
// So that a CellIndex can be the key of an std::unordered_map, as in a_star
template <> struct std::hash<bitsim::mesh::CellIndex>
{
    std::size_t operator()(const bitsim::mesh::CellIndex &c) const noexcept
    {
        return std::hash<long long>()((static_cast<long long>(c.col) << 32) ^
                                      static_cast<long long>(c.row & 0xffffffff));
    }
};
/// \endcond

#endif // BITSIM_MESH_QUAD_MESH_H
