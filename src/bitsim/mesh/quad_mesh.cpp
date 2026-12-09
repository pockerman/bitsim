#include "bitsim/mesh/quad_mesh.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace mesh
{

QuadMesh QuadMesh::rectangle(uint_t n_x, uint_t n_y, real_t h_x, real_t h_y, const Point &origin)
{
    if (n_x == 0 || n_y == 0)
    {
        throw std::invalid_argument("QuadMesh::rectangle needs at least one element each way");
    }
    if (!(h_x > 0.0 && h_y > 0.0 && std::isfinite(h_x) && std::isfinite(h_y)))
    {
        throw std::invalid_argument("QuadMesh::rectangle needs a positive, finite element size");
    }
    if (!std::isfinite(origin[0]) || !std::isfinite(origin[1]))
    {
        throw std::invalid_argument("QuadMesh::rectangle needs a finite origin");
    }

    QuadMesh mesh;
    mesh.n_x_ = n_x;
    mesh.n_y_ = n_y;
    mesh.h_x_ = h_x;
    mesh.h_y_ = h_y;
    mesh.origin_ = origin;

    const std::size_t n_node_cols = static_cast<std::size_t>(n_x) + 1;
    mesh.nodes_.reserve(n_node_cols * (static_cast<std::size_t>(n_y) + 1));
    for (uint_t j = 0; j <= n_y; ++j)
    {
        for (uint_t i = 0; i <= n_x; ++i)
        {
            mesh.nodes_.push_back({origin[0] + i * h_x, origin[1] + j * h_y});
        }
    }

    const std::size_t n_roots = static_cast<std::size_t>(n_x) * n_y;
    mesh.elements_.reserve(n_roots);
    mesh.root_elements_.reserve(n_roots);
    for (uint_t j = 0; j < n_y; ++j)
    {
        for (uint_t i = 0; i < n_x; ++i)
        {
            const auto node_id = [&](uint_t ni, uint_t nj)
            { return static_cast<uint_t>(nj * n_node_cols + ni); };

            QuadElement e;
            e.nodes = {node_id(i, j), node_id(i + 1, j), node_id(i + 1, j + 1), node_id(i, j + 1)};
            e.root = {static_cast<int_t>(i), static_cast<int_t>(j)};
            e.level = 0;
            mesh.root_elements_.push_back(static_cast<uint_t>(mesh.elements_.size()));
            mesh.elements_.push_back(e);
        }
    }
    return mesh;
}

std::array<Point, 2> QuadMesh::bounds(uint_t id) const
{
    const QuadElement &e = element(id);
    return {nodes_[e.nodes[0]], nodes_[e.nodes[2]]};
}

Point QuadMesh::centre(uint_t id) const
{
    // every element is a root for now. The centre is computed as root_centre does, not as the
    // mean of the corners, which can round differently, so the two always agree
    return root_centre(element(id).root);
}

std::vector<uint_t> QuadMesh::neighbours(uint_t id, Side side) const
{
    // every element is a root for now, so the neighbour across a side is the next root
    CellIndex next = element(id).root;
    switch (side)
    {
    case Side::X_MIN:
        --next.col;
        break;
    case Side::X_MAX:
        ++next.col;
        break;
    case Side::Y_MIN:
        --next.row;
        break;
    case Side::Y_MAX:
        ++next.row;
        break;
    }
    if (!in_bounds(next))
    {
        return {};
    }
    return {root_elements_[root_offset_(next)]};
}

uint_t QuadMesh::find_element(const Point &p) const noexcept
{
    const real_t x_max = origin_[0] + n_x_ * h_x_;
    const real_t y_max = origin_[1] + n_y_ * h_y_;
    if (!(p[0] >= origin_[0] && p[0] <= x_max && p[1] >= origin_[1] && p[1] <= y_max))
    {
        return INVALID_ID; // also for a coordinate that is NaN
    }
    CellIndex root = root_index(p);
    // the sides at the largest x and y belong to the last elements, and rounding may put a point
    // just inside them one cell past the end
    root.col = std::min(root.col, static_cast<int_t>(n_x_) - 1);
    root.row = std::min(root.row, static_cast<int_t>(n_y_) - 1);
    root.col = std::max(root.col, int_t{0});
    root.row = std::max(root.row, int_t{0});
    return root_elements_[root_offset_(root)];
}

bool QuadMesh::in_bounds(const CellIndex &root) const noexcept
{
    return root.col >= 0 && root.row >= 0 && static_cast<uint_t>(root.col) < n_x_ &&
           static_cast<uint_t>(root.row) < n_y_;
}

CellIndex QuadMesh::root_index(const Point &p) const noexcept
{
    return {static_cast<int_t>(std::floor((p[0] - origin_[0]) / h_x_)),
            static_cast<int_t>(std::floor((p[1] - origin_[1]) / h_y_))};
}

Point QuadMesh::root_centre(const CellIndex &root) const noexcept
{
    return {origin_[0] + (root.col + 0.5) * h_x_, origin_[1] + (root.row + 0.5) * h_y_};
}

uint_t QuadMesh::root_element(const CellIndex &root) const
{
    if (!in_bounds(root))
    {
        throw std::out_of_range("QuadMesh: the root is not in the mesh");
    }
    return root_elements_[root_offset_(root)];
}

std::size_t QuadMesh::root_offset_(const CellIndex &root) const noexcept
{
    return static_cast<std::size_t>(root.row) * n_x_ + static_cast<std::size_t>(root.col);
}

} // namespace mesh
} // namespace bitsim
