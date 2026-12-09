#include "bitsim/planning/adaptive_occupancy_map.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace bitsim
{
namespace planning
{

namespace
{
mesh::QuadMesh make_mesh(uint_t n_cols, uint_t n_rows, real_t root_size, real_t min_size, real_t x0,
                         real_t y0)
{
    if (n_cols == 0 || n_rows == 0 || !(root_size > 0.0) || !std::isfinite(root_size))
    {
        throw std::invalid_argument("AdaptiveOccupancyMap needs root elements, and a positive "
                                    "root size");
    }
    if (!(min_size > 0.0 && min_size <= root_size) ||
        root_size / min_size > std::ldexp(1.0, static_cast<int>(mesh::QuadMesh::MAX_LEVEL)))
    {
        throw std::invalid_argument("AdaptiveOccupancyMap: min_size must be in "
                                    "[root_size / 2^MAX_LEVEL, root_size]");
    }
    return mesh::QuadMesh::rectangle(n_cols, n_rows, root_size, root_size, {x0, y0});
}

// The distance from the point to the nearest point of the box
real_t distance_to_box(real_t x, real_t y, const std::array<mesh::Point, 2> &b)
{
    const real_t dx = std::max({b[0][0] - x, 0.0, x - b[1][0]});
    const real_t dy = std::max({b[0][1] - y, 0.0, y - b[1][1]});
    return std::hypot(dx, dy);
}
} // namespace

AdaptiveOccupancyMap::AdaptiveOccupancyMap(uint_t n_cols, uint_t n_rows, real_t root_size,
                                           real_t min_size, real_t x0, real_t y0)
    : mesh_(make_mesh(n_cols, n_rows, root_size, min_size, x0, y0)), min_size_(min_size),
      occupied_(mesh_, 0)
{
}

template <typename Overlaps, typename Covers>
void AdaptiveOccupancyMap::add_obstacle_(const Overlaps &overlaps, const Covers &covers)
{
    for (;;)
    {
        // an element the obstacle covers is occupied; one it only partly covers is split, or
        // occupied once it is min_size or smaller
        std::vector<uint_t> split;
        for (uint_t e = 0; e < mesh_.n_elements(); ++e)
        {
            if (occupied_[e])
            {
                continue;
            }
            const auto b = mesh_.bounds(e);
            if (!overlaps(b))
            {
                continue;
            }
            if (covers(b) || b[1][0] - b[0][0] <= min_size_)
            {
                occupied_[e] = 1;
            }
            else
            {
                split.push_back(e);
            }
        }
        if (split.empty())
        {
            return;
        }
        // the new elements take the occupancy of the ones they were split from, including those
        // split only to keep the mesh balanced
        occupied_ = occupied_.transfer(mesh_.refine(split));
    }
}

void AdaptiveOccupancyMap::add_rectangle(real_t x_min, real_t y_min, real_t x_max, real_t y_max)
{
    // the interiors overlap: a rectangle that only touches a side does not occupy the element
    add_obstacle_(
        [&](const std::array<Point, 2> &b)
        { return b[0][0] < x_max && b[1][0] > x_min && b[0][1] < y_max && b[1][1] > y_min; },
        [&](const std::array<Point, 2> &b)
        { return b[0][0] >= x_min && b[1][0] <= x_max && b[0][1] >= y_min && b[1][1] <= y_max; });
}

void AdaptiveOccupancyMap::add_circle(real_t x, real_t y, real_t radius)
{
    add_obstacle_([&](const std::array<Point, 2> &b) { return distance_to_box(x, y, b) < radius; },
                  [&](const std::array<Point, 2> &b)
                  {
                      // every corner is in the disc, and so, as a disc is convex, is the box
                      for (const real_t cx : {b[0][0], b[1][0]})
                      {
                          for (const real_t cy : {b[0][1], b[1][1]})
                          {
                              if (std::hypot(cx - x, cy - y) > radius)
                              {
                                  return false;
                              }
                          }
                      }
                      return true;
                  });
}

bool AdaptiveOccupancyMap::is_free(uint_t element) const noexcept
{
    return element < occupied_.size() && occupied_[element] == 0;
}

bool AdaptiveOccupancyMap::is_free(const Point &p) const noexcept
{
    return is_free(find_element(p));
}

std::vector<uint_t> AdaptiveOccupancyMap::neighbours(uint_t element) const
{
    std::vector<uint_t> result;
    for (const mesh::Side side :
         {mesh::Side::X_MIN, mesh::Side::X_MAX, mesh::Side::Y_MIN, mesh::Side::Y_MAX})
    {
        for (const uint_t n : mesh_.neighbours(element, side))
        {
            if (is_free(n))
            {
                result.push_back(n);
            }
        }
    }
    return result;
}

uint_t AdaptiveOccupancyMap::n_occupied() const
{
    return static_cast<uint_t>(std::count(occupied_.begin(), occupied_.end(), std::uint8_t{1}));
}

bool AdaptiveOccupancyMap::line_of_sight(const Point &a, const Point &b) const
{
    uint_t e = find_element(a);
    const uint_t last = find_element(b);
    if (!is_free(e) || !is_free(last))
    {
        return false;
    }

    const real_t dx = b[0] - a[0];
    const real_t dy = b[1] - a[1];
    const real_t length = std::hypot(dx, dy);
    // a small distance [m]: far less than the smallest element, far more than the rounding of
    // a coordinate
    const auto &o = mesh_.origin();
    const real_t extent = std::max({std::abs(o[0]) + mesh_.n_x() * mesh_.h_x(),
                                    std::abs(o[1]) + mesh_.n_y() * mesh_.h_y(), 1.0});
    const real_t eps = 1.0e-9 * extent;
    if (length <= eps)
    {
        return true;
    }
    const real_t sx = dx > 0.0 ? 1.0 : (dx < 0.0 ? -1.0 : 0.0);
    const real_t sy = dy > 0.0 ? 1.0 : (dy < 0.0 ? -1.0 : 0.0);
    const real_t inf = std::numeric_limits<real_t>::infinity();

    // walk the elements the segment crosses, from the side where it leaves one to the next
    real_t t = 0.0;
    for (uint_t guard = 0; guard <= 4 * mesh_.n_elements() + 4; ++guard)
    {
        if (e == last)
        {
            return true;
        }
        const auto box = mesh_.bounds(e);
        const real_t tx =
            dx > 0.0 ? (box[1][0] - a[0]) / dx : (dx < 0.0 ? (box[0][0] - a[0]) / dx : inf);
        const real_t ty =
            dy > 0.0 ? (box[1][1] - a[1]) / dy : (dy < 0.0 ? (box[0][1] - a[1]) / dy : inf);
        const real_t t_exit = std::max(std::min(tx, ty), t);
        if (t_exit >= 1.0)
        {
            return true; // b is on the side of e, and in the element across it, which is free
        }
        const Point exit{a[0] + t_exit * dx, a[1] + t_exit * dy};
        if (std::abs(tx - ty) * length <= eps)
        {
            // through a corner: the elements either side of it must be free too
            if (!is_free(find_element({exit[0] + sx * eps, exit[1] - sy * eps})) ||
                !is_free(find_element({exit[0] - sx * eps, exit[1] + sy * eps})))
            {
                return false;
            }
        }
        // step just past the side into the next element
        uint_t next = e;
        for (real_t step = eps / length; next == e && t_exit + step < 1.0; step *= 2.0)
        {
            t = t_exit + step;
            next = find_element({a[0] + t * dx, a[1] + t * dy});
        }
        if (next == e)
        {
            return true; // only b's side of e is left
        }
        if (!is_free(next))
        {
            return false;
        }
        e = next;
    }
    return false; // not reached: each step enters a new element
}

} // namespace planning
} // namespace bitsim
