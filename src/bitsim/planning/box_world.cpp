#include "bitsim/planning/box_world.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace bitsim
{
namespace planning
{

BoxWorld::BoxWorld(real_t width, real_t height, std::vector<Box> obstacles, real_t robot_radius,
                   const Point &start, const Point &goal)
    : width_(width), height_(height), obstacles_(std::move(obstacles)), robot_radius_(robot_radius),
      start_(start), goal_(goal)
{
    if (width_ <= 0.0 || height_ <= 0.0)
    {
        throw std::invalid_argument("BoxWorld: width and height must be positive");
    }
    if (robot_radius_ < 0.0)
    {
        throw std::invalid_argument("BoxWorld: robot_radius must not be negative");
    }
}

bool BoxWorld::is_free(const Point &p, real_t radius) const
{
    if (p[0] < radius || p[0] > width_ - radius || p[1] < radius || p[1] > height_ - radius)
    {
        return false;
    }
    for (const auto &b : obstacles_)
    {
        // the distance from p to the box, zero inside it
        const real_t dx = std::max({b.x0 - p[0], 0.0, p[0] - b.x1});
        const real_t dy = std::max({b.y0 - p[1], 0.0, p[1] - b.y1});
        if (std::hypot(dx, dy) < radius)
        {
            return false;
        }
    }
    return true;
}

OccupancyGrid BoxWorld::occupancy_grid(real_t cell_size, real_t margin) const
{
    OccupancyGrid grid(static_cast<uint_t>(width_ / cell_size),
                       static_cast<uint_t>(height_ / cell_size), cell_size);
    for (const auto &b : obstacles_)
    {
        grid.add_rectangle(b.x0 - margin, b.y0 - margin, b.x1 + margin, b.y1 + margin);
    }
    // the outer walls, grown inward by margin
    grid.add_rectangle(0.0, 0.0, width_, margin);
    grid.add_rectangle(0.0, height_ - margin, width_, height_);
    grid.add_rectangle(0.0, 0.0, margin, height_);
    grid.add_rectangle(width_ - margin, 0.0, width_, height_);
    return grid;
}

BoxWorld BoxWorld::warehouse()
{
    const std::vector<Box> obstacles{
        {1.5, 1.0, 2.0, 4.0}, // a shelf
        {3.5, 0.0, 3.7, 3.0}, // a wall, with a door above it
        {3.5, 3.8, 3.7, 5.0}, // the rest of the wall
        {5.0, 1.5, 6.5, 2.0}, // a shelf
        {5.5, 3.0, 6.0, 4.5}, // a shelf
    };
    return BoxWorld(8.0, 5.0, obstacles, 0.25, {0.5, 0.5}, {7.5, 4.5});
}

} // namespace planning
} // namespace bitsim
