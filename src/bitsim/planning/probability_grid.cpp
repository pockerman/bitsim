#include "bitsim/planning/probability_grid.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace bitsim
{
namespace planning
{

namespace
{
real_t to_log_odds(real_t p) { return std::log(p / (1.0 - p)); }
} // namespace

ProbabilityGrid::ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0,
                                 real_t y0)
    : ProbabilityGrid(n_cols, n_rows, cell_size, x0, y0, Parameters{})
{
}

ProbabilityGrid::ProbabilityGrid(uint_t n_cols, uint_t n_rows, real_t cell_size, real_t x0,
                                 real_t y0, const Parameters &parameters)
    : n_cols_(n_cols), n_rows_(n_rows), cell_size_(cell_size), x0_(x0), y0_(y0),
      l_hit_(to_log_odds(parameters.p_hit)), l_miss_(to_log_odds(parameters.p_miss)),
      l_min_(to_log_odds(parameters.p_min)), l_max_(to_log_odds(parameters.p_max)),
      log_odds_(static_cast<std::size_t>(n_cols) * n_rows, 0.0)
{
    if (n_cols == 0 || n_rows == 0 || cell_size <= 0.0)
    {
        throw std::invalid_argument("ProbabilityGrid needs cells, and a positive cell size");
    }
    if (!(parameters.p_hit > 0.5 && parameters.p_miss < 0.5 && parameters.p_min > 0.0 &&
          parameters.p_max < 1.0 && parameters.p_min < parameters.p_max))
    {
        throw std::invalid_argument("ProbabilityGrid: need 0 < p_min < p_miss < 0.5 < p_hit, "
                                    "p_max < 1");
    }
}

bool ProbabilityGrid::in_bounds(const GridCell &c) const noexcept
{
    return c.col >= 0 && c.row >= 0 && static_cast<uint_t>(c.col) < n_cols_ &&
           static_cast<uint_t>(c.row) < n_rows_;
}

std::size_t ProbabilityGrid::index_(const GridCell &c) const noexcept
{
    return static_cast<std::size_t>(c.row) * n_cols_ + static_cast<std::size_t>(c.col);
}

GridCell ProbabilityGrid::to_cell(real_t x, real_t y) const noexcept
{
    return {static_cast<int_t>(std::floor((x - x0_) / cell_size_)),
            static_cast<int_t>(std::floor((y - y0_) / cell_size_))};
}

std::array<real_t, 2> ProbabilityGrid::to_world(const GridCell &c) const noexcept
{
    return {x0_ + (c.col + 0.5) * cell_size_, y0_ + (c.row + 0.5) * cell_size_};
}

real_t ProbabilityGrid::probability(const GridCell &c) const noexcept
{
    if (!in_bounds(c))
    {
        return 0.5;
    }
    const real_t l = log_odds_[index_(c)];
    return 1.0 - 1.0 / (1.0 + std::exp(l));
}

bool ProbabilityGrid::is_known(const GridCell &c) const noexcept
{
    return in_bounds(c) && log_odds_[index_(c)] != 0.0;
}

void ProbabilityGrid::update_(const GridCell &c, real_t delta_log_odds)
{
    if (!in_bounds(c))
    {
        return;
    }
    real_t &l = log_odds_[index_(c)];
    l = std::clamp(l + delta_log_odds, l_min_, l_max_);
}

void ProbabilityGrid::integrate_beam(const Point &origin, const Point &endpoint, bool hit)
{
    const GridCell a = to_cell(origin[0], origin[1]);
    const GridCell b = to_cell(endpoint[0], endpoint[1]);

    // walk every cell the beam passes through, from a to b (a supercover line)
    int_t x = a.col;
    int_t y = a.row;
    const int_t dx = std::abs(b.col - a.col);
    const int_t dy = std::abs(b.row - a.row);
    const int_t x_inc = b.col > a.col ? 1 : -1;
    const int_t y_inc = b.row > a.row ? 1 : -1;
    int_t error = dx - dy;
    int_t n = 1 + dx + dy;

    for (; n > 0; --n)
    {
        const bool at_end = (x == b.col && y == b.row);
        // the cells along the beam are free; the final cell is occupied only if the beam hit
        update_({x, y}, at_end && hit ? l_hit_ : l_miss_);
        if (at_end)
        {
            break;
        }
        if (error > 0)
        {
            x += x_inc;
            error -= 2 * dy;
        }
        else if (error < 0)
        {
            y += y_inc;
            error += 2 * dx;
        }
        else
        {
            x += x_inc;
            y += y_inc;
            error += 2 * dx - 2 * dy;
            --n;
        }
    }
}

void ProbabilityGrid::integrate_scan(const std::array<real_t, 3> &pose,
                                     const std::vector<real_t> &bearings,
                                     const std::vector<real_t> &ranges, real_t max_range)
{
    const Point origin{pose[0], pose[1]};
    const std::size_t n = std::min(bearings.size(), ranges.size());
    for (std::size_t i = 0; i < n; ++i)
    {
        const real_t range = ranges[i];
        const bool hit = std::isfinite(range) && range < max_range;
        const real_t reach = hit ? range : max_range;
        const real_t angle = pose[2] + bearings[i];
        const Point endpoint{origin[0] + reach * std::cos(angle),
                             origin[1] + reach * std::sin(angle)};
        integrate_beam(origin, endpoint, hit);
    }
}

OccupancyGrid ProbabilityGrid::to_occupancy_grid(real_t occupied_threshold,
                                                 bool unknown_is_occupied) const
{
    OccupancyGrid grid(n_cols_, n_rows_, cell_size_, x0_, y0_);
    for (uint_t row = 0; row < n_rows_; ++row)
    {
        for (uint_t col = 0; col < n_cols_; ++col)
        {
            const GridCell c{static_cast<int_t>(col), static_cast<int_t>(row)};
            const bool occupied =
                is_known(c) ? probability(c) >= occupied_threshold : unknown_is_occupied;
            if (occupied)
            {
                grid.set_occupied(c);
            }
        }
    }
    return grid;
}

} // namespace planning
} // namespace bitsim
