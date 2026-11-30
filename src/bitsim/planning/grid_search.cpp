#include "bitsim/planning/grid_search.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace bitsim
{
namespace planning
{

namespace
{

// The distance between two cell centres [m]
real_t cell_distance(const OccupancyGrid &grid, const GridCell &a, const GridCell &b)
{
    return grid.cell_size() *
           std::hypot(static_cast<real_t>(a.col - b.col), static_cast<real_t>(a.row - b.row));
}

// The length of a path through cell centres [m]
real_t path_length(const OccupancyGrid &grid, const std::vector<GridCell> &path)
{
    real_t length = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i)
    {
        length += cell_distance(grid, path[i - 1], path[i]);
    }
    return length;
}

} // namespace

bool line_of_sight(const OccupancyGrid &grid, const GridCell &a, const GridCell &b)
{
    // Walk every cell the segment from a to b passes through (a supercover line) and require each
    // one to be free. Where the segment crosses exactly through a shared corner, both cells that
    // touch the corner must be free as well, so the line never slips between two obstacles.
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
        if (!grid.is_free({x, y}))
        {
            return false;
        }
        if (x == b.col && y == b.row)
        {
            break; // reached the end; do not step past it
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
            // straight through the corner: the two cells either side must be free too
            if (!grid.is_free({x + x_inc, y}) || !grid.is_free({x, y + y_inc}))
            {
                return false;
            }
            x += x_inc;
            y += y_inc;
            error += 2 * dx - 2 * dy;
            --n; // this step crossed both a column and a row
        }
    }
    return true;
}

SearchResult<GridCell> bfs_grid(const OccupancyGrid &grid, const GridCell &start,
                                const GridCell &goal, bool diagonal)
{
    SearchResult<GridCell> result;
    if (!grid.is_free(start) || !grid.is_free(goal))
    {
        return result;
    }

    std::queue<GridCell> frontier;
    std::unordered_map<GridCell, GridCell> came_from;
    frontier.push(start);
    came_from[start] = start;

    while (!frontier.empty())
    {
        const GridCell current = frontier.front();
        frontier.pop();
        ++result.n_expanded;

        if (current == goal)
        {
            result.found = true;
            for (GridCell c = goal;; c = came_from.at(c))
            {
                result.path.push_back(c);
                if (c == start)
                {
                    break;
                }
            }
            std::reverse(result.path.begin(), result.path.end());
            result.cost = path_length(grid, result.path);
            return result;
        }

        for (const GridCell &next : grid.neighbours(current, diagonal))
        {
            if (came_from.find(next) == came_from.end())
            {
                came_from[next] = current;
                frontier.push(next);
            }
        }
    }
    return result;
}

SearchResult<GridCell> theta_star_grid(const OccupancyGrid &grid, const GridCell &start,
                                       const GridCell &goal)
{
    SearchResult<GridCell> result;
    if (!grid.is_free(start) || !grid.is_free(goal))
    {
        return result;
    }

    struct Open
    {
        real_t f;
        real_t g;
        GridCell node;
        bool operator>(const Open &other) const { return f > other.f; }
    };

    std::priority_queue<Open, std::vector<Open>, std::greater<Open>> open;
    std::unordered_map<GridCell, real_t> g;
    std::unordered_map<GridCell, GridCell> parent;
    std::unordered_set<GridCell> closed;

    g[start] = 0.0;
    parent[start] = start;
    open.push({cell_distance(grid, start, goal), 0.0, start});

    while (!open.empty())
    {
        const Open current = open.top();
        open.pop();
        if (closed.count(current.node) || current.g > g[current.node])
        {
            continue;
        }
        closed.insert(current.node);
        ++result.n_expanded;

        if (current.node == goal)
        {
            result.found = true;
            result.cost = current.g;
            for (GridCell c = goal;; c = parent.at(c))
            {
                result.path.push_back(c);
                if (c == start)
                {
                    break;
                }
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }

        const GridCell grandparent = parent.at(current.node);
        for (const GridCell &next : grid.neighbours(current.node, true))
        {
            if (closed.count(next))
            {
                continue;
            }
            // path 2: straight from the grandparent if it is in sight, else path 1 from the cell
            GridCell from = current.node;
            if (line_of_sight(grid, grandparent, next))
            {
                from = grandparent;
            }
            const real_t tentative = g.at(from) + cell_distance(grid, from, next);
            const auto known = g.find(next);
            if (known == g.end() || tentative < known->second)
            {
                g[next] = tentative;
                parent.insert_or_assign(next, from);
                open.push({tentative + cell_distance(grid, next, goal), tentative, next});
            }
        }
    }
    return result;
}

} // namespace planning
} // namespace bitsim
