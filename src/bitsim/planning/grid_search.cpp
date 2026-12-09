#include "bitsim/planning/grid_search.h"

#include "bitsim/mesh/supercover.h"

#include <algorithm>
#include <cmath>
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
    // Every cell the segment from a to b passes through must be free. Where the segment crosses
    // exactly through a shared corner, both cells that touch the corner must be free as well, so
    // the line never slips between two obstacles.
    return mesh::supercover(
        a, b, [&](const GridCell &c) { return grid.is_free(c); },
        [&](const GridCell &c1, const GridCell &c2)
        { return grid.is_free(c1) && grid.is_free(c2); });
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
