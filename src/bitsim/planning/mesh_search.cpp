#include "bitsim/planning/mesh_search.h"

#include "bitsim/planning/a_star_search.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace bitsim
{
namespace planning
{

namespace
{
using mesh::Point;

real_t distance(const Point &a, const Point &b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }

// The path from the elements: the start, their centres and the goal, with the centre of the
// start's or the goal's element left out where the end can see past it
MeshPath make_path(const AdaptiveOccupancyMap &map, const Point &start, const Point &goal,
                   std::vector<uint_t> elements, uint_t n_expanded)
{
    MeshPath path;
    path.found = true;
    path.n_expanded = n_expanded;
    path.elements = std::move(elements);

    std::vector<Point> centres;
    for (const uint_t e : path.elements)
    {
        centres.push_back(map.mesh().centre(e));
    }
    // each segment is safe as it is: from an end to the centre of its own element inside that
    // element, and between centres across a side or, for Theta*, checked for line of sight.
    // The shortcuts are checked too
    std::size_t first = 0;
    std::size_t end = centres.size();
    if (map.line_of_sight(start, end > 1 ? centres[1] : goal))
    {
        first = 1;
    }
    if (end > first && map.line_of_sight(end - 1 > first ? centres[end - 2] : start, goal))
    {
        end -= 1;
    }
    path.points.push_back(start);
    path.points.insert(path.points.end(), centres.begin() + first, centres.begin() + end);
    path.points.push_back(goal);
    for (std::size_t i = 1; i < path.points.size(); ++i)
    {
        path.length += distance(path.points[i - 1], path.points[i]);
    }
    return path;
}

// The elements from start to goal, following came_from back from the goal
std::vector<uint_t> trace(const std::unordered_map<uint_t, uint_t> &came_from, uint_t start,
                          uint_t goal)
{
    std::vector<uint_t> elements;
    for (uint_t e = goal;; e = came_from.at(e))
    {
        elements.push_back(e);
        if (e == start)
        {
            break;
        }
    }
    std::reverse(elements.begin(), elements.end());
    return elements;
}
} // namespace

MeshPath a_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                     const mesh::Point &goal, real_t weight)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    const mesh::QuadMesh &mesh = map.mesh();
    const auto result = a_star<uint_t>(
        s, g, [&map](uint_t e) { return map.neighbours(e); },
        [&mesh](uint_t a, uint_t b) { return distance(mesh.centre(a), mesh.centre(b)); },
        [&mesh](uint_t e, uint_t target) { return distance(mesh.centre(e), mesh.centre(target)); },
        weight);
    if (!result.found)
    {
        MeshPath path;
        path.n_expanded = result.n_expanded;
        return path;
    }
    return make_path(map, start, goal, result.path, result.n_expanded);
}

MeshPath bfs_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                  const mesh::Point &goal)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    std::queue<uint_t> frontier;
    std::unordered_map<uint_t, uint_t> came_from;
    frontier.push(s);
    came_from[s] = s;
    uint_t n_expanded = 0;
    while (!frontier.empty())
    {
        const uint_t current = frontier.front();
        frontier.pop();
        ++n_expanded;
        if (current == g)
        {
            return make_path(map, start, goal, trace(came_from, s, g), n_expanded);
        }
        for (const uint_t next : map.neighbours(current))
        {
            if (came_from.emplace(next, current).second)
            {
                frontier.push(next);
            }
        }
    }
    MeshPath path;
    path.n_expanded = n_expanded;
    return path;
}

MeshPath theta_star_mesh(const AdaptiveOccupancyMap &map, const mesh::Point &start,
                         const mesh::Point &goal)
{
    const uint_t s = map.find_element(start);
    const uint_t g = map.find_element(goal);
    if (!map.is_free(s) || !map.is_free(g))
    {
        return {};
    }
    const mesh::QuadMesh &mesh = map.mesh();
    const auto centre_distance = [&mesh](uint_t a, uint_t b)
    { return distance(mesh.centre(a), mesh.centre(b)); };

    struct Open
    {
        real_t f;
        real_t g;
        uint_t element;
        bool operator>(const Open &other) const { return f > other.f; }
    };
    std::priority_queue<Open, std::vector<Open>, std::greater<Open>> open;
    std::unordered_map<uint_t, real_t> cost;
    std::unordered_map<uint_t, uint_t> parent;
    std::unordered_set<uint_t> closed;
    cost[s] = 0.0;
    parent[s] = s;
    open.push({centre_distance(s, g), 0.0, s});
    uint_t n_expanded = 0;

    while (!open.empty())
    {
        const Open current = open.top();
        open.pop();
        if (closed.count(current.element) || current.g > cost[current.element])
        {
            continue;
        }
        closed.insert(current.element);
        ++n_expanded;
        if (current.element == g)
        {
            return make_path(map, start, goal, trace(parent, s, g), n_expanded);
        }
        const uint_t grandparent = parent.at(current.element);
        for (const uint_t next : map.neighbours(current.element))
        {
            if (closed.count(next))
            {
                continue;
            }
            // straight from the grandparent if it is in sight, else from this element
            uint_t from = current.element;
            if (map.line_of_sight(mesh.centre(grandparent), mesh.centre(next)))
            {
                from = grandparent;
            }
            const real_t tentative = cost.at(from) + centre_distance(from, next);
            const auto known = cost.find(next);
            if (known == cost.end() || tentative < known->second)
            {
                cost[next] = tentative;
                parent.insert_or_assign(next, from);
                open.push({tentative + centre_distance(next, g), tentative, next});
            }
        }
    }
    MeshPath path;
    path.n_expanded = n_expanded;
    return path;
}

} // namespace planning
} // namespace bitsim
