#include "bitsim/mesh/quad_mesh.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <unordered_set>
#include <utility>

namespace bitsim
{
namespace mesh
{

namespace
{
using Key = detail::TreeKey;
using KeySet = std::unordered_set<Key, detail::TreeKeyHash>;

constexpr uint_t M = QuadMesh::MAX_LEVEL;

// The number of elements across n roots at a level
std::int64_t across_level(uint_t n, uint_t level) { return static_cast<std::int64_t>(n) << level; }

bool in_domain(const Key &k, uint_t n_x, uint_t n_y)
{
    return k.col >= 0 && k.row >= 0 && k.col < across_level(n_x, k.level) &&
           k.row < across_level(n_y, k.level);
}

Key parent(const Key &k) { return {k.level - 1, k.col >> 1, k.row >> 1}; }

// in z-order: lower left, lower right, upper left, upper right
std::array<Key, 4> children(const Key &k)
{
    const uint_t l = k.level + 1;
    const std::int64_t c = 2 * k.col;
    const std::int64_t r = 2 * k.row;
    return {Key{l, c, r}, Key{l, c + 1, r}, Key{l, c, r + 1}, Key{l, c + 1, r + 1}};
}

// The cell of the same level across a side
Key across(const Key &k, Side side)
{
    switch (side)
    {
    case Side::X_MIN:
        return {k.level, k.col - 1, k.row};
    case Side::X_MAX:
        return {k.level, k.col + 1, k.row};
    case Side::Y_MIN:
        return {k.level, k.col, k.row - 1};
    case Side::Y_MAX:
        return {k.level, k.col, k.row + 1};
    }
    return k;
}

// The two children of cell that touch the side of the element across from it, which is on the
// given side of that element, in order of increasing x or y along the side
std::array<Key, 2> facing_children(const Key &cell, Side side)
{
    const auto c = children(cell);
    switch (side)
    {
    case Side::X_MAX: // cell is at larger x: its children at its smallest x
        return {c[0], c[2]};
    case Side::X_MIN:
        return {c[1], c[3]};
    case Side::Y_MAX:
        return {c[0], c[1]};
    case Side::Y_MIN:
        return {c[2], c[3]};
    }
    return {c[0], c[1]};
}

// The leaf that is the cell or contains it, if the cell is not split
template <typename Contains> std::optional<Key> containing_leaf(Key k, const Contains &contains)
{
    for (;;)
    {
        if (contains(k))
        {
            return k;
        }
        if (k.level == 0)
        {
            return std::nullopt;
        }
        k = parent(k);
    }
}

template <typename Contains>
void collect_finer(const Key &cell, Side side, const Contains &contains, std::vector<Key> &out)
{
    if (cell.level >= M)
    {
        return;
    }
    for (const Key &child : facing_children(cell, side))
    {
        if (contains(child))
        {
            out.push_back(child);
        }
        else
        {
            collect_finer(child, side, contains, out);
        }
    }
}

// The leaves across a side of leaf k, in order along the side
template <typename Contains>
std::vector<Key> side_neighbours(const Key &k, Side side, const Contains &contains, uint_t n_x,
                                 uint_t n_y)
{
    const Key adj = across(k, side);
    if (!in_domain(adj, n_x, n_y))
    {
        return {};
    }
    // k is a leaf, so none of its ancestors is, and the leaf that contains adj is not one of them
    if (const auto leaf = containing_leaf(adj, contains))
    {
        return {*leaf};
    }
    std::vector<Key> out;
    collect_finer(adj, side, contains, out);
    return out;
}

constexpr std::array<Side, 4> SIDES{Side::X_MIN, Side::X_MAX, Side::Y_MIN, Side::Y_MAX};

// The corners, as indices into QuadElement::nodes, at the ends of a side, in order along it
std::array<uint_t, 2> side_corners(Side side)
{
    switch (side)
    {
    case Side::X_MIN:
        return {0, 3};
    case Side::X_MAX:
        return {1, 2};
    case Side::Y_MIN:
        return {0, 1};
    case Side::Y_MAX:
        return {3, 2};
    }
    return {0, 1};
}

// Spread the low 32 bits of v to the even bits, for the z-order
std::uint64_t spread_bits(std::uint64_t v)
{
    v &= 0xffffffffULL;
    v = (v | (v << 16)) & 0x0000ffff0000ffffULL;
    v = (v | (v << 8)) & 0x00ff00ff00ff00ffULL;
    v = (v | (v << 4)) & 0x0f0f0f0f0f0f0f0fULL;
    v = (v | (v << 2)) & 0x3333333333333333ULL;
    v = (v | (v << 1)) & 0x5555555555555555ULL;
    return v;
}

// The order of the elements: the roots row by row, the leaves of a root in z-order
std::tuple<std::int64_t, std::int64_t, std::uint64_t> element_order(const Key &k)
{
    const std::int64_t root_col = k.col >> k.level;
    const std::int64_t root_row = k.row >> k.level;
    const uint_t shift = M - k.level;
    const auto x = static_cast<std::uint64_t>((k.col << shift) - (root_col << M));
    const auto y = static_cast<std::uint64_t>((k.row << shift) - (root_row << M));
    return {root_row, root_col, spread_bits(x) | (spread_bits(y) << 1)};
}

// A node as its column and row on the finest level, MAX_LEVEL
using NodeKey = std::pair<std::int64_t, std::int64_t>;

// The four corners of an element on the finest level, counter-clockwise from the lower left
std::array<NodeKey, 4> corners(const Key &k)
{
    const uint_t shift = M - k.level;
    const std::int64_t i = k.col << shift;
    const std::int64_t j = k.row << shift;
    const std::int64_t d = std::int64_t{1} << shift;
    return {NodeKey{i, j}, NodeKey{i + d, j}, NodeKey{i + d, j + d}, NodeKey{i, j + d}};
}

// The nodes row by row: by y, then by x
bool node_before(const NodeKey &a, const NodeKey &b)
{
    return a.second != b.second ? a.second < b.second : a.first < b.first;
}
} // namespace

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
    if (across_level(std::max(n_x, n_y), 0) > std::numeric_limits<int_t>::max())
    {
        throw std::invalid_argument("QuadMesh::rectangle: too many elements");
    }

    QuadMesh mesh;
    mesh.n_x_ = n_x;
    mesh.n_y_ = n_y;
    mesh.h_x_ = h_x;
    mesh.h_y_ = h_y;
    mesh.origin_ = origin;

    std::vector<Key> leaves;
    leaves.reserve(static_cast<std::size_t>(n_x) * n_y);
    for (uint_t j = 0; j < n_y; ++j)
    {
        for (uint_t i = 0; i < n_x; ++i)
        {
            leaves.push_back({0, static_cast<std::int64_t>(i), static_cast<std::int64_t>(j)});
        }
    }
    mesh.rebuild_(std::move(leaves));
    return mesh;
}

void QuadMesh::rebuild_(std::vector<Key> leaves)
{
    std::sort(leaves.begin(), leaves.end(),
              [](const Key &a, const Key &b) { return element_order(a) < element_order(b); });

    // the nodes: every corner of every element, once
    std::vector<NodeKey> node_keys;
    node_keys.reserve(4 * leaves.size());
    for (const Key &k : leaves)
    {
        for (const NodeKey &n : corners(k))
        {
            node_keys.push_back(n);
        }
    }
    std::sort(node_keys.begin(), node_keys.end(), node_before);
    node_keys.erase(std::unique(node_keys.begin(), node_keys.end()), node_keys.end());
    const auto node_id = [&](const NodeKey &n)
    {
        return static_cast<uint_t>(
            std::lower_bound(node_keys.begin(), node_keys.end(), n, node_before) -
            node_keys.begin());
    };

    nodes_.clear();
    nodes_.reserve(node_keys.size());
    for (const NodeKey &n : node_keys)
    {
        // n / 2^MAX_LEVEL is exact, so on a mesh never refined the node is at origin + i h
        nodes_.push_back({origin_[0] + std::ldexp(static_cast<real_t>(n.first), -int(M)) * h_x_,
                          origin_[1] + std::ldexp(static_cast<real_t>(n.second), -int(M)) * h_y_});
    }

    elements_.clear();
    elements_.reserve(leaves.size());
    leaf_ids_.clear();
    leaf_ids_.reserve(leaves.size());
    root_elements_.assign(static_cast<std::size_t>(n_x_) * n_y_, INVALID_ID);
    max_level_ = 0;
    for (const Key &k : leaves)
    {
        QuadElement e;
        const auto c = corners(k);
        for (std::size_t n = 0; n < 4; ++n)
        {
            e.nodes[n] = node_id(c[n]);
        }
        e.level = k.level;
        e.cell = {static_cast<int_t>(k.col), static_cast<int_t>(k.row)};
        e.root = {static_cast<int_t>(k.col >> k.level), static_cast<int_t>(k.row >> k.level)};
        leaf_ids_.emplace(k, static_cast<uint_t>(elements_.size()));
        if (k.level == 0)
        {
            root_elements_[static_cast<std::size_t>(k.row) * n_x_ +
                           static_cast<std::size_t>(k.col)] = elements_.size();
        }
        elements_.push_back(e);
        max_level_ = std::max(max_level_, k.level);
    }

    // a side with two elements across it has a hanging node in its middle
    hanging_nodes_.clear();
    const auto is_leaf = [this](const Key &k) { return leaf_ids_.count(k) > 0; };
    for (const Key &k : leaves)
    {
        const QuadElement &e = elements_[leaf_ids_.at(k)];
        const auto c = corners(k);
        for (const Side side : SIDES)
        {
            if (side_neighbours(k, side, is_leaf, n_x_, n_y_).size() < 2)
            {
                continue;
            }
            const auto ends = side_corners(side);
            const NodeKey a = c[ends[0]];
            const NodeKey b = c[ends[1]];
            const NodeKey middle{(a.first + b.first) / 2, (a.second + b.second) / 2};
            hanging_nodes_.push_back({node_id(middle), {e.nodes[ends[0]], e.nodes[ends[1]]}});
        }
    }
    std::sort(hanging_nodes_.begin(), hanging_nodes_.end(),
              [](const HangingNode &a, const HangingNode &b) { return a.node < b.node; });
}

QuadMesh::Key QuadMesh::key_(uint_t id) const
{
    const QuadElement &e = element(id);
    return {e.level, e.cell.col, e.cell.row};
}

uint_t QuadMesh::id_of_(const Key &k) const noexcept
{
    const auto it = leaf_ids_.find(k);
    return it == leaf_ids_.end() ? INVALID_ID : it->second;
}

std::array<Point, 2> QuadMesh::bounds(uint_t id) const
{
    const QuadElement &e = element(id);
    return {nodes_[e.nodes[0]], nodes_[e.nodes[2]]};
}

Point QuadMesh::centre(uint_t id) const
{
    // computed as root_centre does at level 0, not as the mean of the corners, which can round
    // differently, so the two always agree on a root
    const QuadElement &e = element(id);
    const real_t w = std::ldexp(h_x_, -static_cast<int>(e.level));
    const real_t h = std::ldexp(h_y_, -static_cast<int>(e.level));
    return {origin_[0] + (e.cell.col + 0.5) * w, origin_[1] + (e.cell.row + 0.5) * h};
}

std::vector<uint_t> QuadMesh::neighbours(uint_t id, Side side) const
{
    const auto is_leaf = [this](const Key &k) { return leaf_ids_.count(k) > 0; };
    std::vector<uint_t> ids;
    for (const Key &k : side_neighbours(key_(id), side, is_leaf, n_x_, n_y_))
    {
        ids.push_back(leaf_ids_.at(k));
    }
    return ids;
}

uint_t QuadMesh::find_element(const Point &p) const noexcept
{
    const real_t x_max = origin_[0] + n_x_ * h_x_;
    const real_t y_max = origin_[1] + n_y_ * h_y_;
    if (!(p[0] >= origin_[0] && p[0] <= x_max && p[1] >= origin_[1] && p[1] <= y_max))
    {
        return INVALID_ID; // also for a coordinate that is NaN
    }
    // the point in units of root elements. Scaling it by 2^level is exact, so the cells found
    // on successive levels are always nested
    const real_t tx = (p[0] - origin_[0]) / h_x_;
    const real_t ty = (p[1] - origin_[1]) / h_y_;
    for (uint_t level = 0; level <= max_level_; ++level)
    {
        // the sides at the largest x and y belong to the last elements, and rounding may put a
        // point just inside them one cell past the end
        const auto cell = [level](real_t t, uint_t n)
        {
            const auto c = static_cast<std::int64_t>(std::floor(std::ldexp(t, int(level))));
            return std::clamp<std::int64_t>(c, 0, across_level(n, level) - 1);
        };
        const uint_t id = id_of_({level, cell(tx, n_x_), cell(ty, n_y_)});
        if (id != INVALID_ID)
        {
            return id;
        }
    }
    return INVALID_ID;
}

ElementMap QuadMesh::refine(const std::vector<uint_t> &ids)
{
    KeySet leaves;
    leaves.reserve(leaf_ids_.size() + 4 * ids.size());
    for (const auto &entry : leaf_ids_)
    {
        leaves.insert(entry.first);
    }

    const auto max_index = static_cast<std::int64_t>(std::numeric_limits<int_t>::max());
    std::vector<Key> work;
    const auto split = [&](const Key &k)
    {
        leaves.erase(k);
        for (const Key &child : children(k))
        {
            leaves.insert(child);
            work.push_back(child);
        }
    };

    for (const uint_t id : ids)
    {
        const Key k = key_(id); // throws for an id that is not an element
        if (k.level >= MAX_LEVEL)
        {
            throw std::invalid_argument("QuadMesh::refine: the element is at MAX_LEVEL");
        }
        if (across_level(std::max(n_x_, n_y_), k.level + 1) > max_index)
        {
            throw std::invalid_argument("QuadMesh::refine: too many elements on that level");
        }
    }
    bool changed = false;
    for (const uint_t id : ids)
    {
        const Key k = key_(id);
        if (leaves.count(k)) // listed twice, it is split once
        {
            split(k);
            changed = true;
        }
    }

    // 2:1 balance: a leaf with a side neighbour more than one level coarser splits it, until
    // none has. A split only ever makes a leaf at most one level coarser than the one that
    // caused it, which the mesh had before, so the levels stay within the checks above
    const auto is_leaf = [&leaves](const Key &k) { return leaves.count(k) > 0; };
    while (!work.empty())
    {
        const Key k = work.back();
        work.pop_back();
        if (!leaves.count(k))
        {
            continue; // split since it was queued
        }
        for (const Side side : SIDES)
        {
            const Key adj = across(k, side);
            if (!in_domain(adj, n_x_, n_y_))
            {
                continue;
            }
            const auto leaf = containing_leaf(adj, is_leaf);
            if (leaf && leaf->level + 1 < k.level)
            {
                split(*leaf);
                work.push_back(k); // check k again: the leaf it now borders may still be coarse
                break;
            }
        }
    }

    ElementMap map;
    map.n_old_elements = n_elements();
    if (!changed)
    {
        for (uint_t id = 0; id < n_elements(); ++id)
        {
            map.sources.push_back({id});
        }
        return map;
    }

    const auto old_ids = leaf_ids_;
    rebuild_(std::vector<Key>(leaves.begin(), leaves.end()));

    map.sources.resize(n_elements());
    const auto was_leaf = [&old_ids](const Key &k) { return old_ids.count(k) > 0; };
    for (uint_t id = 0; id < n_elements(); ++id)
    {
        // an element is the old one, or was split from it
        const auto source = containing_leaf(key_(id), was_leaf);
        map.sources[id] = {old_ids.at(*source)};
    }
    return map;
}

ElementMap QuadMesh::coarsen(const std::vector<uint_t> &ids)
{
    // the parents of the listed elements, with how many of their children are listed
    std::unordered_map<Key, uint_t, detail::TreeKeyHash> listed;
    KeySet seen;
    for (const uint_t id : ids)
    {
        const Key k = key_(id); // throws for an id that is not an element
        if (k.level == 0 || !seen.insert(k).second)
        {
            continue;
        }
        ++listed[parent(k)];
    }

    const auto is_leaf = [this](const Key &k) { return leaf_ids_.count(k) > 0; };
    std::vector<Key> joined;
    for (const auto &[p, count] : listed)
    {
        if (count != 4)
        {
            continue; // listed children are leaves, so all four are when all four are listed
        }
        // the joined element is one level coarser than its children, so a finer neighbour of
        // a child, outside the four, would break the balance
        bool balanced = true;
        for (const Key &child : children(p))
        {
            for (const Side side : SIDES)
            {
                const Key adj = across(child, side);
                if (adj.level > 0 && parent(adj) == p)
                {
                    continue; // a sibling
                }
                for (const Key &n : side_neighbours(child, side, is_leaf, n_x_, n_y_))
                {
                    balanced = balanced && n.level <= child.level;
                }
            }
        }
        if (balanced)
        {
            joined.push_back(p);
        }
    }

    ElementMap map;
    map.n_old_elements = n_elements();
    if (joined.empty())
    {
        for (uint_t id = 0; id < n_elements(); ++id)
        {
            map.sources.push_back({id});
        }
        return map;
    }

    KeySet leaves;
    for (const auto &entry : leaf_ids_)
    {
        leaves.insert(entry.first);
    }
    for (const Key &p : joined)
    {
        for (const Key &child : children(p))
        {
            leaves.erase(child);
        }
        leaves.insert(p);
    }
    const auto old_ids = leaf_ids_;
    rebuild_(std::vector<Key>(leaves.begin(), leaves.end()));

    map.sources.resize(n_elements());
    for (uint_t id = 0; id < n_elements(); ++id)
    {
        const Key k = key_(id);
        const auto it = old_ids.find(k);
        if (it != old_ids.end())
        {
            map.sources[id] = {it->second};
            continue;
        }
        for (const Key &child : children(k))
        {
            map.sources[id].push_back(old_ids.at(child));
        }
    }
    return map;
}

bool QuadMesh::is_balanced() const
{
    for (uint_t id = 0; id < n_elements(); ++id)
    {
        const uint_t level = elements_[id].level;
        for (const Side side : SIDES)
        {
            const auto across_side = neighbours(id, side);
            if (across_side.size() > 2)
            {
                return false;
            }
            for (const uint_t n : across_side)
            {
                const uint_t other = elements_[n].level;
                if (other > level + 1 || level > other + 1)
                {
                    return false;
                }
            }
        }
    }
    return true;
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
    const uint_t id = root_elements_[static_cast<std::size_t>(root.row) * n_x_ +
                                     static_cast<std::size_t>(root.col)];
    if (id == INVALID_ID)
    {
        throw std::logic_error("QuadMesh: the root has been refined and is not an element");
    }
    return id;
}

} // namespace mesh
} // namespace bitsim
