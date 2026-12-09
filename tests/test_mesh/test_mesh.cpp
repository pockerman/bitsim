#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/element_field.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/mesh/supercover.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using namespace bitsim::mesh;

// 3 x 2 elements, each 0.5 wide and 0.25 high, with the lower left corner at (1, -1)
QuadMesh three_by_two() { return QuadMesh::rectangle(3, 2, 0.5, 0.25, {1.0, -1.0}); }

std::vector<CellIndex> walk(const CellIndex &a, const CellIndex &b)
{
    std::vector<CellIndex> cells;
    supercover(a, b,
               [&](const CellIndex &c)
               {
                   cells.push_back(c);
                   return true;
               });
    return cells;
}
} // namespace

TEST(TestQuadMesh, RectangleNodesAndElements)
{
    const QuadMesh mesh = three_by_two();
    EXPECT_EQ(mesh.n_nodes(), 4u * 3u);
    EXPECT_EQ(mesh.n_elements(), 6u);
    EXPECT_EQ(mesh.n_x(), 3u);
    EXPECT_EQ(mesh.n_y(), 2u);

    // node (i, j) has the id j * (n_x + 1) + i
    EXPECT_DOUBLE_EQ(mesh.node(0)[0], 1.0);
    EXPECT_DOUBLE_EQ(mesh.node(0)[1], -1.0);
    EXPECT_DOUBLE_EQ(mesh.node(4 * 2 + 3)[0], 2.5);
    EXPECT_DOUBLE_EQ(mesh.node(4 * 2 + 3)[1], -0.5);

    // element (col, row) has the id row * n_x + col, with its nodes counter-clockwise
    const QuadElement &e = mesh.element(1 * 3 + 2);
    EXPECT_EQ(e.root, (CellIndex{2, 1}));
    EXPECT_EQ(e.level, 0u);
    EXPECT_EQ(e.nodes[0], 1u * 4u + 2u);
    EXPECT_EQ(e.nodes[1], 1u * 4u + 3u);
    EXPECT_EQ(e.nodes[2], 2u * 4u + 3u);
    EXPECT_EQ(e.nodes[3], 2u * 4u + 2u);

    const auto b = mesh.bounds(5);
    EXPECT_DOUBLE_EQ(b[0][0], 2.0);
    EXPECT_DOUBLE_EQ(b[0][1], -0.75);
    EXPECT_DOUBLE_EQ(b[1][0], 2.5);
    EXPECT_DOUBLE_EQ(b[1][1], -0.5);
    const auto c = mesh.centre(5);
    EXPECT_DOUBLE_EQ(c[0], 2.25);
    EXPECT_DOUBLE_EQ(c[1], -0.625);

    EXPECT_THROW(mesh.element(6), std::out_of_range);
    EXPECT_THROW(mesh.node(12), std::out_of_range);
}

TEST(TestQuadMesh, RejectsAnEmptyOrDegenerateRectangle)
{
    EXPECT_THROW(QuadMesh::rectangle(0, 1, 1.0, 1.0), std::invalid_argument);
    EXPECT_THROW(QuadMesh::rectangle(1, 0, 1.0, 1.0), std::invalid_argument);
    EXPECT_THROW(QuadMesh::rectangle(1, 1, 0.0, 1.0), std::invalid_argument);
    EXPECT_THROW(QuadMesh::rectangle(1, 1, 1.0, -1.0), std::invalid_argument);
    EXPECT_THROW(QuadMesh::rectangle(1, 1, std::numeric_limits<real_t>::quiet_NaN(), 1.0),
                 std::invalid_argument);
    EXPECT_THROW(QuadMesh::rectangle(1, 1, 1.0, 1.0, {std::numeric_limits<real_t>::infinity(), 0}),
                 std::invalid_argument);
}

TEST(TestQuadMesh, NeighboursAcrossEachSide)
{
    const QuadMesh mesh = three_by_two();
    // element 1 is (1, 0): in the middle of the bottom row
    EXPECT_EQ(mesh.neighbours(1, Side::X_MIN), std::vector<uint_t>{0});
    EXPECT_EQ(mesh.neighbours(1, Side::X_MAX), std::vector<uint_t>{2});
    EXPECT_EQ(mesh.neighbours(1, Side::Y_MAX), std::vector<uint_t>{4});
    EXPECT_TRUE(mesh.neighbours(1, Side::Y_MIN).empty());

    // element 5 is the corner (2, 1)
    EXPECT_TRUE(mesh.neighbours(5, Side::X_MAX).empty());
    EXPECT_TRUE(mesh.neighbours(5, Side::Y_MAX).empty());
    EXPECT_EQ(mesh.neighbours(5, Side::X_MIN), std::vector<uint_t>{4});
    EXPECT_EQ(mesh.neighbours(5, Side::Y_MIN), std::vector<uint_t>{2});
}

TEST(TestQuadMesh, FindElementCoversTheClosedRectangleOnce)
{
    const QuadMesh mesh = three_by_two();
    EXPECT_EQ(mesh.find_element({1.1, -0.9}), 0u);
    EXPECT_EQ(mesh.find_element({2.4, -0.6}), 5u);

    // an inner side belongs to the element at the larger x or y
    EXPECT_EQ(mesh.find_element({1.5, -0.9}), 1u);
    EXPECT_EQ(mesh.find_element({1.1, -0.75}), 3u);

    // the outer sides at the largest x and y belong to the last elements
    EXPECT_EQ(mesh.find_element({2.5, -0.9}), 2u);
    EXPECT_EQ(mesh.find_element({1.1, -0.5}), 3u);
    EXPECT_EQ(mesh.find_element({2.5, -0.5}), 5u);
    EXPECT_EQ(mesh.find_element({1.0, -1.0}), 0u);

    EXPECT_EQ(mesh.find_element({0.99, -0.9}), INVALID_ID);
    EXPECT_EQ(mesh.find_element({2.51, -0.9}), INVALID_ID);
    EXPECT_EQ(mesh.find_element({1.1, -0.49}), INVALID_ID);
    EXPECT_EQ(mesh.find_element({std::numeric_limits<real_t>::quiet_NaN(), -0.9}), INVALID_ID);

    // every element contains its own centre
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        EXPECT_EQ(mesh.find_element(mesh.centre(e)), e);
    }
}

TEST(TestQuadMesh, RootsOutsideTheArray)
{
    const QuadMesh mesh = three_by_two();
    EXPECT_EQ(mesh.root_index({0.9, -1.1}), (CellIndex{-1, -1}));
    EXPECT_EQ(mesh.root_index({2.5, -0.5}), (CellIndex{3, 2}));
    EXPECT_FALSE(mesh.in_bounds({3, 0}));
    EXPECT_FALSE(mesh.in_bounds({0, -1}));
    EXPECT_TRUE(mesh.in_bounds({2, 1}));

    const auto c = mesh.root_centre({-1, 2});
    EXPECT_DOUBLE_EQ(c[0], 0.75);
    EXPECT_DOUBLE_EQ(c[1], -0.375);

    EXPECT_EQ(mesh.root_element({2, 1}), 5u);
    EXPECT_THROW(mesh.root_element({3, 1}), std::out_of_range);
}

TEST(TestElementField, OneValuePerElement)
{
    const QuadMesh mesh = three_by_two();
    ElementField<int> field(mesh, 7);
    EXPECT_EQ(field.size(), mesh.n_elements());
    EXPECT_EQ(field[3], 7);

    field[3] = -2;
    EXPECT_EQ(field.at(3), -2);
    EXPECT_THROW(field.at(6), std::out_of_range);

    int sum = 0;
    for (int v : field)
    {
        sum += v;
    }
    EXPECT_EQ(sum, 5 * 7 - 2);

    field.fill(1);
    EXPECT_EQ(field[3], 1);
}

TEST(TestSupercover, StraightLines)
{
    EXPECT_EQ(walk({2, 1}, {2, 1}), (std::vector<CellIndex>{{2, 1}}));
    EXPECT_EQ(walk({0, 0}, {3, 0}), (std::vector<CellIndex>{{0, 0}, {1, 0}, {2, 0}, {3, 0}}));
    EXPECT_EQ(walk({1, 2}, {1, -1}), (std::vector<CellIndex>{{1, 2}, {1, 1}, {1, 0}, {1, -1}}));
}

TEST(TestSupercover, ASlopeCrossesEveryCellItPassesThrough)
{
    // from the centre of (0, 0) to that of (3, 1) the line rises 1/3 per column. It crosses
    // into row 1 exactly at the corner x = 2, y = 1, so it steps diagonally there
    std::vector<std::pair<CellIndex, CellIndex>> corners;
    std::vector<CellIndex> cells;
    const bool reached = supercover(
        CellIndex{0, 0}, CellIndex{3, 1},
        [&](const CellIndex &c)
        {
            cells.push_back(c);
            return true;
        },
        [&](const CellIndex &c1, const CellIndex &c2)
        {
            corners.emplace_back(c1, c2);
            return true;
        });
    EXPECT_TRUE(reached);
    EXPECT_EQ(cells, (std::vector<CellIndex>{{0, 0}, {1, 0}, {2, 1}, {3, 1}}));
    ASSERT_EQ(corners.size(), 1u);
    EXPECT_EQ(corners[0].first, (CellIndex{2, 0}));
    EXPECT_EQ(corners[0].second, (CellIndex{1, 1}));

    // a slope that crosses no corner steps across one column or row at a time
    EXPECT_EQ(walk({0, 0}, {2, 1}), (std::vector<CellIndex>{{0, 0}, {1, 0}, {1, 1}, {2, 1}}));

    // and the walk back visits the same cells in reverse
    EXPECT_EQ(walk({2, 1}, {0, 0}), (std::vector<CellIndex>{{2, 1}, {1, 1}, {1, 0}, {0, 0}}));
}

TEST(TestSupercover, StopsWhenTold)
{
    std::vector<CellIndex> cells;
    const bool reached = supercover(CellIndex{0, 0}, CellIndex{5, 0},
                                    [&](const CellIndex &c)
                                    {
                                        cells.push_back(c);
                                        return c.col < 2;
                                    });
    EXPECT_FALSE(reached);
    EXPECT_EQ(cells.size(), 3u);

    // a corner that says no stops the walk before the diagonal step
    cells.clear();
    EXPECT_FALSE(supercover(
        CellIndex{0, 0}, CellIndex{2, 2},
        [&](const CellIndex &c)
        {
            cells.push_back(c);
            return true;
        },
        [](const CellIndex &, const CellIndex &) { return false; }));
    EXPECT_EQ(cells, (std::vector<CellIndex>{{0, 0}}));
}

namespace
{
// The area of the elements, which tile the rectangle
real_t total_area(const QuadMesh &mesh)
{
    real_t area = 0.0;
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        const auto b = mesh.bounds(e);
        area += (b[1][0] - b[0][0]) * (b[1][1] - b[0][1]);
    }
    return area;
}

// Whether the point is in the closed bounds of the element
bool contains(const QuadMesh &mesh, uint_t e, const Point &p)
{
    const auto b = mesh.bounds(e);
    return p[0] >= b[0][0] && p[0] <= b[1][0] && p[1] >= b[0][1] && p[1] <= b[1][1];
}
} // namespace

TEST(TestQuadMeshAdaptation, RefineOneElement)
{
    QuadMesh mesh = QuadMesh::rectangle(2, 2, 1.0, 1.0);
    const ElementMap map = mesh.refine({0});

    // element 0 became four, numbered first in z-order, then the other three roots
    EXPECT_EQ(mesh.n_elements(), 7u);
    EXPECT_EQ(mesh.n_nodes(), 9u + 5u);
    EXPECT_EQ(mesh.max_level(), 1u);
    EXPECT_TRUE(mesh.is_balanced());
    EXPECT_DOUBLE_EQ(total_area(mesh), 4.0);
    for (uint_t e = 0; e < 4; ++e)
    {
        EXPECT_EQ(mesh.element(e).level, 1u);
        EXPECT_EQ(mesh.element(e).root, (CellIndex{0, 0}));
    }
    EXPECT_EQ(mesh.element(1).cell, (CellIndex{1, 0}));
    EXPECT_EQ(mesh.element(2).cell, (CellIndex{0, 1}));
    const auto c = mesh.centre(3);
    EXPECT_DOUBLE_EQ(c[0], 0.75);
    EXPECT_DOUBLE_EQ(c[1], 0.75);

    ASSERT_EQ(map.n_old_elements, 4u);
    ASSERT_EQ(map.sources.size(), 7u);
    for (uint_t e = 0; e < 4; ++e)
    {
        EXPECT_EQ(map.sources[e], std::vector<uint_t>{0});
    }
    EXPECT_EQ(map.sources[4], std::vector<uint_t>{1});
    EXPECT_EQ(map.sources[6], std::vector<uint_t>{3});

    // the root to the right sees two half-size elements across its side, bottom to top
    EXPECT_EQ(mesh.neighbours(4, Side::X_MIN), (std::vector<uint_t>{1, 3}));
    EXPECT_EQ(mesh.neighbours(1, Side::X_MAX), std::vector<uint_t>{4});
    EXPECT_EQ(mesh.neighbours(5, Side::Y_MIN), (std::vector<uint_t>{2, 3}));
    EXPECT_EQ(mesh.neighbours(0, Side::X_MAX), std::vector<uint_t>{1});

    // two hanging nodes, at the middles of the sides the coarse roots share with the fine ones
    ASSERT_EQ(mesh.hanging_nodes().size(), 2u);
    for (const HangingNode &h : mesh.hanging_nodes())
    {
        const Point &p = mesh.node(h.node);
        const Point &a = mesh.node(h.ends[0]);
        const Point &b = mesh.node(h.ends[1]);
        EXPECT_DOUBLE_EQ(p[0], 0.5 * (a[0] + b[0]));
        EXPECT_DOUBLE_EQ(p[1], 0.5 * (a[1] + b[1]));
    }

    EXPECT_THROW(mesh.root_element({0, 0}), std::logic_error);
    EXPECT_EQ(mesh.root_element({1, 0}), 4u);
    EXPECT_THROW(mesh.refine({7}), std::out_of_range);
}

TEST(TestQuadMeshAdaptation, RefiningDeepKeepsTheBalance)
{
    QuadMesh mesh = QuadMesh::rectangle(4, 4, 0.25, 0.25);
    // refine five times into the corner of the element at (2, 2) closest to the origin
    const Point target{0.5 + 1.0e-6, 0.5 + 1.0e-6};
    for (int i = 0; i < 5; ++i)
    {
        mesh.refine({mesh.find_element(target)});
        EXPECT_TRUE(mesh.is_balanced());
    }
    EXPECT_EQ(mesh.max_level(), 5u);
    EXPECT_EQ(mesh.element(mesh.find_element(target)).level, 5u);
    EXPECT_NEAR(total_area(mesh), 1.0, 1.0e-12);

    // the neighbours of the target, across the root sides, were refined to keep the balance
    EXPECT_GE(mesh.element(mesh.find_element({0.5 - 1.0e-6, 0.5 + 1.0e-6})).level, 4u);

    // every element contains its centre, and every point is in the element find_element gives
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        EXPECT_EQ(mesh.find_element(mesh.centre(e)), e);
    }
    for (int i = 0; i <= 40; ++i)
    {
        for (int j = 0; j <= 40; ++j)
        {
            const Point p{i / 40.0, j / 40.0};
            const uint_t e = mesh.find_element(p);
            ASSERT_NE(e, INVALID_ID);
            EXPECT_TRUE(contains(mesh, e, p));
        }
    }

    // each hanging node is in the middle of the side it hangs on
    EXPECT_FALSE(mesh.hanging_nodes().empty());
    for (const HangingNode &h : mesh.hanging_nodes())
    {
        const Point &p = mesh.node(h.node);
        const Point &a = mesh.node(h.ends[0]);
        const Point &b = mesh.node(h.ends[1]);
        EXPECT_DOUBLE_EQ(p[0], 0.5 * (a[0] + b[0]));
        EXPECT_DOUBLE_EQ(p[1], 0.5 * (a[1] + b[1]));
    }
}

TEST(TestQuadMeshAdaptation, CoarsenUndoesRefine)
{
    const QuadMesh original = QuadMesh::rectangle(3, 2, 0.5, 0.25, {1.0, -1.0});
    QuadMesh mesh = original;
    mesh.refine({4});
    ASSERT_EQ(mesh.n_elements(), 9u);

    // only three of the four: nothing is joined
    ElementMap map = mesh.coarsen({4, 5, 6});
    EXPECT_EQ(mesh.n_elements(), 9u);
    EXPECT_EQ(map.sources[5], std::vector<uint_t>{5});

    std::vector<uint_t> all(mesh.n_elements());
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        all[e] = e;
    }
    map = mesh.coarsen(all); // the roots cannot be coarsened and are left alone
    ASSERT_EQ(mesh.n_elements(), original.n_elements());
    ASSERT_EQ(mesh.n_nodes(), original.n_nodes());
    EXPECT_TRUE(mesh.hanging_nodes().empty());
    EXPECT_EQ(mesh.max_level(), 0u);
    for (uint_t n = 0; n < mesh.n_nodes(); ++n)
    {
        EXPECT_EQ(mesh.node(n), original.node(n));
    }
    for (uint_t e = 0; e < mesh.n_elements(); ++e)
    {
        EXPECT_EQ(mesh.element(e).nodes, original.element(e).nodes);
    }
    EXPECT_EQ(map.sources[4], (std::vector<uint_t>{4, 5, 6, 7}));
    EXPECT_EQ(map.sources[5], std::vector<uint_t>{8});
}

TEST(TestQuadMeshAdaptation, CoarsenKeepsTheBalance)
{
    QuadMesh mesh = QuadMesh::rectangle(2, 1, 1.0, 1.0);
    mesh.refine({0, 1});                          // both roots into four, at level 1
    mesh.refine({mesh.find_element({1.1, 0.1})}); // the lower left child of root 1 into level 2
    ASSERT_EQ(mesh.max_level(), 2u);
    ASSERT_TRUE(mesh.is_balanced());

    const auto elements_where = [&mesh](auto keep)
    {
        std::vector<uint_t> ids;
        for (uint_t e = 0; e < mesh.n_elements(); ++e)
        {
            if (keep(mesh.element(e)))
            {
                ids.push_back(e);
            }
        }
        return ids;
    };
    const auto in_root_0 = [](const QuadElement &e) { return e.root == CellIndex{0, 0}; };

    // the four children of root 0 are all elements, but joined, root 0 would be next to level
    // 2 elements, so they stay
    ASSERT_EQ(elements_where(in_root_0).size(), 4u);
    const uint_t before = mesh.n_elements();
    mesh.coarsen(elements_where(in_root_0));
    EXPECT_EQ(mesh.n_elements(), before);

    // the level 2 elements join first, and then the children of root 0 can
    mesh.coarsen(elements_where([](const QuadElement &e) { return e.level == 2; }));
    EXPECT_EQ(mesh.max_level(), 1u);
    mesh.coarsen(elements_where(in_root_0));
    EXPECT_EQ(mesh.n_elements(), 1u + 4u);
    EXPECT_TRUE(mesh.is_balanced());
}

TEST(TestQuadMeshAdaptation, RefineAtTheMaximumLevelThrows)
{
    QuadMesh mesh = QuadMesh::rectangle(1, 1, 1.0, 1.0);
    for (uint_t level = 0; level < QuadMesh::MAX_LEVEL; ++level)
    {
        mesh.refine({mesh.find_element({1.0e-9, 1.0e-9})});
    }
    EXPECT_EQ(mesh.max_level(), QuadMesh::MAX_LEVEL);
    EXPECT_TRUE(mesh.is_balanced());
    EXPECT_THROW(mesh.refine({mesh.find_element({1.0e-9, 1.0e-9})}), std::invalid_argument);
}

TEST(TestElementField, TransferAcrossAnAdaptation)
{
    QuadMesh mesh = QuadMesh::rectangle(2, 1, 1.0, 1.0);
    ElementField<int> field(mesh);
    field[0] = 3;
    field[1] = 8;

    ElementMap map = mesh.refine({0});
    field = field.transfer(map);
    ASSERT_EQ(field.size(), 5u);
    EXPECT_EQ(field[0], 3);
    EXPECT_EQ(field[3], 3);
    EXPECT_EQ(field[4], 8);

    field[1] = 10;
    map = mesh.coarsen({0, 1, 2, 3});
    EXPECT_THROW(field.transfer(map), std::invalid_argument);
    const auto largest = [](const std::vector<int> &values)
    { return *std::max_element(values.begin(), values.end()); };
    field = field.transfer(map, largest);
    ASSERT_EQ(field.size(), 2u);
    EXPECT_EQ(field[0], 10);
    EXPECT_EQ(field[1], 8);

    EXPECT_THROW(field.transfer(map, largest), std::invalid_argument); // the map is stale
}
