#include "bitsim/bitsim_types.h"
#include "bitsim/mesh/element_field.h"
#include "bitsim/mesh/quad_mesh.h"
#include "bitsim/mesh/supercover.h"

#include <gtest/gtest.h>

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
