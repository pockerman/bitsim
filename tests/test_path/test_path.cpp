// Straight segments in the plane and paths made of them

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/path.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
using bitsim::real_t;
using bitsim::geometry::Path;
using bitsim::geometry::Segment;

const real_t PI = bitsim::consts::maths::PI;
} // namespace

TEST(TestSegment, LengthMiddleAndHeading)
{
    const Segment s{{1.0, 1.0}, {4.0, 5.0}};
    EXPECT_DOUBLE_EQ(s.length(), 5.0);
    EXPECT_DOUBLE_EQ(s.middle()[0], 2.5);
    EXPECT_DOUBLE_EQ(s.middle()[1], 3.0);
    EXPECT_DOUBLE_EQ(Segment({{0.0, 0.0}, {0.0, 2.0}}).heading(), 0.5 * PI);
}

TEST(TestSegment, DistanceToTheNearestPointOfTheSegment)
{
    const Segment s{{0.0, 0.0}, {2.0, 0.0}};
    EXPECT_DOUBLE_EQ(s.distance({1.0, 3.0}), 3.0);  // beside it
    EXPECT_DOUBLE_EQ(s.distance({-3.0, 4.0}), 5.0); // past a: the distance to a
    EXPECT_DOUBLE_EQ(s.distance({5.0, 4.0}), 5.0);  // past b: the distance to b
    const auto c = s.closest_point({1.5, -2.0});
    EXPECT_DOUBLE_EQ(c[0], 1.5);
    EXPECT_DOUBLE_EQ(c[1], 0.0);
}

TEST(TestSegment, AZeroLengthSegmentIsAPoint)
{
    const Segment s{{1.0, 1.0}, {1.0, 1.0}};
    EXPECT_DOUBLE_EQ(s.distance({4.0, 5.0}), 5.0);
    EXPECT_DOUBLE_EQ(s.closest_point({4.0, 5.0})[0], 1.0);
}

TEST(TestPath, TheNearestSegmentAndTheLength)
{
    // three sides of a 2 x 2 square
    const Path path({{{0.0, 0.0}, {2.0, 0.0}}, {{2.0, 0.0}, {2.0, 2.0}}, {{2.0, 2.0}, {0.0, 2.0}}});
    EXPECT_EQ(path.size(), 3u);
    EXPECT_DOUBLE_EQ(path.length(), 6.0);
    const auto n = path.nearest({2.5, 1.0});
    EXPECT_EQ(n.segment, 1u);
    EXPECT_DOUBLE_EQ(n.distance, 0.5);
    EXPECT_NEAR(path.distance({1.0, 1.9}), 0.1, 1e-12); // below the top side
    // as near to two segments: the first of them
    EXPECT_EQ(path.nearest({2.5, -0.5}).segment, 0u);
}

TEST(TestPath, AnEmptyPathIsInfinitelyFar)
{
    Path path;
    EXPECT_TRUE(path.empty());
    EXPECT_EQ(path.distance({0.0, 0.0}), std::numeric_limits<real_t>::infinity());
    EXPECT_THROW(path.nearest({0.0, 0.0}), std::logic_error);
    path.add({{0.0, 0.0}, {1.0, 0.0}});
    EXPECT_DOUBLE_EQ(path.distance({0.5, 2.0}), 2.0);
}
