// Straight segments in the plane and paths made of them

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/path.h"
#include "bitsim/geometry/path_json.h"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
using bitsim::real_t;
using bitsim::geometry::Path;
using bitsim::geometry::Segment;

const real_t PI = bitsim::consts::maths::PI;

using nlohmann::json;

// A file of the test's own in the temporary directory, removed when the test ends
struct TemporaryFile
{
    explicit TemporaryFile(const std::string &name)
        : path((std::filesystem::temp_directory_path() / ("bitsim_test_path_" + name)).string())
    {
    }
    ~TemporaryFile() { std::filesystem::remove(path); }
    void write(const std::string &text) const { std::ofstream(path) << text; }
    std::string path;
};

// What reading the path of the JSON throws, or "" if it doesn't
std::string error_of(const std::string &text)
{
    try
    {
        json::parse(text).get<Path>();
    }
    catch (const std::invalid_argument &e)
    {
        return e.what();
    }
    return "";
}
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

TEST(TestPathJson, ASegmentIsItsPoints)
{
    const json j = Segment{{0.5, -1.0}, {2.0, 3.25}};
    EXPECT_EQ(j, json::parse(R"({"a": [0.5, -1.0], "b": [2.0, 3.25]})"));
    const auto s = j.get<Segment>();
    EXPECT_DOUBLE_EQ(s.a[0], 0.5);
    EXPECT_DOUBLE_EQ(s.b[1], 3.25);
}

TEST(TestPathJson, APathIsItsSegmentsInOrder)
{
    // the second segment does not start where the first ends, as the sides of a track
    const auto path = json::parse(R"({
        "name": "two sides",
        "segments": [
            {"a": [0, 0], "b": [2, 0]},
            {"a": [0, 1], "b": [2, 1]}
        ]
    })")
                          .get<Path>();
    ASSERT_EQ(path.size(), 2u);
    EXPECT_DOUBLE_EQ(path[1].a[1], 1.0);
    EXPECT_DOUBLE_EQ(path.length(), 4.0);
    EXPECT_EQ(json(path), json::parse(R"({"segments": [{"a": [0.0, 0.0], "b": [2.0, 0.0]},
                                                       {"a": [0.0, 1.0], "b": [2.0, 1.0]}]})"));
}

TEST(TestPathJson, AnEmptyPathHasNoSegments)
{
    EXPECT_TRUE(json::parse(R"({"segments": []})").get<Path>().empty());
    EXPECT_EQ(json(Path{}), json::parse(R"({"segments": []})"));
}

TEST(TestPathJson, WhatIsNotAPathIsRefusedSayingWhy)
{
    EXPECT_EQ(error_of(R"([{"a": [0, 0], "b": [1, 0]}])"), "a path is {\"segments\": [...]}");
    EXPECT_EQ(error_of(R"({"segment": []})"), "a path is {\"segments\": [...]}");
    EXPECT_EQ(error_of(R"({"segments": [{"a": [0, 0], "b": [1, 0]}, {"a": [1, 0]}]})"),
              "segment 1: it has no b");
    EXPECT_EQ(error_of(R"({"segments": [{"a": [0, 0, 0], "b": [1, 0]}]})"),
              "segment 0: its a is not [x, y]: [0,0,0]");
    EXPECT_EQ(error_of(R"({"segments": [{"a": ["0", 0], "b": [1, 0]}]})"),
              "segment 0: its a is not [x, y]: [\"0\",0]");
    EXPECT_EQ(error_of(R"({"segments": [[0, 0, 1, 0]]})"),
              "segment 0: a segment is {\"a\": [x, y], \"b\": [x, y]}, not [0,0,1,0]");
}

TEST(TestPathJson, APointMustBeFinite)
{
    // JSON text has no infinity, but JSON made in code may
    const json j = {
        {"segments", {{{"a", {0.0, 0.0}}, {"b", {std::numeric_limits<real_t>::infinity(), 0.0}}}}}};
    EXPECT_THROW(
        {
            try
            {
                j.get<Path>();
            }
            catch (const std::invalid_argument &e)
            {
                EXPECT_STREQ(e.what(), "segment 0: its b is not finite: [null,0.0]");
                throw;
            }
        },
        std::invalid_argument);
}

TEST(TestPathJson, APathWrittenToAFileIsReadBackTheSame)
{
    const TemporaryFile file("round_trip.json");
    // coordinates that are not exact in binary, which must not be rounded on the way
    const Path path(
        {Segment{{0.1, 0.2}, {1.0 / 3.0, -2.0 / 7.0}}, Segment{{1e-9, 12345.678}, {0, 0}}});
    bitsim::geometry::write_path(file.path, path);
    const Path read = bitsim::geometry::read_path(file.path);
    ASSERT_EQ(read.size(), path.size());
    for (bitsim::uint_t i = 0; i < path.size(); ++i)
    {
        EXPECT_EQ(read[i].a, path[i].a);
        EXPECT_EQ(read[i].b, path[i].b);
    }
}

TEST(TestPathJson, AFileThatIsNotAPathIsRefusedNamingIt)
{
    const TemporaryFile missing("missing.json");
    EXPECT_THROW(bitsim::geometry::read_path(missing.path), std::runtime_error);

    const TemporaryFile broken("broken.json");
    broken.write(R"({"segments": [)");
    try
    {
        bitsim::geometry::read_path(broken.path);
        FAIL() << "a file that is not JSON was read";
    }
    catch (const std::invalid_argument &e)
    {
        EXPECT_EQ(std::string(e.what()), broken.path + " is not JSON");
    }

    const TemporaryFile wrong("wrong.json");
    wrong.write(R"({"segments": [{"a": [0, 0]}]})");
    try
    {
        bitsim::geometry::read_path(wrong.path);
        FAIL() << "a file that is not a path was read";
    }
    catch (const std::invalid_argument &e)
    {
        EXPECT_EQ(std::string(e.what()), wrong.path + ": segment 0: it has no b");
    }
}
