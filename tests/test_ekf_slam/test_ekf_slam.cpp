#include "bitsim/bitsim_types.h"
#include "bitsim/estimation/ekf_slam.h"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

namespace
{
using bitsim::real_t;
using bitsim::uint_t;
using bitsim::estimation::EKFSlam;

// The sighting of a landmark at (mx, my) from the pose
EKFSlam::Observation sighting(uint_t id, const EKFSlam::Pose &pose, real_t mx, real_t my)
{
    const real_t dx = mx - pose.x;
    const real_t dy = my - pose.y;
    return {id, std::hypot(dx, dy), std::atan2(dy, dx) - pose.yaw};
}
} // namespace

TEST(TestEKFSlam, ANewLandmarkGoesWhereItsSightingPutsIt)
{
    EKFSlam slam({1.0, 2.0, M_PI / 2.0}, EKFSlam::Parameters{});
    EXPECT_EQ(slam.n_landmarks(), 0u);

    // 3 m straight ahead of a robot facing +y, and one 2 m behind it
    EXPECT_EQ(slam.update({{7, 3.0, 0.0}, {9, 2.0, M_PI}}), 2u);
    ASSERT_TRUE(slam.has_landmark(7));
    EXPECT_NEAR(slam.landmark(7)[0], 1.0, 1.0e-12);
    EXPECT_NEAR(slam.landmark(7)[1], 5.0, 1.0e-12);
    EXPECT_NEAR(slam.landmark(9)[1], 0.0, 1.0e-12);
    EXPECT_EQ(slam.landmark_ids(), (std::vector<uint_t>{7, 9}));
    EXPECT_EQ(slam.covariance().rows(), 7);

    // the pose is known exactly, so the landmark's covariance is the sighting's alone: range
    // along the line of sight, y here, and range x bearing across it, x
    const auto C = slam.landmark_covariance(7);
    const auto &p = slam.parameters();
    EXPECT_NEAR(C(1, 1), p.range_noise * p.range_noise, 1.0e-12);
    EXPECT_NEAR(C(0, 0), std::pow(3.0 * p.bearing_noise, 2), 1.0e-12);
    EXPECT_THROW(slam.landmark(1), std::out_of_range);
}

TEST(TestEKFSlam, OdometryGrowsTheUncertaintyAndALandmarkShrinksIt)
{
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update({sighting(0, slam.pose(), 2.0, 1.0)});

    for (int i = 0; i < 50; ++i)
    {
        slam.predict(0.02, 0.0); // 1 m along x
    }
    EXPECT_NEAR(slam.pose().x, 1.0, 1.0e-12);
    const auto before = slam.pose_covariance();
    EXPECT_GT(before(0, 0), 0.0);
    EXPECT_GT(before(2, 2), 0.0);

    // seeing the landmark mapped at the start pulls the pose back towards what it was
    const EKFSlam::Pose truth{1.0, 0.0, 0.0};
    EXPECT_EQ(slam.update({sighting(0, truth, 2.0, 1.0)}), 1u);
    const auto after = slam.pose_covariance();
    EXPECT_LT(after(0, 0) + after(1, 1), before(0, 0) + before(1, 1));
}

TEST(TestEKFSlam, BearingsWrapAroundBehindTheRobot)
{
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update({{0, 2.0, M_PI - 1.0e-3}}); // just to the left of straight behind
    slam.predict(0.0, 0.0);
    // the same landmark, now seen just to the right of straight behind: a bearing of about -pi.
    // Unwrapped, the innovation would be 2 pi and the gate would turn it away
    EXPECT_EQ(slam.update({{0, 2.0, -M_PI + 1.0e-3}}), 1u);
    EXPECT_EQ(slam.n_rejected(), 0u);
    EXPECT_NEAR(slam.landmark(0)[0], -2.0, 1.0e-3);
}

TEST(TestEKFSlam, TheGateTurnsAwayASightingThatCannotBeRight)
{
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update({{0, 2.0, 0.0}});
    const auto before = slam.landmark(0);
    // the same landmark, a metre further away than it can be
    EXPECT_EQ(slam.update({{0, 3.0, 0.0}}), 0u);
    EXPECT_EQ(slam.n_rejected(), 1u);
    EXPECT_DOUBLE_EQ(slam.landmark(0)[0], before[0]);
}

TEST(TestEKFSlam, StaysConsistentAlongANoisyDrive)
{
    // drive 4 m along x past two landmarks, with odometry and sightings as noisy as the filter
    // expects. The errors of the pose and the landmarks stay within 3 sigma
    const EKFSlam::Parameters p{};
    EKFSlam slam({0.0, 0.0, 0.0}, p);
    std::mt19937 rng(3);
    std::normal_distribution<real_t> unit(0.0, 1.0);
    const std::vector<std::array<real_t, 2>> marks{{1.0, 1.0}, {3.0, -1.0}};

    EKFSlam::Pose truth{0.0, 0.0, 0.0};
    for (int step = 0; step < 200; ++step)
    {
        const real_t d = 0.02;
        truth.x += d;
        slam.predict(d + p.distance_noise * std::sqrt(d) * unit(rng),
                     p.turn_drift * std::sqrt(d) * unit(rng));
        if (step % 5 == 0)
        {
            std::vector<EKFSlam::Observation> seen;
            for (uint_t id = 0; id < marks.size(); ++id)
            {
                auto s = sighting(id, truth, marks[id][0], marks[id][1]);
                s.range += p.range_noise * unit(rng);
                s.bearing += p.bearing_noise * unit(rng);
                seen.push_back(s);
            }
            slam.update(seen);
        }
    }
    const auto P = slam.pose_covariance();
    EXPECT_LT(std::abs(slam.pose().x - truth.x), 3.0 * std::sqrt(P(0, 0)));
    EXPECT_LT(std::abs(slam.pose().y - truth.y), 3.0 * std::sqrt(P(1, 1)));
    for (uint_t id = 0; id < marks.size(); ++id)
    {
        const auto C = slam.landmark_covariance(id);
        EXPECT_LT(std::abs(slam.landmark(id)[0] - marks[id][0]), 3.0 * std::sqrt(C(0, 0)));
        EXPECT_LT(std::abs(slam.landmark(id)[1] - marks[id][1]), 3.0 * std::sqrt(C(1, 1)));
    }
    EXPECT_EQ(slam.n_rejected(), 0u);
}

TEST(TestEKFSlamDataAssociation, FirstSightingsAreNewThenTheyAreMatched)
{
    using Kind = EKFSlam::AssociationResult::Kind;
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});

    // three posts, none mapped yet: all new, with ids 0, 1, 2
    const std::vector<EKFSlam::Sighting> first{{2.0, 0.0}, {1.0, M_PI / 2.0}, {3.0, -M_PI / 2.0}};
    const auto added = slam.update_unknown(first);
    EXPECT_EQ(added.n_added, 3u);
    EXPECT_EQ(added.ids, (std::vector<uint_t>{0, 1, 2}));
    EXPECT_EQ(slam.n_landmarks(), 3u);

    // seen again from the same place, in another order: each matched to its own landmark
    const std::vector<EKFSlam::Sighting> again{{3.0, -M_PI / 2.0}, {2.0, 0.0}, {1.0, M_PI / 2.0}};
    const auto matched = slam.update_unknown(again);
    EXPECT_EQ(matched.n_matched, 3u);
    EXPECT_EQ(matched.n_added, 0u);
    EXPECT_EQ(matched.ids, (std::vector<uint_t>{2, 0, 1}));
    for (const auto kind : matched.kinds)
    {
        EXPECT_EQ(kind, Kind::matched);
    }
    EXPECT_EQ(slam.n_landmarks(), 3u);
}

TEST(TestEKFSlamDataAssociation, MahalanobisMeasuresAgainstTheUncertainty)
{
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update_unknown({{2.0, 0.0}});
    const auto &p = slam.parameters();

    // what the estimate expects is no distance at all
    EXPECT_NEAR(slam.mahalanobis(0, {2.0, 0.0}), 0.0, 1.0e-12);

    // a range off by d: the landmark's range variance and the sighting's both count
    const real_t d = 0.1;
    const real_t variance = 2.0 * p.range_noise * p.range_noise;
    EXPECT_NEAR(slam.mahalanobis(0, {2.0 + d, 0.0}), d * d / variance, 1.0e-9);
}

TEST(TestEKFSlamDataAssociation, OneSightingToALandmarkInAScan)
{
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update_unknown({{2.0, 0.0}});

    // two sightings close to the one landmark: the closer is matched, and the other cannot be the
    // same landmark in the same scan. It is too close to it to be sure it is new: dropped
    const auto result = slam.update_unknown({{2.15, 0.0}, {2.02, 0.0}});
    using Kind = EKFSlam::AssociationResult::Kind;
    EXPECT_EQ(result.kinds[1], Kind::matched);
    EXPECT_EQ(result.ids[1], 0u);
    EXPECT_EQ(result.kinds[0], Kind::discarded);
    EXPECT_EQ(result.n_discarded, 1u);
    EXPECT_EQ(slam.n_landmarks(), 1u);
}

TEST(TestEKFSlamDataAssociation, NewIfFarDroppedIfInBetween)
{
    using Kind = EKFSlam::AssociationResult::Kind;
    EKFSlam slam({0.0, 0.0, 0.0}, EKFSlam::Parameters{});
    slam.update_unknown({{2.0, 0.0}});

    EKFSlam::Association a;
    // a sighting between the two gates: neither a match nor surely new
    const real_t between = 0.5 * (a.match_gate + a.new_gate);
    const real_t sd = std::sqrt(2.0) * slam.parameters().range_noise; // of the range's innovation
    const real_t off = std::sqrt(between) * sd;
    ASSERT_GT(slam.mahalanobis(0, {2.0 + off, 0.0}), a.match_gate);
    ASSERT_LT(slam.mahalanobis(0, {2.0 + off, 0.0}), a.new_gate);
    const auto doubtful = slam.update_unknown({{2.0 + off, 0.0}}, a);
    EXPECT_EQ(doubtful.kinds[0], Kind::discarded);
    EXPECT_EQ(slam.n_landmarks(), 1u);

    // one far from it is new, and takes the next id
    const auto far = slam.update_unknown({{4.0, 0.0}}, a);
    EXPECT_EQ(far.kinds[0], Kind::added);
    EXPECT_EQ(far.ids[0], 1u);
    EXPECT_EQ(slam.n_landmarks(), 2u);
}

TEST(TestEKFSlam, RejectsBadNoises)
{
    EKFSlam::Parameters p;
    p.range_noise = 0.0;
    EXPECT_THROW(EKFSlam({0.0, 0.0, 0.0}, p), std::invalid_argument);
}
