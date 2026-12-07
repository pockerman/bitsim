#include "bitsim/bitsim_config.h"
#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/rotations.h"

#ifdef BITSIM_CHRONO
#include <chrono/core/ChMatrix33.h>
#include <chrono/core/ChVector3.h>
#endif
#include <gtest/gtest.h>

#include <cmath>

namespace
{
using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::RealMat3d;
using namespace bitsim::geometry;

const real_t DEG = bitsim::consts::maths::PI / 180.0;
const real_t TOL = 1.0e-12;

// The rotation by angle about the unit axis n, by the axis-angle (Rodrigues) formula
// R = I + sin(angle) K + (1 - cos(angle)) K^2, K the cross-product matrix of n
RealMat3d axis_angle(real_t angle, const RealColVec3d &n)
{
    RealMat3d K;
    K << 0.0, -n[2], n[1], //
        n[2], 0.0, -n[0],  //
        -n[1], n[0], 0.0;
    return RealMat3d::Identity() + std::sin(angle) * K + (1.0 - std::cos(angle)) * K * K;
}
} // namespace

TEST(TestRotations, ElementaryRotationsAreTurnsAboutTheAxes)
{
    EXPECT_TRUE(same_matrix(rot_x(30.0 * DEG), axis_angle(30.0 * DEG, RealColVec3d(1, 0, 0))));
    EXPECT_TRUE(same_matrix(rot_y(30.0 * DEG), axis_angle(30.0 * DEG, RealColVec3d(0, 1, 0))));
    EXPECT_TRUE(same_matrix(rot_z(30.0 * DEG), axis_angle(30.0 * DEG, RealColVec3d(0, 0, 1))));
}

TEST(TestRotations, RotZTurnsXIntoY)
{
    const RealColVec3d v = rot_z(90.0 * DEG) * RealColVec3d(1.0, 0.0, 0.0);
    EXPECT_NEAR(v[0], 0.0, TOL);
    EXPECT_NEAR(v[1], 1.0, TOL);
    EXPECT_NEAR(v[2], 0.0, TOL);
}

TEST(TestRotations, IsRotation)
{
    const RealMat3d R = rot_z(20.0 * DEG) * rot_y(-35.0 * DEG) * rot_x(70.0 * DEG);
    EXPECT_TRUE(is_rotation(R));

    // orthogonal but left-handed
    RealMat3d mirror = R;
    mirror.col(2) *= -1.0;
    EXPECT_FALSE(is_rotation(mirror));

    // right-handed but it scales
    const RealMat3d scaled = 2.0 * R;
    EXPECT_FALSE(is_rotation(scaled));
}

TEST(TestRotations, YawPitchRollRoundTrip)
{
    const YawPitchRoll angles{40.0 * DEG, -25.0 * DEG, 60.0 * DEG};
    const RealMat3d R = from_yaw_pitch_roll(angles);
    EXPECT_TRUE(same_matrix(R, rot_z(angles.yaw) * rot_y(angles.pitch) * rot_x(angles.roll)));

    const YawPitchRoll back = to_yaw_pitch_roll(R);
    EXPECT_NEAR(back.yaw, angles.yaw, TOL);
    EXPECT_NEAR(back.pitch, angles.pitch, TOL);
    EXPECT_NEAR(back.roll, angles.roll, TOL);
}

TEST(TestRotations, GimbalLockLosesYawMinusRoll)
{
    // At a pitch of 90 degrees only yaw - roll matters, so two different triples give the
    // same matrix
    const RealMat3d A = from_yaw_pitch_roll({30.0 * DEG, 90.0 * DEG, 10.0 * DEG});
    const RealMat3d B = from_yaw_pitch_roll({50.0 * DEG, 90.0 * DEG, 30.0 * DEG});
    EXPECT_TRUE(same_matrix(A, B, 1.0e-9));
}

#ifdef BITSIM_CHRONO
TEST(TestRotations, ChronoMatricesConvertBothWays)
{
    using chrono::ChMatrix33d;
    using chrono::ChVector3d;
    // Chrono's matrix of an angle and an axis is bitsim's elementary rotation
    EXPECT_TRUE(same_matrix(rot_x(30.0 * DEG), ChMatrix33d(30.0 * DEG, ChVector3d(1, 0, 0))));
    EXPECT_TRUE(same_matrix(rot_z(30.0 * DEG), ChMatrix33d(30.0 * DEG, ChVector3d(0, 0, 1))));
    // and a RealMat3d becomes a ChMatrix33d, which rotates Chrono's vectors
    const ChMatrix33d R = rot_z(90.0 * DEG);
    const ChVector3d v = R * ChVector3d(1.0, 0.0, 0.0);
    EXPECT_NEAR(v.y(), 1.0, TOL);
}
#endif
