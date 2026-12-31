// Rotation matrices: the elementary rotations, what makes a matrix a rotation, rotating vectors,
// composing rotations, and yaw, pitch and roll angles with gimbal lock. The robot and its sensor
// are those of the frames example.
//
// The rotations are bitsim::geometry's, on bitsim's RealMat3d, so this example needs no Chrono.
// visualising_rotations shows the same rotations in a window, with Chrono.
//
// Usage: rotation_matrices

#include "bitsim/bitsim_consts.h"
#include "bitsim/bitsim_types.h"
#include "bitsim/geometry/rotations.h"
#include "bitsim/utils/io/print_utils.h"

#include <Eigen/LU> // determinant()

#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

namespace rotation_matrices
{

using bitsim::real_t;
using bitsim::RealColVec3d;
using bitsim::RealMat3d;

// The elementary rotations, the checks and the yaw, pitch and roll angles come from bitsim
using namespace bitsim::geometry;
using namespace bitsim::utils::io;

// The same convention as in the frames example: R_AB is the orientation of frame B
// expressed in frame A, so that R_WR * R_RS = R_WS and R_WR * v_R = v_W.
// W is the world frame, R the robot frame and S the sensor frame

const real_t DEG = bitsim::consts::maths::PI / 180.0;

const RealColVec3d X_AXIS(1.0, 0.0, 0.0);
const RealColVec3d Y_AXIS(0.0, 1.0, 0.0);
const RealColVec3d Z_AXIS(0.0, 0.0, 1.0);

// The same robot and sensor mounting position as in the frames example
const RealColVec3d ROBOT_POSITION(2.0, 1.0, 0.0);
const RealColVec3d SENSOR_POSITION(0.0, 0.2, 0.1);

void print_angles(const std::string &name, const YawPitchRoll &angles)
{
    std::cout << "  " << std::left << std::setw(26) << name << " yaw=" << std::fixed
              << std::setprecision(1) << clean(angles.yaw) / DEG
              << " pitch=" << clean(angles.pitch) / DEG << " roll=" << clean(angles.roll) / DEG
              << "\n";
}

// The rotation by angle about the unit axis n, by the axis-angle (Rodrigues) formula
// R = I + sin(angle) K + (1 - cos(angle)) K^2, with K the matrix of the cross product with n
RealMat3d axis_angle(real_t angle, const RealColVec3d &n)
{
    RealMat3d K;
    K << 0.0, -n[2], n[1], //
        n[2], 0.0, -n[0],  //
        -n[1], n[0], 0.0;
    return RealMat3d::Identity() + std::sin(angle) * K + (1.0 - std::cos(angle)) * K * K;
}

void check_identity_matrix()
{
    print_title("0. Is the identity matrix I a rotation matrix?");

    auto tolerance = 1.0e-9;
    auto R = RealMat3d::Identity();
    const auto R_T = R.transpose();
    print_flag("R * R_T = I", same_matrix(R * R_T, RealMat3d::Identity()));
    print_flag("det R = 1", std::abs(R.determinant() - 1.0) < tolerance);

    // we can also check with is_rotation
    print_flag("R is it a rotation matrix", is_rotation(R, tolerance));
}

void elementary_rotations()
{
    print_title("1. Elementary rotations");

    print_matrix("Rx(30)", rot_x(30.0 * DEG));
    print_matrix("Ry(30)", rot_y(30.0 * DEG));
    print_matrix("Rz(30)", rot_z(30.0 * DEG));

    // Each is the turn by 30 degrees about its axis, as the axis-angle formula builds it
    print_flag("same as axis-angle",
               same_matrix(rot_x(30.0 * DEG), axis_angle(30.0 * DEG, X_AXIS)) &&
                   same_matrix(rot_y(30.0 * DEG), axis_angle(30.0 * DEG, Y_AXIS)) &&
                   same_matrix(rot_z(30.0 * DEG), axis_angle(30.0 * DEG, Z_AXIS)));
}

void properties(const RealMat3d &R_WR)
{
    print_title("2. What makes a matrix a rotation");

    // The columns are the axes of the robot frame seen from the world
    print_matrix("R_WR", R_WR);
    print_vector("x axis of R", R_WR.col(0));
    print_vector("y axis of R", R_WR.col(1));
    print_vector("z axis of R", R_WR.col(2));

    print_flag("R_WR is a rotation", is_rotation(R_WR));

    // We do not need to invert the matrix numerically. The transpose is the inverse
    const RealMat3d R_RW = R_WR.transpose();
    print_flag("R_RW * R_WR = I", same_matrix(R_RW * R_WR, RealMat3d::Identity()));

    // Orthogonal but left-handed: this is a mirror image, not something a body can do
    RealMat3d mirror = R_WR;
    mirror.col(2) *= -1.0;
    print_flag("flipped z is a rotation", is_rotation(mirror));

    // Right-handed but it changes lengths
    const RealMat3d scaled = 2.0 * R_WR;
    print_flag("scaled is a rotation", is_rotation(scaled));
}

void rotating_vectors(const RealMat3d &R_WR)
{
    print_title("3. Rotating vectors");

    // Velocity of a robot that drives forward, expressed in the robot frame
    const RealColVec3d v_R(0.5, 0.0, 0.0);
    const RealColVec3d v_W = R_WR * v_R;
    print_vector("v in R", v_R);
    print_vector("v in W", v_W);

    // It is the same vector, written in another frame. Its length does not change
    print_number("length in R", v_R.norm());
    print_number("length in W", v_W.norm());

    // Back to the robot frame with the transpose
    print_vector("v back in R", R_WR.transpose() * v_W);
}

void composing_rotations(const RealMat3d &R_WR)
{
    print_title("4. Composing rotations");

    const RealMat3d turn = rot_z(90.0 * DEG);
    const RealMat3d tilt = rot_y(30.0 * DEG);

    // Turn to the left and then tilt around the y axis of the turned sensor
    const RealMat3d turn_then_tilt = turn * tilt;

    // The other order tilts around the y axis of the robot. Afterwards the
    // sensor looks along that same axis so the tilt only rolls it around its beam
    const RealMat3d tilt_then_turn = tilt * turn;

    print_matrix("Rz(90) * Ry(30)", turn_then_tilt);
    print_matrix("Ry(30) * Rz(90)", tilt_then_turn);

    print_vector("beam of Rz(90) * Ry(30)", turn_then_tilt * X_AXIS);
    print_vector("beam of Ry(30) * Rz(90)", tilt_then_turn * X_AXIS);

    // The first is what we want. The sensor looks to the left and 30 degrees down
    const RealMat3d &R_RS = turn_then_tilt;

    // The inner letters cancel, exactly as they do for frames in the frames example
    const RealMat3d R_WS = R_WR * R_RS;
    const RealColVec3d beam_in_world = R_WS * X_AXIS;
    print_flag("R_WS is a rotation", is_rotation(R_WS));
    print_vector("beam in W", beam_in_world);

    // Where does the beam hit the floor z = 0? The sensor is at the robot's position plus its
    // mounting position, turned into the world
    const RealColVec3d sensor = ROBOT_POSITION + R_WR * SENSOR_POSITION;
    const real_t range = -sensor[2] / beam_in_world[2];
    print_vector("sensor in W", sensor);
    print_vector("beam hits the floor at", sensor + beam_in_world * range);
}

void yaw_pitch_roll()
{
    print_title("5. Yaw, pitch and roll");

    const YawPitchRoll angles{90.0 * DEG, 10.0 * DEG, 5.0 * DEG};
    const RealMat3d R = from_yaw_pitch_roll(angles);
    print_matrix("Rz(90) * Ry(10) * Rx(5)", R);

    // There and back
    print_angles("recovered from R", to_yaw_pitch_roll(R));

    // Gimbal lock. With the pitch at 90 degrees the yaw and the roll turn around
    // the same axis, so only their difference matters. Different angles, same matrix
    const RealMat3d A = from_yaw_pitch_roll({30.0 * DEG, 90.0 * DEG, 0.0});
    const RealMat3d B = from_yaw_pitch_roll({50.0 * DEG, 90.0 * DEG, 20.0 * DEG});
    print_flag("gimbal lock: same matrix", same_matrix(A, B));
}

} // namespace rotation_matrices

int main()
{
    using namespace rotation_matrices;

    // The robot is turned 90 degrees around z, as in the frames example
    const RealMat3d R_WR = rot_z(90.0 * DEG);

    check_identity_matrix();
    elementary_rotations();
    properties(R_WR);
    rotating_vectors(R_WR);
    composing_rotations(R_WR);
    yaw_pitch_roll();
    return 0;
}
