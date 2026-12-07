"""Rotation matrices: the elementary rotations, what makes a matrix a rotation, rotating
vectors, composing rotations, and yaw, pitch and roll angles with gimbal lock. The robot and its
sensor are those of the frames example.

The rotations are bitsim.geometry's. visualising_rotations shows the same rotations in a
window, with Chrono.

The Python version of rotation_matrices.cpp; it prints the same.

Usage: python rotation_matrices.py
"""

import math

import numpy as np

from bitsim.geometry import (YawPitchRoll, from_yaw_pitch_roll, is_rotation, rot_x, rot_y, rot_z,
                             same_matrix, to_yaw_pitch_roll)
from bitsim.printing import clean, print_flag, print_matrix, print_number, print_title, print_vector

# The same convention as in the frames example: R_AB is the orientation of frame B expressed in
# frame A, so that R_WR @ R_RS = R_WS and R_WR @ v_R = v_W. W is the world frame, R the robot
# frame and S the sensor frame

DEG = math.pi / 180.0

X_AXIS = np.array([1.0, 0.0, 0.0])
Y_AXIS = np.array([0.0, 1.0, 0.0])
Z_AXIS = np.array([0.0, 0.0, 1.0])

# The same robot and sensor mounting position as in the frames example
ROBOT_POSITION = np.array([2.0, 1.0, 0.0])
SENSOR_POSITION = np.array([0.0, 0.2, 0.1])


def print_angles(name, angles):
    print(f"  {name:<26} yaw={clean(angles.yaw) / DEG:.1f} pitch={clean(angles.pitch) / DEG:.1f} "
          f"roll={clean(angles.roll) / DEG:.1f}")


def axis_angle(angle, n):
    """The rotation by angle about the unit axis n, by the axis-angle (Rodrigues) formula
    R = I + sin(angle) K + (1 - cos(angle)) K^2, with K the matrix of the cross product with n"""
    K = np.array([[0.0, -n[2], n[1]], [n[2], 0.0, -n[0]], [-n[1], n[0], 0.0]])
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * K @ K


def elementary_rotations():
    print_title("1. Elementary rotations")
    print_matrix("Rx(30)", rot_x(30.0 * DEG))
    print_matrix("Ry(30)", rot_y(30.0 * DEG))
    print_matrix("Rz(30)", rot_z(30.0 * DEG))
    # Each is the turn by 30 degrees about its axis, as the axis-angle formula builds it
    print_flag("same as axis-angle",
               same_matrix(rot_x(30.0 * DEG), axis_angle(30.0 * DEG, X_AXIS)) and
               same_matrix(rot_y(30.0 * DEG), axis_angle(30.0 * DEG, Y_AXIS)) and
               same_matrix(rot_z(30.0 * DEG), axis_angle(30.0 * DEG, Z_AXIS)))


def properties(R_WR):
    print_title("2. What makes a matrix a rotation")
    # The columns are the axes of the robot frame seen from the world
    print_matrix("R_WR", R_WR)
    print_vector("x axis of R", R_WR[:, 0])
    print_vector("y axis of R", R_WR[:, 1])
    print_vector("z axis of R", R_WR[:, 2])
    print_flag("R_WR is a rotation", is_rotation(R_WR))
    # We do not need to invert the matrix numerically. The transpose is the inverse
    R_RW = R_WR.T
    print_flag("R_RW * R_WR = I", same_matrix(R_RW @ R_WR, np.eye(3)))
    # Orthogonal but left-handed: this is a mirror image, not something a body can do
    mirror = R_WR.copy()
    mirror[:, 2] *= -1.0
    print_flag("flipped z is a rotation", is_rotation(mirror))
    # Right-handed but it changes lengths
    print_flag("scaled is a rotation", is_rotation(2.0 * R_WR))


def rotating_vectors(R_WR):
    print_title("3. Rotating vectors")
    # Velocity of a robot that drives forward, expressed in the robot frame
    v_R = np.array([0.5, 0.0, 0.0])
    v_W = R_WR @ v_R
    print_vector("v in R", v_R)
    print_vector("v in W", v_W)
    # It is the same vector, written in another frame. Its length does not change
    print_number("length in R", np.linalg.norm(v_R))
    print_number("length in W", np.linalg.norm(v_W))
    # Back to the robot frame with the transpose
    print_vector("v back in R", R_WR.T @ v_W)


def composing_rotations(R_WR):
    print_title("4. Composing rotations")
    turn = rot_z(90.0 * DEG)
    tilt = rot_y(30.0 * DEG)
    # Turn to the left and then tilt around the y axis of the turned sensor
    turn_then_tilt = turn @ tilt
    # The other order tilts around the y axis of the robot. Afterwards the sensor looks along
    # that same axis so the tilt only rolls it around its beam
    tilt_then_turn = tilt @ turn
    print_matrix("Rz(90) * Ry(30)", turn_then_tilt)
    print_matrix("Ry(30) * Rz(90)", tilt_then_turn)
    print_vector("beam of Rz(90) * Ry(30)", turn_then_tilt @ X_AXIS)
    print_vector("beam of Ry(30) * Rz(90)", tilt_then_turn @ X_AXIS)

    # The first is what we want. The sensor looks to the left and 30 degrees down
    R_RS = turn_then_tilt
    # The inner letters cancel, exactly as they do for frames in the frames example
    R_WS = R_WR @ R_RS
    beam_in_world = R_WS @ X_AXIS
    print_flag("R_WS is a rotation", is_rotation(R_WS))
    print_vector("beam in W", beam_in_world)
    # Where does the beam hit the floor z = 0? The sensor is at the robot's position plus its
    # mounting position, turned into the world
    sensor = ROBOT_POSITION + R_WR @ SENSOR_POSITION
    distance = -sensor[2] / beam_in_world[2]
    print_vector("sensor in W", sensor)
    print_vector("beam hits the floor at", sensor + beam_in_world * distance)


def yaw_pitch_roll():
    print_title("5. Yaw, pitch and roll")
    angles = YawPitchRoll(90.0 * DEG, 10.0 * DEG, 5.0 * DEG)
    R = from_yaw_pitch_roll(angles)
    print_matrix("Rz(90) * Ry(10) * Rx(5)", R)
    # There and back
    print_angles("recovered from R", to_yaw_pitch_roll(R))
    # Gimbal lock. With the pitch at 90 degrees the yaw and the roll turn around the same axis,
    # so only their difference matters. Different angles, same matrix
    A = from_yaw_pitch_roll(YawPitchRoll(30.0 * DEG, 90.0 * DEG, 0.0))
    B = from_yaw_pitch_roll(YawPitchRoll(50.0 * DEG, 90.0 * DEG, 20.0 * DEG))
    print_flag("gimbal lock: same matrix", same_matrix(A, B))


def main():
    # The robot is turned 90 degrees around z, as in the frames example
    R_WR = rot_z(90.0 * DEG)
    elementary_rotations()
    properties(R_WR)
    rotating_vectors(R_WR)
    composing_rotations(R_WR)
    yaw_pitch_roll()


if __name__ == "__main__":
    main()
