"""bitsim.geometry: rotation matrices and yaw, pitch and roll."""

import math

import numpy as np
import pytest

from bitsim.geometry import (YawPitchRoll, from_yaw_pitch_roll, is_rotation, rot_x, rot_y, rot_z,
                             same_matrix, to_yaw_pitch_roll)

DEG = math.pi / 180.0


def test_rot_z_turns_x_into_y():
    assert rot_z(90.0 * DEG) @ np.array([1.0, 0.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0])


def test_a_rotation_is_orthogonal_and_right_handed():
    R = rot_z(20.0 * DEG) @ rot_y(-35.0 * DEG) @ rot_x(70.0 * DEG)
    assert is_rotation(R)
    mirror = R.copy()
    mirror[:, 2] *= -1.0
    assert not is_rotation(mirror) and not is_rotation(2.0 * R)


def test_yaw_pitch_roll_there_and_back():
    angles = YawPitchRoll(yaw=40.0 * DEG, pitch=-25.0 * DEG, roll=60.0 * DEG)
    R = from_yaw_pitch_roll(angles)
    assert same_matrix(R, rot_z(angles.yaw) @ rot_y(angles.pitch) @ rot_x(angles.roll))
    assert tuple(to_yaw_pitch_roll(R)) == pytest.approx(tuple(angles))


def test_gimbal_lock_loses_yaw_minus_roll():
    A = from_yaw_pitch_roll(YawPitchRoll(30.0 * DEG, 90.0 * DEG, 10.0 * DEG))
    B = from_yaw_pitch_roll(YawPitchRoll(50.0 * DEG, 90.0 * DEG, 30.0 * DEG))
    assert same_matrix(A, B)
