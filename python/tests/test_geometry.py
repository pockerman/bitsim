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


def test_a_segment_measures_from_its_nearest_point():
    from bitsim.geometry import Segment
    s = Segment((0.0, 0.0), (2.0, 0.0))
    assert s.length() == 2.0 and tuple(s.middle()) == (1.0, 0.0)
    assert s.distance((1.0, 3.0)) == 3.0 and s.distance((-3.0, 4.0)) == 5.0


def test_a_path_finds_its_nearest_segment():
    from bitsim.geometry import Path, Segment
    path = Path([Segment((0, 0), (2, 0)), Segment((2, 0), (2, 2)), Segment((2, 2), (0, 2))])
    assert len(path) == 3 and path.length() == 6.0
    nearest = path.nearest((2.5, 1.0))
    assert nearest.segment == 1 and nearest.distance == pytest.approx(0.5)
    assert Path().distance((0, 0)) == math.inf


def test_a_path_written_to_a_json_file_is_read_back_the_same(tmp_path):
    from bitsim.geometry import Path, Segment, read_path, write_path
    # the sides of a track: the second does not start where the first ends
    path = Path([Segment((0.1, 0.2), (1 / 3, -2 / 7)), Segment((0, 1), (2, 1))])
    filename = str(tmp_path / "track.json")
    write_path(filename, path)
    read = read_path(filename)
    assert [(s.a, s.b) for s in read] == [(s.a, s.b) for s in path]


def test_a_json_path_file_is_its_segments(tmp_path):
    import json
    from bitsim.geometry import read_path
    filename = tmp_path / "track.json"
    filename.write_text(json.dumps({"segments": [{"a": [0, 0], "b": [2, 0]}, {"a": [2, 0], "b": [2, 1.5]}]}))
    path = read_path(str(filename))
    assert len(path) == 2
    assert path.length() == pytest.approx(3.5)


def test_a_file_that_is_not_a_path_is_refused_saying_why(tmp_path):
    from bitsim.geometry import read_path
    filename = tmp_path / "track.json"
    filename.write_text('{"segments": [{"a": [0, 0]}]}')
    with pytest.raises(ValueError, match="segment 0: it has no b"):
        read_path(str(filename))
    with pytest.raises(RuntimeError, match="can't read the path"):
        read_path(str(tmp_path / "missing.json"))
