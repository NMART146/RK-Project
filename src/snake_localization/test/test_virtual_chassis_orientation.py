import numpy as np

from snake_math.geometry import (
    estimate_orientation,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_to_rpy,
)


def assert_rotation_matrix(rotation):
    assert np.allclose(rotation.T @ rotation, np.eye(3), atol=1.0e-8)
    assert np.isclose(np.linalg.det(rotation), 1.0, atol=1.0e-8)


def test_straight_snake_heading_gives_yaw():
    heading = np.radians(35.0)
    direction = np.array([np.cos(heading), np.sin(heading), 0.0])
    centroids = np.array([i * 0.1 * direction for i in range(10)])
    link_axes = np.tile(direction, (10, 1))

    rotation = estimate_orientation(centroids, link_axes)
    roll, pitch, yaw = np.degrees(rotation_to_rpy(rotation))

    assert abs(roll) < 1.0e-7
    assert abs(pitch) < 1.0e-7
    assert np.isclose(yaw, 35.0, atol=1.0e-7)
    assert_rotation_matrix(rotation)


def test_straight_snake_preserves_pitch_and_yaw():
    pitch_up = np.radians(20.0)
    yaw = np.radians(30.0)
    direction = np.array([
        np.cos(pitch_up) * np.cos(yaw),
        np.cos(pitch_up) * np.sin(yaw),
        np.sin(pitch_up),
    ])
    centroids = np.array([i * 0.1 * direction for i in range(10)])
    link_axes = np.tile(direction, (10, 1))

    rotation = estimate_orientation(centroids, link_axes)
    roll, pitch, estimated_yaw = np.degrees(rotation_to_rpy(rotation))

    assert abs(roll) < 1.0e-7
    assert np.isclose(pitch, -20.0, atol=1.0e-7)
    assert np.isclose(estimated_yaw, 30.0, atol=1.0e-7)
    assert_rotation_matrix(rotation)


def test_flat_bend_uses_body_plane_normal():
    angles = np.linspace(0.0, np.pi / 2.0, 10)
    centroids = np.column_stack((np.cos(angles), np.sin(angles),
                                 np.zeros_like(angles)))
    link_axes = np.column_stack((np.cos(angles), np.sin(angles),
                                 np.zeros_like(angles)))

    rotation = estimate_orientation(centroids, link_axes)
    roll, pitch, yaw = np.degrees(rotation_to_rpy(rotation))

    assert abs(roll) < 1.0e-7
    assert abs(pitch) < 1.0e-7
    assert np.isclose(yaw, 45.0, atol=1.0e-7)
    assert_rotation_matrix(rotation)


def test_quaternion_round_trip():
    direction = np.tile([1.0, 0.0, 0.0], (10, 1))
    centroids = np.array([[i * 0.1, 0.0, 0.0] for i in range(10)])
    rotation = estimate_orientation(centroids, direction)

    quaternion = matrix_to_quaternion(rotation)
    reconstructed = quaternion_to_matrix(quaternion)

    assert np.allclose(reconstructed, rotation, atol=1.0e-8)
