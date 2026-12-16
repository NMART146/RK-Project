import numpy as np
from scipy.spatial.transform import Rotation

from snake_math.geometry import estimate_orientation


def check(centroids, x_axes, expected):
    rotation = estimate_orientation(centroids, x_axes)
    assert np.allclose(rotation.T @ rotation, np.eye(3))
    assert np.allclose(Rotation.from_matrix(rotation).as_euler('xyz', degrees=True), expected, atol=1e-6)


def test_straight_snake():
    direction = Rotation.from_euler('yz', [-20, 30], degrees=True).apply([1, 0, 0])
    check(np.outer(np.arange(10) * 0.1, direction), np.tile(direction, (10, 1)), [0, -20, 30])


def test_flat_bend():
    angles = np.linspace(0, np.pi / 2, 10)
    points = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(10)))
    check(points, points, [0, 0, 45])
