import numpy as np


def quaternion_to_matrix(q):
    x, y, z, w = q
    norm = np.linalg.norm([x, y, z, w])
    if norm < 1.0e-12:
        raise ValueError('Received a zero-length transform quaternion.')
    x, y, z, w = np.array([x, y, z, w]) / norm

    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),
         2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z),
         2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w),
         1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quaternion(matrix):
    m = matrix
    trace = np.trace(m)

    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2]))
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
        w = (m[2, 1] - m[1, 2]) / s
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(max(0.0, 1.0 + m[1, 1] - m[0, 0] - m[2, 2]))
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
        w = (m[0, 2] - m[2, 0]) / s
    else:
        s = 2.0 * np.sqrt(max(0.0, 1.0 + m[2, 2] - m[0, 0] - m[1, 1]))
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
        w = (m[1, 0] - m[0, 1]) / s

    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return q


def estimate_orientation(centroids, link_x_axes, previous_rotation=None,
                         world_up=None):
    centroids = np.asarray(centroids, dtype=float)
    link_x_axes = np.asarray(link_x_axes, dtype=float)
    up = np.array([0.0, 0.0, 1.0]) if world_up is None else np.asarray(world_up)

    if centroids.ndim != 2 or centroids.shape[1] != 3 or len(centroids) < 3:
        raise ValueError('At least three 3D link centroids are required.')
    if link_x_axes.shape != centroids.shape:
        raise ValueError('One 3D local X axis is required for each link.')

    forward = np.mean(link_x_axes, axis=0)
    if np.linalg.norm(forward) < 1.0e-8:
        forward = centroids[0] - centroids[-1]
    if np.linalg.norm(forward) < 1.0e-8:
        if previous_rotation is None:
            raise ValueError('Cannot determine the snake forward direction.')
        forward = previous_rotation[:, 0]
    forward /= np.linalg.norm(forward)

    centered = centroids - np.mean(centroids, axis=0)
    _, singular_values, vt = np.linalg.svd(centered, full_matrices=False)
    plane_is_observable = (
        len(singular_values) >= 2 and
        singular_values[1] > max(1.0e-6, singular_values[0] * 1.0e-3)
    )

    if plane_is_observable:
        z_axis = vt[-1, :].copy()
    else:
        x_axis = forward.copy()
        z_axis = up - np.dot(up, x_axis) * x_axis
        if np.linalg.norm(z_axis) < 1.0e-8:
            if previous_rotation is None:
                z_axis = np.array([0.0, 1.0, 0.0])
            else:
                z_axis = previous_rotation[:, 2].copy()

    z_axis /= np.linalg.norm(z_axis)

    if previous_rotation is None:
        if np.dot(z_axis, up) < 0.0:
            z_axis *= -1.0
    elif np.dot(z_axis, previous_rotation[:, 2]) < 0.0:
        z_axis *= -1.0

    if plane_is_observable:
        x_axis = forward - np.dot(forward, z_axis) * z_axis
        if np.linalg.norm(x_axis) < 1.0e-8:
            if previous_rotation is not None:
                x_axis = previous_rotation[:, 0] - (
                    np.dot(previous_rotation[:, 0], z_axis) * z_axis
                )
            if np.linalg.norm(x_axis) < 1.0e-8:
                raise ValueError('Forward direction is parallel to body normal.')
        x_axis /= np.linalg.norm(x_axis)

    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    z_axis = np.cross(x_axis, y_axis)
    z_axis /= np.linalg.norm(z_axis)

    rotation = np.column_stack((x_axis, y_axis, z_axis))
    return rotation


def rotation_to_rpy(rotation):
    pitch = np.arcsin(np.clip(-rotation[2, 0], -1.0, 1.0))
    roll = np.arctan2(rotation[2, 1], rotation[2, 2])
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    return float(roll), float(pitch), float(yaw)
