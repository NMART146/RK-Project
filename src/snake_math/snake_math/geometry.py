import numpy as np


def estimate_orientation(centroids, x_axes, previous=None, up=(0.0, 0.0, 1.0)):
    x = np.mean(x_axes, axis=0)
    if np.linalg.norm(x) < 1e-8:
        x = centroids[0] - centroids[-1]
    _, s, vt = np.linalg.svd(centroids - centroids.mean(axis=0))
    planar = s[1] > max(1e-6, s[0] * 1e-3)
    z = vt[2] if planar else np.array(up) - (x @ up) / (x @ x) * x
    if z @ (up if previous is None else previous[:, 2]) < 0:
        z = -z
    if planar:
        x = x - (x @ z) * z
    y = np.cross(z, x)
    x, y = x / np.linalg.norm(x), y / np.linalg.norm(y)
    return np.column_stack((x, y, np.cross(x, y)))
