"""Point-cloud perception from scratch: fuse, crop, downsample, RANSAC table
plane, Euclidean clustering and PCA normals.

Ground-truth segmentation labels ride along with the points only so the
evaluation can tell which object a cluster belongs to; no stage here uses them.
"""

from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

CROP_MIN = np.array([0.25, -0.40, -0.05])
CROP_MAX = np.array([0.95, 0.40, 0.30])


@dataclass
class Cloud:
    points: np.ndarray
    view: np.ndarray  # origin of the camera that saw each point
    label: np.ndarray  # ground-truth geom id (evaluation only)
    normals: np.ndarray = None


@dataclass
class Cluster:
    points: np.ndarray
    normals: np.ndarray
    label: np.ndarray

    @property
    def centroid(self):
        return self.points.mean(axis=0)


@dataclass
class PerceptionResult:
    full: Cloud  # cropped, downsampled cloud including the table
    plane: np.ndarray  # (a, b, c, d) with a x + b y + c z + d = 0, normal up
    clusters: list


def voxel_downsample(cloud: Cloud, voxel: float) -> Cloud:
    keys = np.floor(cloud.points / voxel).astype(np.int64)
    _, idx, inv = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    n = len(idx)
    counts = np.bincount(inv, minlength=n)[:, None]
    pts = np.zeros((n, 3))
    np.add.at(pts, inv, cloud.points)
    return Cloud(pts / counts, cloud.view[idx], cloud.label[idx])


def ransac_plane(points, rng, iters=200, thresh=0.006):
    best_inliers, best = None, None
    n = len(points)
    for _ in range(iters):
        s = points[rng.choice(n, 3, replace=False)]
        nrm = np.cross(s[1] - s[0], s[2] - s[0])
        norm = np.linalg.norm(nrm)
        if norm < 1e-9:
            continue
        nrm /= norm
        d = -nrm @ s[0]
        inl = np.abs(points @ nrm + d) < thresh
        if best_inliers is None or inl.sum() > best_inliers.sum():
            best_inliers, best = inl, (nrm, d)
    # Refit to all inliers by least squares (smallest eigenvector).
    p = points[best_inliers]
    c = p.mean(axis=0)
    q = p - c
    nrm = np.linalg.eigh(q.T @ q)[1][:, 0]
    if nrm[2] < 0:
        nrm = -nrm
    return np.append(nrm, -nrm @ c)


def estimate_normals(points, view, k=16):
    tree = cKDTree(points)
    _, nn = tree.query(points, k=min(k, len(points)))
    nb = points[nn]
    nb = nb - nb.mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", nb, nb)
    _, vecs = np.linalg.eigh(cov)
    normals = vecs[:, :, 0]
    flip = np.einsum("ni,ni->n", normals, view - points) < 0
    normals[flip] *= -1
    return normals


def euclidean_clusters(points, radius=0.012, min_size=30):
    tree = cKDTree(points)
    pairs = tree.query_pairs(radius, output_type="ndarray")
    n = len(points)
    g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    _, lab = connected_components(g, directed=False)
    groups = [np.flatnonzero(lab == c) for c in np.unique(lab)]
    return [g for g in groups if len(g) >= min_size]


def perceive(raw: Cloud, rng, voxel=0.004) -> PerceptionResult:
    keep = np.all((raw.points > CROP_MIN) & (raw.points < CROP_MAX), axis=1)
    cloud = Cloud(raw.points[keep], raw.view[keep], raw.label[keep])
    cloud = voxel_downsample(cloud, voxel)
    cloud.normals = estimate_normals(cloud.points, cloud.view)
    plane = ransac_plane(cloud.points, rng)
    height = cloud.points @ plane[:3] + plane[3]
    above = height > 0.008
    idx_above = np.flatnonzero(above)
    clusters = []
    for g in euclidean_clusters(cloud.points[idx_above]):
        ii = idx_above[g]
        clusters.append(Cluster(cloud.points[ii], cloud.normals[ii], cloud.label[ii]))
    return PerceptionResult(cloud, plane, clusters)
