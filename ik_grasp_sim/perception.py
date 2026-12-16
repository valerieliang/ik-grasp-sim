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


def convex_segments(points, normals, radius=0.006, smooth_deg=8.0, convex_tol=0.10, min_size=30,
                    sanity_deg=60.0):
    """Convexity-based region growing (a point-level take on LCCP).

    Neighbouring points (closer than `radius`) stay in one segment when the
    surface between them is smooth (normals within `smooth_deg`) or bends
    outward, like the edge of a box. They are cut apart where it bends inward:
    the crease where two objects touch or one rests on another.

    For points i, j with d = (p_i - p_j) / |p_i - p_j|, the surface is convex
    there when n_i . d - n_j . d > 0: the normals point away from each other.
    `convex_tol` keeps depth noise from counting a nearly flat join as convex.
    Concave parts of a single object (a mug's inside) get cut too; with the
    milestone 1 primitives, which are all convex, that never happens. Two
    objects whose visible faces are flush and coplanar (equal boxes side by
    side) look like one smooth surface and stay merged.

    Defaults were tuned on piles from seeds 0-11 (4 and 8 objects, 3 cameras,
    depth noise): IoU >= 0.5 for 92% of visible objects, against 48% with a
    10 mm radius and 15 degrees. The small radius matters most: it only joins
    adjacent 4 mm voxels, so a crease cannot be bridged by a longer edge.
    Experiments use other seeds.
    """
    sanity_cos = np.cos(np.deg2rad(sanity_deg))
    tree = cKDTree(points)
    pairs = tree.query_pairs(radius, output_type="ndarray")
    n = len(points)
    if len(pairs) == 0:
        return []
    i, j = pairs[:, 0], pairs[:, 1]
    ni, nj = normals[i], normals[j]
    d = points[i] - points[j]
    d /= np.linalg.norm(d, axis=1, keepdims=True) + 1e-12
    smooth = np.einsum("ij,ij->i", ni, nj) > np.cos(np.deg2rad(smooth_deg))
    convex = (np.einsum("ij,ij->i", ni, d) - np.einsum("ij,ij->i", nj, d)) > convex_tol
    # Sanity check (from LCCP): when the step d runs nearly along the crease
    # line n_i x n_j, as across a corner where three faces meet, the convexity
    # reading is unreliable, so the join is cut.
    crease = np.cross(ni, nj)
    cn = np.linalg.norm(crease, axis=1)
    along = np.abs(np.einsum("ij,ij->i", crease, d)) > sanity_cos * np.maximum(cn, 1e-12)
    convex &= ~(along & (cn > 1e-3))
    keep = smooth | convex
    g = coo_matrix((np.ones(keep.sum()), (i[keep], j[keep])), shape=(n, n))
    _, lab = connected_components(g, directed=False)
    groups = [np.flatnonzero(lab == c) for c in np.unique(lab)]
    return [g for g in groups if len(g) >= min_size]


SEGMENTERS = ("euclidean", "convex", "oracle")  # "oracle" cuts at ground-truth labels: an upper bound, never a method


def perceive(raw: Cloud, rng, voxel=0.004, segmenter: str = "euclidean") -> PerceptionResult:
    """Crop, downsample, find the table and segment the objects on it.

    segmenter="euclidean" groups points closer than 12 mm (milestone 1);
    "convex" runs convexity-based region growing, which can split objects
    that touch.
    """
    if segmenter not in SEGMENTERS:
        raise ValueError(f"unknown segmenter {segmenter!r}")
    keep = np.all((raw.points > CROP_MIN) & (raw.points < CROP_MAX), axis=1)
    cloud = Cloud(raw.points[keep], raw.view[keep], raw.label[keep])
    cloud = voxel_downsample(cloud, voxel)
    cloud.normals = estimate_normals(cloud.points, cloud.view)
    plane = ransac_plane(cloud.points, rng)
    height = cloud.points @ plane[:3] + plane[3]
    above = height > 0.008
    idx_above = np.flatnonzero(above)
    clusters = []
    if segmenter == "oracle":
        lab = cloud.label[idx_above]
        groups = [np.flatnonzero(lab == g) for g in np.unique(lab[lab >= 0])]
        groups = [g for g in groups if len(g) >= 30]
    elif segmenter == "convex":
        groups = convex_segments(cloud.points[idx_above], cloud.normals[idx_above])
    else:
        groups = euclidean_clusters(cloud.points[idx_above])
    for g in groups:
        ii = idx_above[g]
        clusters.append(Cluster(cloud.points[ii], cloud.normals[ii], cloud.label[ii]))
    return PerceptionResult(cloud, plane, clusters)


@dataclass
class SegmentationScore:
    """How well segments match objects, scored with ground-truth labels.

    visible: objects with at least `min_points` points above the table.
    correct: visible objects whose best-matching segment has IoU >= 0.5.
    merged: segments holding >= 30% of the visible points of two or more objects.
    split: objects whose points are spread over >= 2 segments with >= 20% each.
    """

    visible: int
    correct: int
    merged: int
    split: int
    mean_iou: float


def score_segmentation(perc: PerceptionResult, object_geoms, min_points=30) -> SegmentationScore:
    plane = perc.plane
    full = perc.full
    above = (full.points @ plane[:3] + plane[3]) > 0.008
    labels = full.label[above]
    objs = [g for g in object_geoms if (labels == g).sum() >= min_points]
    seg_labels = [c.label for c in perc.clusters]
    ious, split = [], 0
    for g in objs:
        n_obj = (labels == g).sum()
        inter = np.array([(sl == g).sum() for sl in seg_labels]) if seg_labels else np.zeros(1)
        sizes = np.array([len(sl) for sl in seg_labels]) if seg_labels else np.zeros(1)
        union = sizes + n_obj - inter
        iou = inter / np.maximum(union, 1)
        ious.append(iou.max())
        split += int((inter >= 0.2 * n_obj).sum() >= 2)
    n_vis = {g: (labels == g).sum() for g in objs}
    merged = 0
    for sl in seg_labels:
        owners = sum(1 for g in objs if (sl == g).sum() >= 0.3 * n_vis[g])
        merged += int(owners >= 2)
    ious = np.array(ious)
    return SegmentationScore(len(objs), int((ious >= 0.5).sum()), merged, split,
                             float(ious.mean()) if len(ious) else float("nan"))
