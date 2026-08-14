"""Dependency-light Euclidean clustering for filtered point clouds."""

from __future__ import annotations

from collections import defaultdict, deque
from itertools import product

import numpy as np


_NEIGHBOR_OFFSETS = tuple(product((-1, 0, 1), repeat=3))


def euclidean_cluster_indices(
    points: np.ndarray,
    *,
    tolerance: float,
    min_points: int = 1,
    max_points: int | None = None,
) -> list[np.ndarray]:
    """Return original point indices grouped by Euclidean connectivity.

    A spatial hash limits neighbor searches to the current cell and its 26
    adjacent cells. Non-finite points are ignored. Results are ordered by
    descending cluster size and then by their smallest original index.
    """
    cloud = np.asarray(points, dtype=np.float64)
    if cloud.ndim != 2 or cloud.shape[1] != 3:
        raise ValueError("points must have shape (N, 3)")
    if not np.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError("tolerance must be finite and positive")
    if min_points < 1:
        raise ValueError("min_points must be at least one")
    if max_points is not None and max_points < min_points:
        raise ValueError("max_points must be no smaller than min_points")

    finite = np.all(np.isfinite(cloud), axis=1)
    valid_indices = np.flatnonzero(finite)
    if valid_indices.size == 0:
        return []

    cells = np.floor(cloud[valid_indices] / tolerance).astype(np.int64)
    buckets: dict[tuple[int, int, int], list[int]] = defaultdict(list)
    for original_index, cell in zip(valid_indices.tolist(), cells.tolist()):
        buckets[tuple(cell)].append(original_index)

    visited = np.zeros(cloud.shape[0], dtype=bool)
    tolerance_squared = tolerance * tolerance
    clusters: list[np.ndarray] = []

    for seed in valid_indices.tolist():
        if visited[seed]:
            continue
        visited[seed] = True
        pending = deque([seed])
        members: list[int] = []

        while pending:
            current = pending.popleft()
            members.append(current)
            cell = np.floor(cloud[current] / tolerance).astype(np.int64)
            for offset in _NEIGHBOR_OFFSETS:
                neighbor_cell = tuple((cell + offset).tolist())
                for candidate in buckets.get(neighbor_cell, ()):
                    if visited[candidate]:
                        continue
                    delta = cloud[candidate] - cloud[current]
                    if float(delta @ delta) <= tolerance_squared:
                        visited[candidate] = True
                        pending.append(candidate)

        if len(members) < min_points:
            continue
        if max_points is not None and len(members) > max_points:
            continue
        clusters.append(np.asarray(sorted(members), dtype=np.int64))

    clusters.sort(key=lambda cluster: (-cluster.size, int(cluster[0])))
    return clusters
