import numpy as np

from racing_perception.euclidean_clustering import euclidean_cluster_indices


def test_separates_objects_and_rejects_isolated_noise() -> None:
    points = np.array(
        [
            [0.00, 0.00, 1.00],
            [0.04, 0.00, 1.00],
            [0.00, 0.04, 1.00],
            [0.04, 0.04, 1.00],
            [1.00, 0.00, 1.00],
            [1.05, 0.00, 1.00],
            [1.00, 0.05, 1.00],
            [3.00, 3.00, 3.00],
        ],
        dtype=np.float64,
    )

    clusters = euclidean_cluster_indices(
        points,
        tolerance=0.10,
        min_points=3,
    )

    assert [cluster.size for cluster in clusters] == [4, 3]
    assert set(clusters[0].tolist()) == {0, 1, 2, 3}
    assert set(clusters[1].tolist()) == {4, 5, 6}


def test_connected_gate_edges_form_one_cluster() -> None:
    samples = np.linspace(-0.5, 0.5, 11)
    top = np.column_stack((samples, np.full_like(samples, 0.5), np.full_like(samples, 2.0)))
    bottom = np.column_stack((samples, np.full_like(samples, -0.5), np.full_like(samples, 2.0)))
    left = np.column_stack((np.full_like(samples, -0.5), samples, np.full_like(samples, 2.0)))
    right = np.column_stack((np.full_like(samples, 0.5), samples, np.full_like(samples, 2.0)))
    gate_points = np.vstack((top, bottom, left, right))

    clusters = euclidean_cluster_indices(
        gate_points,
        tolerance=0.11,
        min_points=20,
    )

    assert len(clusters) == 1
    assert clusters[0].size == gate_points.shape[0]
