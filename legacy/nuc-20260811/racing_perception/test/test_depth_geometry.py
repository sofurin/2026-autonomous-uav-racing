import numpy as np

from racing_perception.depth_geometry import (
    CameraIntrinsics,
    crop_depth_roi,
    depth_to_point_cloud,
)


def test_projects_valid_depth_pixels_into_camera_coordinates() -> None:
    depth_mm = np.array(
        [
            [1000, 2000, 0],
            [500, 1500, 6000],
        ],
        dtype=np.uint16,
    )
    intrinsics = CameraIntrinsics(fx=100.0, fy=200.0, cx=1.0, cy=0.5)

    points, pixels = depth_to_point_cloud(
        depth_mm,
        intrinsics,
        min_depth_m=0.75,
        max_depth_m=3.0,
    )

    np.testing.assert_array_equal(pixels, np.array([[0, 0], [1, 0], [1, 1]]))
    np.testing.assert_allclose(
        points,
        np.array(
            [
                [-0.01, -0.0025, 1.0],
                [0.00, -0.0050, 2.0],
                [0.00, 0.00375, 1.5],
            ]
        ),
    )


def test_pixel_stride_reduces_the_organized_depth_samples() -> None:
    depth_mm = np.full((4, 4), 1000, dtype=np.uint16)
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=1.5, cy=1.5)

    points, pixels = depth_to_point_cloud(depth_mm, intrinsics, pixel_stride=2)

    assert points.shape == (4, 3)
    np.testing.assert_array_equal(
        pixels,
        np.array([[0, 0], [2, 0], [0, 2], [2, 2]]),
    )


def test_crop_depth_roi_preserves_camera_frame_projection() -> None:
    depth_mm = np.arange(80, dtype=np.uint16).reshape(8, 10)
    intrinsics = CameraIntrinsics(fx=100.0, fy=100.0, cx=5.0, cy=4.0)

    cropped, cropped_intrinsics = crop_depth_roi(
        depth_mm,
        intrinsics,
        x_min_fraction=0.2,
        x_max_fraction=0.8,
        y_min_fraction=0.0,
        y_max_fraction=0.75,
    )

    np.testing.assert_array_equal(cropped, depth_mm[0:6, 2:8])
    assert cropped_intrinsics == CameraIntrinsics(
        fx=100.0,
        fy=100.0,
        cx=3.0,
        cy=4.0,
    )
