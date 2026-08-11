import numpy as np

from racing_perception.ros_helpers import depth_buffer_to_array, normal_to_quaternion


def test_depth_buffer_respects_row_padding() -> None:
    rows = np.array(
        [
            [1000, 2000, 9999],
            [3000, 4000, 9999],
        ],
        dtype="<u2",
    )

    depth = depth_buffer_to_array(
        rows.tobytes(),
        width=2,
        height=2,
        step=6,
        is_bigendian=False,
    )

    np.testing.assert_array_equal(depth, np.array([[1000, 2000], [3000, 4000]]))


def test_quaternion_rotates_positive_z_axis_to_gate_normal() -> None:
    normal = np.array([0.30, -0.40, -0.8660254])
    normal /= np.linalg.norm(normal)

    x, y, z, w = normal_to_quaternion(normal)
    quaternion_vector = np.array([x, y, z])
    rotated = (
        2.0 * np.dot(quaternion_vector, np.array([0.0, 0.0, 1.0])) * quaternion_vector
        + (w * w - np.dot(quaternion_vector, quaternion_vector)) * np.array([0.0, 0.0, 1.0])
        + 2.0 * w * np.cross(quaternion_vector, np.array([0.0, 0.0, 1.0]))
    )

    np.testing.assert_allclose(rotated, normal, atol=1e-7)
