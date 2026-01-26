import numpy as np
import open3d as o3d
import pytest

from robokudo.utils.o3d_helper import put_obb_on_target_obb, transform_obb_relative_to_obb_center


class TestUtilsO3DHelper(object):

    @pytest.mark.parametrize(["obb1", "obb2", "expected_z"], [
        # Zero center obb1, off center obb2, same extents
        (
            o3d.geometry.OrientedBoundingBox(
                center=np.array([0.0, 0.0, 0.0], dtype=np.float64),
                R=np.eye(3, dtype=np.float64),
                extent=np.array([1.0, 1.0, 1.0], dtype=np.float64)
            ),
            o3d.geometry.OrientedBoundingBox(
                center=np.array([1.0, 1.0, 0.0], dtype=np.float64),
                R=np.eye(3, dtype=np.float64),
                extent=np.array([1.0, 1.0, 1.0], dtype=np.float64)
            ),
            1.0
        ),
        # Off center obb1 and obb2, varying extents
        (
                o3d.geometry.OrientedBoundingBox(
                    center=np.array([1.0, 1.0, 1.0], dtype=np.float64),
                    R=np.eye(3, dtype=np.float64),
                    extent=np.array([2.0, 2.0, 2.0], dtype=np.float64)
                ),
                o3d.geometry.OrientedBoundingBox(
                    center=np.array([1.5, 1.5, 0.5], dtype=np.float64),
                    R=np.eye(3, dtype=np.float64),
                    extent=np.array([3.0, 3.0, 3.0], dtype=np.float64)
                ),
                3.5
        ),
    ])
    def test_put_obb_on_target_obb(self, obb1, obb2, expected_z):
        adjusted_obb = put_obb_on_target_obb(obb2, obb1)

        assert np.all(obb1.center[:2] == adjusted_obb.center[:2]), "x and y were not adjusted correctly"
        assert adjusted_obb.center[2] == expected_z, "z was not adjusted correctly"

    def test_transform_obb_relative_to_obb_center_rotation(self):
        input_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])
        target_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])

        angle = np.pi / 2
        rotation = np.array([
            [np.cos(angle), -np.sin(angle), 0, 0],
            [np.sin(angle), np.cos(angle), 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])

        transformed_obb = transform_obb_relative_to_obb_center(input_obb, target_obb, rotation)

        expected_R = rotation[:3, :3]
        assert np.allclose(transformed_obb.R, expected_R)
        assert np.allclose(transformed_obb.extent, [1, 1, 1])

    def test_transform_obb_relative_to_obb_identity_transform(self):
        input_obb = o3d.geometry.OrientedBoundingBox(center=[1, 2, 3], R=np.eye(3), extent=[1, 1, 1])
        target_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])

        transform = np.eye(4)

        transformed_obb = transform_obb_relative_to_obb_center(input_obb, target_obb, transform)

        assert np.allclose(transformed_obb.center, target_obb.center)
        assert np.allclose(transformed_obb.R, target_obb.R)
        assert np.allclose(transformed_obb.extent, target_obb.extent)

    def test_transform_obb_relative_to_obb_non_identity_target_rotation(self):
        input_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])
        target_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
                                                      extent=[1, 1, 1])

        transform = np.eye(4)

        transformed_obb = transform_obb_relative_to_obb_center(input_obb, target_obb, transform)

        expected_R = target_obb.R
        assert np.allclose(transformed_obb.R, expected_R)
        assert np.allclose(transformed_obb.extent, [1, 1, 1])

    def test_transform_obb_relative_to_obb_invalid_transform_matrix(self):
        input_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])
        target_obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[1, 1, 1])

        transform = np.eye(3)

        with pytest.raises(ValueError):
            transform_obb_relative_to_obb_center(input_obb, target_obb, transform)

