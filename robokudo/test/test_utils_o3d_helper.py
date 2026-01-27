import numpy as np
import open3d as o3d
import pytest

import robokudo.cas
from robokudo.utils.o3d_helper import put_obb_on_target_obb, transform_obb_relative_to_obb_center, \
    get_obb_from_size_and_transform, get_2d_corner_points_from_3d_bb, get_2d_bounding_rect_from_3d_bb


class TestUtilsO3DHelper(object):
    @pytest.fixture
    def cas(self):
        cas = robokudo.cas.CAS()
        cam_intrinsics = o3d.camera.PinholeCameraIntrinsic()
        cam_intrinsics.set_intrinsics(
            width=1024,
            height=1280,
            fx=1050.0,
            fy=1050.0,
            cx=639.5,
            cy=479.5
        )
        cas.set(robokudo.cas.CASViews.PC_CAM_INTRINSIC, cam_intrinsics)
        cas.set(robokudo.cas.CASViews.COLOR2DEPTH_RATIO, (1.0, 1.0))
        return cas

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

    def test_get_obb_from_size_and_transform_basic(self):
        bb_size = np.array([1.0, 1.0, 1.0])
        transform = np.eye(4)
        obb = get_obb_from_size_and_transform(bb_size, transform)

        assert isinstance(obb, o3d.geometry.OrientedBoundingBox)
        assert np.allclose(obb.center, [0.0, 0.0, 0.0])
        assert np.allclose(obb.R, np.eye(3))
        assert np.allclose(obb.extent, bb_size)

    def test_get_obb_from_size_and_transform_translated(self):
        bb_size = np.array([2.0, 3.0, 4.0])
        transform = np.eye(4)
        transform[:3, 3] = [1.0, 2.0, 3.0]
        obb = get_obb_from_size_and_transform(bb_size, transform)

        assert isinstance(obb, o3d.geometry.OrientedBoundingBox)
        assert np.allclose(obb.center, [1.0, 2.0, 3.0])
        assert np.allclose(obb.R, np.eye(3))
        assert np.allclose(obb.extent, bb_size)

    def test_get_obb_from_size_and_transform_rotated(self):
        bb_size = np.array([1.0, 1.0, 1.0])
        # Rotated 90 degrees around Z-axis
        rotation = np.array([
            [0.0, -1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])
        obb = get_obb_from_size_and_transform(bb_size, rotation)

        assert isinstance(obb, o3d.geometry.OrientedBoundingBox)
        assert np.allclose(obb.center, [0.0, 0.0, 0.0])
        assert np.allclose(obb.R, rotation[:3, :3])
        assert np.allclose(obb.extent, bb_size)

    def test_get_obb_from_size_and_transform_invalid_size(self):
        bb_size = np.array([1.0, 1.0])
        transform = np.eye(4)
        with pytest.raises(TypeError):
            get_obb_from_size_and_transform(bb_size, transform)

    def test_get_obb_from_size_and_transform_invalid_transform(self):
        bb_size = np.array([1.0, 1.0, 1.0])
        transform = np.eye(3)
        with pytest.raises(IndexError):
            get_obb_from_size_and_transform(bb_size, transform)


    def test_get_2d_corner_points_from_3d_bb_basic_case(self, cas):
        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 1], R=np.eye(3), extent=[1, 1, 1])

        result = get_2d_corner_points_from_3d_bb(cas, obb)

        assert isinstance(result, np.ndarray)
        assert result.shape == (8, 2)
        assert np.all(result ==[[-410, -570], [1689, -570], [-410, 1529], [289, 129], [989, 829], [289, 829], [989, 129], [1689, 1529]]), f"unexpected corner points, did the camera intrinsics change? {result}"

    def test_get_2d_corner_points_from_3d_bb_with_scaling(self, cas):
        cas.set(robokudo.cas.CASViews.COLOR2DEPTH_RATIO, (2.0, 2.0))

        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 1], R=np.eye(3), extent=[1, 1, 1])

        result = get_2d_corner_points_from_3d_bb(cas, obb)

        assert isinstance(result, np.ndarray)
        assert result.shape == (8, 2)
        assert np.all(result == [[-205, -285], [844, -285], [-205, 764], [144, 64], [494, 414], [144, 414], [494, 64], [844, 764]]), f"unexpected corner points, did the camera intrinsics change? {result}"

    def test_get_2d_corner_points_from_3d_bb_far_from_cam(self, cas):
        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 10], R=np.eye(3), extent=[1, 1, 1])

        result = get_2d_corner_points_from_3d_bb(cas, obb)

        assert isinstance(result, np.ndarray)
        assert result.shape == (8, 2)
        assert np.all(result == [[584, 424], [694, 424], [584, 534], [589, 429], [689, 529], [589, 529], [689, 429], [694, 534]]), f"unexpected corner points, did the camera intrinsics change? {result}"

    def test_get_2d_corner_points_from_3d_bb_invalid_intrinsics(self, cas):
        cas.set(robokudo.cas.CASViews.PC_CAM_INTRINSIC, "anything but CameraIntrinsics")

        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 1], R=np.eye(3), extent=[1, 1, 1])

        assert pytest.raises(AssertionError, get_2d_corner_points_from_3d_bb, cas, obb)

    def test_get_2d_corner_points_from_3d_bb_zero_depth(self, cas):
        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 0], R=np.eye(3), extent=[0, 0, 0])

        assert pytest.raises(ValueError, get_2d_corner_points_from_3d_bb, cas, obb)

    def test_get_2d_bounding_rect_from_3d_bb(self, cas):
        obb = o3d.geometry.OrientedBoundingBox(center=[0, 0, 1], R=np.eye(3), extent=[1, 1, 1])

        rect = get_2d_bounding_rect_from_3d_bb(cas, obb)

        assert isinstance(rect, tuple)
        assert len(rect) == 4 # (x, y, w, h)
        assert np.all(rect == (-410, -570, 2100, 2100))
        assert all(isinstance(val, int) for val in rect)

    def test_draw_wireframe_of_obb_into_image(self):
        pass

    def test_get_mask_from_pointcloud(self):
        pass

    def test_scale_o3d_cam_intrinsics(self):
        pass

    def test_o3d_cam_intrinsics_from_ros_cam_info(self):
        pass

    def test_concatenate_clouds(self):
        pass

    def test_get_cloud_from_rgb_depth_and_mask(self):
        pass

    def test_create_line_for_visualization(self):
        pass

    def test_create_sphere_from_translation(self):
        pass
