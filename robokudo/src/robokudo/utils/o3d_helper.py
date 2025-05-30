"""Open3D helper utilities for Robokudo.

This module provides helper functions for working with Open3D geometries and cameras.
It supports:

* Oriented bounding box operations
* Point cloud manipulation
* Camera intrinsics handling
* 2D-3D projections
* Visualization utilities

The module integrates with:
* Open3D for 3D geometry operations
* OpenCV for image operations
* NumPy for numerical computations
* ROS for camera info conversion
"""

import cv2
import numpy
import numpy as np
import numpy.typing as npt
import open3d as o3d

import robokudo.utils.transform


def put_obb_on_target_obb(input_obb: o3d.geometry.OrientedBoundingBox,
                         target_obb: o3d.geometry.OrientedBoundingBox) -> o3d.geometry.OrientedBoundingBox:
    """Place one oriented bounding box on top of another.

    Places input_obb on top of target_obb by aligning their centers and
    adjusting height based on extents. Assumes positive Z is up.

    :param input_obb: Bounding box to place
    :type input_obb: o3d.geometry.OrientedBoundingBox
    :param target_obb: Target bounding box to place on
    :type target_obb: o3d.geometry.OrientedBoundingBox
    :return: Transformed input bounding box
    :rtype: o3d.geometry.OrientedBoundingBox
    """
    put_on_translation = numpy.eye(4)
    # set the z(height) based on the extents of the input_obb
    # OBB origins are center of bounds
    put_on_translation[2, 3] = input_obb.extent[2] / 2 + target_obb.extent[2] / 2

    return transform_obb_relative_to_obb_center(input_obb, target_obb, put_on_translation)


def transform_obb_relative_to_obb_center(input_obb: o3d.geometry.OrientedBoundingBox,
                                       target_obb: o3d.geometry.OrientedBoundingBox,
                                       transform: npt.NDArray) -> o3d.geometry.OrientedBoundingBox:
    """Transform bounding box relative to another's center.

    :param input_obb: Bounding box to transform
    :type input_obb: o3d.geometry.OrientedBoundingBox
    :param target_obb: Reference bounding box
    :type target_obb: o3d.geometry.OrientedBoundingBox
    :param transform: 4x4 transform matrix relative to target center
    :type transform: npt.NDArray
    :return: Transformed bounding box
    :rtype: o3d.geometry.OrientedBoundingBox
    """
    target_obb_transform = robokudo.utils.transform.get_transform_matrix(target_obb.R, target_obb.center)
    input_to_target_transform = np.matmul(target_obb_transform, transform)

    # Build a new OBB from the input_obb by reusing the size
    # of the input OBB and then use the transformation we computed
    transformed_obb = o3d.geometry.OrientedBoundingBox(center=input_to_target_transform[:3, 3],
                                                       R=input_to_target_transform[:3, :3],
                                                       extent=input_obb.extent)
    return transformed_obb


def get_obb_from_size_and_transform(bb_size: npt.NDArray, transform: npt.NDArray) -> o3d.geometry.OrientedBoundingBox:
    """Create oriented bounding box from size and transform.

    :param bb_size: Box dimensions [x,y,z]
    :type bb_size: npt.NDArray
    :param transform: 4x4 transform matrix
    :type transform: npt.NDArray
    :return: Oriented bounding box
    :rtype: o3d.geometry.OrientedBoundingBox
    """
    return o3d.geometry.OrientedBoundingBox(
        center=robokudo.utils.transform.get_translation_from_transform_matrix(transform),
        R=robokudo.utils.transform.get_rotation_from_transform_matrix(transform),
        extent=bb_size)


def get_2d_corner_points_from_3d_bb(cas: robokudo.cas.CAS,
                                    object_bb: o3d.geometry.OrientedBoundingBox) -> npt.NDArray:
    """Project 3D bounding box corners to 2D image points.

    :param cas: CAS containing camera parameters
    :type cas: robokudo.cas.CAS
    :param object_bb: 3D bounding box to project
    :type object_bb: o3d.geometry.OrientedBoundingBox
    :return: Array of 2D corner points
    :rtype: npt.NDArray
    """
    # Create the 2D Boundingbox/ROI based on the OBB
    pc_cam_intrinsics = cas.get(robokudo.cas.CASViews.PC_CAM_INTRINSIC)
    assert (isinstance(pc_cam_intrinsics, o3d.camera.PinholeCameraIntrinsic))
    k = pc_cam_intrinsics.intrinsic_matrix
    corner_points = numpy.asarray(object_bb.get_box_points())
    uvd = corner_points @ k.T
    corner_points_in_2d_x = (uvd[:, 0] / uvd[:, 2]).astype(int)
    corner_points_in_2d_y = (uvd[:, 1] / uvd[:, 2]).astype(int)
    # We have to respect the ratio of the depth and rgb image to properly project back.
    # Invert from RGB-> Depth to Depth->RGB
    color2depth_ratio = cas.get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)
    depth2color_ratio = (1 / color2depth_ratio[0], 1 / color2depth_ratio[1])
    x_scaled = (corner_points_in_2d_x * depth2color_ratio[0]).astype(int)
    y_scaled = (corner_points_in_2d_y * depth2color_ratio[1]).astype(int)
    corner_points_in_2d_xy = numpy.stack((x_scaled, y_scaled), axis=1)
    return corner_points_in_2d_xy


def get_2d_bounding_rect_from_3d_bb(cas: robokudo.cas.CAS,
                                    object_bb: o3d.geometry.OrientedBoundingBox) -> cv2.boundingRect:
    """Get 2D bounding rectangle from 3D bounding box projection.

    Projects 3D box to image plane and finds enclosing rectangle.

    :param cas: CAS containing camera parameters
    :type cas: robokudo.cas.CAS
    :param object_bb: 3D bounding box to project
    :type object_bb: o3d.geometry.OrientedBoundingBox
    :return: OpenCV bounding rectangle (x,y,w,h)
    :rtype: cv2.boundingRect
    """
    corner_points_in_2d_xy = get_2d_corner_points_from_3d_bb(cas, object_bb)
    # 0: x, 1: y, 2: w, 3: h
    return cv2.boundingRect(corner_points_in_2d_xy)


def draw_wireframe_of_obb_into_image(cas: robokudo.cas.CAS, image: npt.NDArray,
                                     obb: o3d.geometry.OrientedBoundingBox) -> None:
    """Draw 3D bounding box wireframe on image.

    Projects 3D box edges to image plane and draws lines.

    :param cas: CAS containing camera parameters
    :type cas: robokudo.cas.CAS
    :param image: Image to draw on
    :type image: npt.NDArray
    :param obb: 3D bounding box to visualize
    :type obb: o3d.geometry.OrientedBoundingBox
    """
    projected_corners = robokudo.utils.o3d_helper.get_2d_corner_points_from_3d_bb(cas, obb)
    edges = [
        (0, 1), (1, 7), (7, 2), (2, 0),  # Bottom face edges
        (3, 6), (6, 4), (4, 5), (5, 3),  # Top face edges
        (0, 3), (1, 6), (2, 5), (7, 4)  # Vertical edges
    ]

    for edge in edges:
        pt1 = tuple(projected_corners[edge[0]])
        pt2 = tuple(projected_corners[edge[1]])
        cv2.line(image, pt1, pt2, (0, 255, 0), 2)


def get_mask_from_pointcloud(input_cloud: o3d.geometry.PointCloud,
                           ref_image: npt.NDArray,
                           cam_intrinsics: o3d.camera.PinholeCameraIntrinsic,
                           mask_scale_factor: float = None,
                           crop_to_ref: bool = None) -> npt.NDArray:
    """Generate binary mask by projecting point cloud to image.

    :param input_cloud: Point cloud to project
    :type input_cloud: o3d.geometry.PointCloud
    :param ref_image: Reference image for mask dimensions
    :type ref_image: npt.NDArray
    :param cam_intrinsics: Camera intrinsics for projection
    :type cam_intrinsics: o3d.camera.PinholeCameraIntrinsic
    :param mask_scale_factor: Scale factor for mask resolution
    :type mask_scale_factor: float, optional
    :param crop_to_ref: Whether to crop mask to reference image size
    :type crop_to_ref: bool, optional
    :return: Binary mask image
    :rtype: npt.NDArray
    """
    K = cam_intrinsics.intrinsic_matrix
    cropped_3d_points = numpy.asarray(input_cloud.points)
    uvd = cropped_3d_points @ K.T
    cropped_x = (uvd[:, 0] / uvd[:, 2]).astype(int)
    cropped_y = (uvd[:, 1] / uvd[:, 2]).astype(int)
    height, width, d = ref_image.shape
    mask = numpy.zeros((height, width, d), numpy.uint8)
    mask[cropped_y, cropped_x] = (255, 255, 255)

    if mask_scale_factor:
        mask = cv2.resize(mask, None, fx=mask_scale_factor, fy=mask_scale_factor, interpolation=cv2.INTER_NEAREST)

    if crop_to_ref:
        mask = mask[0: height, 0: width]

    return mask


def scale_o3d_cam_intrinsics(cam_intrinsic: o3d.camera.PinholeCameraIntrinsic,
                             scalex: float, scaley: float) -> o3d.camera.PinholeCameraIntrinsic:
    """Scale camera intrinsics by x and y factors.

    Creates new camera intrinsics by scaling parameters:
    * width = width * scalex
    * height = height * scaley
    * fx = fx * scalex
    * cx = cx * scalex
    * fy = fy * scaley
    * cy = cy * scaley

    :param cam_intrinsic: Original camera intrinsics
    :type cam_intrinsic: o3d.camera.PinholeCameraIntrinsic
    :param scalex: Scale factor for width/x parameters
    :type scalex: float
    :param scaley: Scale factor for height/y parameters
    :type scaley: float
    :return: Scaled camera intrinsics
    :rtype: o3d.camera.PinholeCameraIntrinsic
    """
    new_cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()

    width = int(cam_intrinsic.width * scalex)
    height = int(cam_intrinsic.height * scaley)
    fx = cam_intrinsic.intrinsic_matrix[0][0] * scalex
    cx = cam_intrinsic.intrinsic_matrix[0][2] * scalex
    fy = cam_intrinsic.intrinsic_matrix[1][1] * scaley
    cy = cam_intrinsic.intrinsic_matrix[1][2] * scaley

    new_cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)

    return new_cam_intrinsic


def o3d_cam_intrinsics_from_ros_cam_info(cam_info) -> o3d.camera.PinholeCameraIntrinsic:
    """Convert ROS CameraInfo to Open3D camera intrinsics.

    :param cam_info: ROS camera info message
    :type cam_info: sensor_msgs.CameraInfo
    :return: Open3D camera intrinsics
    :rtype: o3d.camera.PinholeCameraIntrinsic
    """
    cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
    width = cam_info.width
    height = cam_info.height
    fx = cam_info.K[0]
    cx = cam_info.K[2]
    fy = cam_info.K[4]
    cy = cam_info.K[5]
    cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)

    return cam_intrinsic


def concatenate_clouds(clouds: list) -> o3d.geometry.PointCloud:
    """Combine multiple point clouds into one.

    Concatenates points and colors from input clouds.

    :param clouds: List of point clouds to combine
    :type clouds: list[o3d.geometry.PointCloud]
    :return: Combined point cloud
    :rtype: o3d.geometry.PointCloud
    """
    visualization_cloud = o3d.geometry.PointCloud()

    all_points = np.concatenate([c.points for c in clouds])
    all_colors = np.concatenate([c.colors for c in clouds])
    visualization_cloud.points = o3d.utility.Vector3dVector(all_points)
    visualization_cloud.colors = o3d.utility.Vector3dVector(all_colors)

    return visualization_cloud


def get_cloud_from_rgb_depth_and_mask(rgb_image: npt.NDArray,
                                    depth_image: npt.NDArray,
                                    mask: npt.NDArray,
                                    cam_intrinsics: o3d.camera.PinholeCameraIntrinsic,
                                    depth_truncate: float = 9.0,
                                    mask_true_val: int = 255) -> o3d.geometry.PointCloud:
    """Create point cloud from RGB-D images and mask.

    .. warning::
       The depth_image will be modified during processing.
       Provide a copy if original needs to be preserved.

    :param rgb_image: Color image
    :type rgb_image: npt.NDArray
    :param depth_image: Depth image
    :type depth_image: npt.NDArray
    :param mask: Binary mask
    :type mask: npt.NDArray
    :param cam_intrinsics: Camera intrinsics for projection
    :type cam_intrinsics: o3d.camera.PinholeCameraIntrinsic
    :param depth_truncate: Maximum depth value
    :type depth_truncate: float
    :param mask_true_val: Value indicating mask foreground
    :type mask_true_val: int
    :return: Point cloud from masked RGB-D data
    :rtype: o3d.geometry.PointCloud
    """
    # Generate a new depth image by keeping all values of the depth image where the mask is *mask_true_val*.
    # The rest will be set to 0
    depth_image = np.where(mask == mask_true_val, depth_image, 0)
    o3d_color = o3d.geometry.Image(rgb_image)
    o3d_depth = o3d.geometry.Image(depth_image)
    rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(o3d_color, o3d_depth,
                                                                    convert_rgb_to_intensity=False,
                                                                    depth_trunc=depth_truncate)

    return o3d.geometry.PointCloud.create_from_rgbd_image(rgbd_image, cam_intrinsics)


def create_line_for_visualization(origin: list, target: list, color: list) -> o3d.geometry.LineSet:
    """Create line segment for visualization.

    Creates an Open3D LineSet for visualizing a line between two points.

    :param origin: Start point coordinates [x,y,z]
    :type origin: list
    :param target: End point coordinates [x,y,z]
    :type target: list
    :param color: RGB color values [r,g,b] in range [0,1]
    :type color: list
    :return: Line segment geometry
    :rtype: o3d.geometry.LineSet
    """
    o3d_pointing_points = [origin, target]
    o3d_pointing_lines = [[0, 1]]
    line_set = o3d.geometry.LineSet()
    line_set.points = o3d.utility.Vector3dVector(o3d_pointing_points)
    line_set.lines = o3d.utility.Vector2iVector(o3d_pointing_lines)
    line_set.colors = o3d.utility.Vector3dVector([color])
    return line_set


def create_sphere_from_translation(origin: numpy.ndarray, color: list, radius: float) -> o3d.geometry.TriangleMesh:
    """Create sphere mesh for visualization.

    Creates an Open3D sphere mesh at specified position.

    :param origin: Center position [x,y,z]
    :type origin: numpy.ndarray
    :param color: RGB color values [r,g,b] in range [0,1]
    :type color: list
    :param radius: Sphere radius in meters
    :type radius: float
    :return: Sphere mesh geometry
    :rtype: o3d.geometry.TriangleMesh
    """
    sphere = o3d.geometry.TriangleMesh.create_sphere(radius=radius)
    sphere.paint_uniform_color(color)
    sphere.translate(origin)
    return sphere
