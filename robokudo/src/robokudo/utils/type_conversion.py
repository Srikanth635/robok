"""Type conversion utilities for Robokudo.

This module provides functions for converting between different type representations:

* ROS message types to Python dictionaries
* Robokudo annotations to ROS geometry messages
* Pose and position annotations to transform matrices

The module supports bidirectional conversion between:
* ROS CameraInfo messages
* Geometry messages (Pose, PoseStamped)
* Robokudo annotation types
* Transform matrices
"""
import geometry_msgs.msg
import numpy
import numpy as np
import open3d as o3d
import sensor_msgs.msg
from rosidl_runtime_py import message_to_ordereddict

import robokudo.types.annotation
import robokudo.utils.o3d_helper
import robokudo.utils.transform


def ros_cam_info_to_dict(cam_info: sensor_msgs.msg.CameraInfo) -> dict:
    """Convert ROS CameraInfo message to dictionary.

    :param cam_info: ROS CameraInfo message
    :type cam_info: sensor_msgs.CameraInfo
    :return: Dictionary representation of camera info
    :rtype: dict
    """
    return message_to_ordereddict(cam_info)


def ros_cam_info_from_dict(dict_cam_info: dict) -> sensor_msgs.msg.CameraInfo:
    """Convert dictionary to ROS CameraInfo message.

    :param dict_cam_info: Dictionary containing camera info
    :type dict_cam_info: dict
    :return: ROS CameraInfo message
    :rtype: sensor_msgs.CameraInfo
    """
    cam_info = sensor_msgs.msg.CameraInfo()

    # set_message_fields(cam_info, dict_cam_info)  # Fails due to passing stamp as a positional argument to Header.__init__

    if dict_cam_info.get('header', None):
        if dict_cam_info['header'].get('frame_id', None):
            cam_info.header.frame_id = dict_cam_info['header']['frame_id']
        if dict_cam_info['header'].get('stamp', None):
            cam_info.header.stamp.sec = dict_cam_info['header']['stamp']['secs']
            cam_info.header.stamp.nanosec = dict_cam_info['header']['stamp']['nsecs']

    if dict_cam_info.get('height', None):
        cam_info.height = dict_cam_info['height']
    if dict_cam_info.get('width', None):
        cam_info.width = dict_cam_info['width']

    if dict_cam_info.get('D', None) is not None:
        cam_info.d = dict_cam_info['D']
    if dict_cam_info.get('K', None) is not None:
        cam_info.k = dict_cam_info['K']
    if dict_cam_info.get('R', None) is not None:
        cam_info.r = dict_cam_info['R']
    if dict_cam_info.get('P', None) is not None:
        cam_info.p = dict_cam_info['P']

    if dict_cam_info.get('binning_x', None):
        cam_info.binning_x = dict_cam_info['binning_x']
    if dict_cam_info.get('binning_y', None):
        cam_info.binning_y = dict_cam_info['binning_y']

    if dict_cam_info.get('roi', None):
        for key in dict_cam_info['roi']:
            if hasattr(cam_info.roi, key):
                setattr(cam_info.roi, key, dict_cam_info['roi'][key])

    return cam_info


# RK Type Annotations

def get_geometry_msgs_pose_from_position_annotation(
        position_annotation: robokudo.types.annotation.PositionAnnotation) -> geometry_msgs.msg.Pose:
    """Convert position annotation to ROS Pose message.

    Creates a Pose with position from annotation and identity quaternion.

    :param position_annotation: Position annotation to convert
    :type position_annotation: robokudo.types.annotation.PositionAnnotation
    :return: ROS Pose message
    :rtype: geometry_msgs.msg.Pose
    """
    pose = geometry_msgs.msg.Pose()
    pose.position.x = position_annotation.translation[0]
    pose.position.y = position_annotation.translation[1]
    pose.position.z = position_annotation.translation[2]
    pose.orientation.x = float(0)
    pose.orientation.y = float(0)
    pose.orientation.z = float(0)
    pose.orientation.w = float(1)
    return pose


def get_geometry_msgs_pose_from_pose_annotation(
        pose_annotation: robokudo.types.annotation.PoseAnnotation) -> geometry_msgs.msg.Pose:
    """Convert pose annotation to ROS Pose message.

    :param pose_annotation: Pose annotation to convert
    :type pose_annotation: robokudo.types.annotation.PoseAnnotation
    :return: ROS Pose message
    :rtype: geometry_msgs.msg.Pose
    """
    pose = geometry_msgs.msg.Pose()
    pose.position.x = pose_annotation.translation[0]
    pose.position.y = pose_annotation.translation[1]
    pose.position.z = pose_annotation.translation[2]
    pose.orientation.x = pose_annotation.rotation[0]
    pose.orientation.y = pose_annotation.rotation[1]
    pose.orientation.z = pose_annotation.rotation[2]
    pose.orientation.w = pose_annotation.rotation[3]
    return pose


def get_geometry_msgs_pose_stamped_from_pose_annotation(pose_annotation: robokudo.types.annotation.PoseAnnotation,
                                                        header) -> geometry_msgs.msg.PoseStamped:
    """Convert pose annotation to ROS PoseStamped message.

    :param pose_annotation: Pose annotation to convert
    :type pose_annotation: robokudo.types.annotation.PoseAnnotation
    :param header: Header to use for stamped pose
    :type header: std_msgs.Header
    :return: ROS PoseStamped message
    :rtype: geometry_msgs.msg.PoseStamped
    """
    pose_stamped = geometry_msgs.msg.PoseStamped()

    pose = get_geometry_msgs_pose_from_pose_annotation(pose_annotation)

    pose_stamped.pose = pose
    pose_stamped.header = header

    return pose_stamped


def get_geometry_msgs_pose_stamped_from_position_annotation(
        position_annotation: robokudo.types.annotation.PositionAnnotation,
        header) -> geometry_msgs.msg.PoseStamped:
    """Convert position annotation to ROS PoseStamped message.

    Creates a PoseStamped with position from annotation and identity quaternion.

    :param position_annotation: Position annotation to convert
    :type position_annotation: robokudo.types.annotation.PositionAnnotation
    :param header: Header to use for stamped pose
    :type header: std_msgs.Header
    :return: ROS PoseStamped message
    :rtype: geometry_msgs.msg.PoseStamped
    """
    pose_stamped = geometry_msgs.msg.PoseStamped()

    pose = get_geometry_msgs_pose_from_position_annotation(position_annotation)

    pose_stamped.pose = pose
    pose_stamped.header = header

    return pose_stamped


def get_transform_matrix_from_pose_annotation(
        pose_annotation: robokudo.types.annotation.PoseAnnotation) -> numpy.ndarray:
    """Convert pose annotation to 4x4 transform matrix.

    :param pose_annotation: Pose annotation to convert
    :type pose_annotation: robokudo.types.annotation.PoseAnnotation
    :return: 4x4 homogeneous transform matrix
    :rtype: numpy.ndarray
    """
    t = robokudo.utils.transform.get_transform_matrix(
        robokudo.utils.transform.get_rotation_matrix_from_q(np.array([
            pose_annotation.rotation[0],
            pose_annotation.rotation[1],
            pose_annotation.rotation[2],
            pose_annotation.rotation[3]])),
        numpy.array([
            pose_annotation.translation[0],
            pose_annotation.translation[1],
            pose_annotation.translation[2]])
    )
    return t


def get_o3d_obb_from_bounding_box_annotation(
        bounding_box_annotation: robokudo.types.annotation.BoundingBox3DAnnotation) -> o3d.geometry.OrientedBoundingBox:
    bb_size = numpy.array([
        bounding_box_annotation.x_length,
        bounding_box_annotation.y_length,
        bounding_box_annotation.z_length,
    ])
    transform = get_transform_matrix_from_pose_annotation(bounding_box_annotation.pose)
    return robokudo.utils.o3d_helper.get_obb_from_size_and_transform(bb_size, transform)
