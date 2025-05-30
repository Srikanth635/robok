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

import geometry_msgs
import numpy
import rospy_message_converter.message_converter

import robokudo.types.annotation
import robokudo.utils.transform


def ros_cam_info_to_dict(cam_info) -> dict:
    """Convert ROS CameraInfo message to dictionary.

    :param cam_info: ROS CameraInfo message
    :type cam_info: sensor_msgs.CameraInfo
    :return: Dictionary representation of camera info
    :rtype: dict
    """
    return rospy_message_converter.message_converter.convert_ros_message_to_dictionary(cam_info)


def ros_cam_info_from_dict(dict_cam_info) -> 'sensor_msgs.CameraInfo':
    """Convert dictionary to ROS CameraInfo message.

    :param dict_cam_info: Dictionary containing camera info
    :type dict_cam_info: dict
    :return: ROS CameraInfo message
    :rtype: sensor_msgs.CameraInfo
    """
    return rospy_message_converter.message_converter.convert_dictionary_to_ros_message('sensor_msgs/CameraInfo',
                                                                                       dict_cam_info)


# RK Type Annotations

def get_geometry_msgs_pose_from_position_annotation(position_annotation: robokudo.types.annotation.PositionAnnotation) -> geometry_msgs.msg.Pose:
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
    pose.orientation.x = 0
    pose.orientation.y = 0
    pose.orientation.z = 0
    pose.orientation.w = 1
    return pose


def get_geometry_msgs_pose_from_pose_annotation(pose_annotation: robokudo.types.annotation.PoseAnnotation) -> geometry_msgs.msg.Pose:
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


def get_transform_matrix_from_pose_annotation(pose_annotation: robokudo.types.annotation.PoseAnnotation) -> numpy.ndarray:
    """Convert pose annotation to 4x4 transform matrix.

    :param pose_annotation: Pose annotation to convert
    :type pose_annotation: robokudo.types.annotation.PoseAnnotation
    :return: 4x4 homogeneous transform matrix
    :rtype: numpy.ndarray
    """
    t = robokudo.utils.transform.get_transform_matrix(
        robokudo.utils.transform.get_rotation_matrix_from_q([
            pose_annotation.rotation[0],
            pose_annotation.rotation[1],
            pose_annotation.rotation[2],
            pose_annotation.rotation[3]]),
        numpy.array([
            pose_annotation.translation[0],
            pose_annotation.translation[1],
            pose_annotation.translation[2]])
    )
    return t
