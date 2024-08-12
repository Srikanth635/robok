import geometry_msgs
import numpy
import rospy_message_converter.message_converter

import robokudo.types.annotation
import robokudo.utils.transform

def ros_cam_info_to_dict(cam_info):
    return rospy_message_converter.message_converter.convert_ros_message_to_dictionary(cam_info)


def ros_cam_info_from_dict(dict_cam_info):
    return rospy_message_converter.message_converter.convert_dictionary_to_ros_message('sensor_msgs/CameraInfo',
                                                                                       dict_cam_info)


# RK Type Annotations

def get_geometry_msgs_pose_from_position_annotation(position_annotation: robokudo.types.annotation.PositionAnnotation):
    pose = geometry_msgs.msg.Pose()
    pose.position.x = position_annotation.translation[0]
    pose.position.y = position_annotation.translation[1]
    pose.position.z = position_annotation.translation[2]
    pose.orientation.x = 0
    pose.orientation.y = 0
    pose.orientation.z = 0
    pose.orientation.w = 1
    return pose


def get_geometry_msgs_pose_from_pose_annotation(pose_annotation: robokudo.types.annotation.PoseAnnotation):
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
                                                        header):
    pose_stamped = geometry_msgs.msg.PoseStamped()

    pose = get_geometry_msgs_pose_from_pose_annotation(pose_annotation)

    pose_stamped.pose = pose
    pose_stamped.header = header

    return pose_stamped


def get_geometry_msgs_pose_stamped_from_position_annotation(
        position_annotation: robokudo.types.annotation.PositionAnnotation,
        header):
    pose_stamped = geometry_msgs.msg.PoseStamped()

    pose = get_geometry_msgs_pose_from_position_annotation(position_annotation)

    pose_stamped.pose = pose
    pose_stamped.header = header

    return pose_stamped

def get_transform_matrix_from_pose_annotation(pose_annotation: robokudo.types.annotation.PoseAnnotation):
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


