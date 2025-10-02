import geometry_msgs.msg
import sensor_msgs.msg
from rosidl_runtime_py import message_to_ordereddict, set_message_fields

import robokudo.types.annotation


def ros_cam_info_to_dict(cam_info):
    return message_to_ordereddict(cam_info)


def ros_cam_info_from_dict(dict_cam_info):
    cam_info = sensor_msgs.msg.CameraInfo()
    set_message_fields(cam_info, dict_cam_info)
    return cam_info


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
