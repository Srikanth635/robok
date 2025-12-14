import numpy
import geometry_msgs.msg
import sensor_msgs.msg
from rosidl_runtime_py import message_to_ordereddict

import robokudo.types.annotation
import robokudo.utils.transform


def ros_cam_info_to_dict(cam_info: sensor_msgs.msg.CameraInfo):
    return message_to_ordereddict(cam_info)


def ros_cam_info_from_dict(dict_cam_info: dict):
    cam_info = sensor_msgs.msg.CameraInfo()

    # set_message_fields(cam_info, dict_cam_info)  # Fails due to passing stamp as a positional argument to Header.__init__

    cam_info.header.frame_id = dict_cam_info['header']['frame_id']
    cam_info.header.stamp.sec = dict_cam_info['header']['stamp']['secs']
    cam_info.header.stamp.nanosec = dict_cam_info['header']['stamp']['nsecs']

    cam_info.height = dict_cam_info['height']
    cam_info.width = dict_cam_info['width']

    cam_info.d = dict_cam_info['D']
    cam_info.k = dict_cam_info['K']
    cam_info.r = dict_cam_info['R']
    cam_info.p = dict_cam_info['P']

    cam_info.binning_x = dict_cam_info['binning_x']
    cam_info.binning_y = dict_cam_info['binning_y']

    cam_info.roi.x_offset = dict_cam_info['roi']['x_offset']
    cam_info.roi.y_offset = dict_cam_info['roi']['y_offset']
    cam_info.roi.height = dict_cam_info['roi']['height']
    cam_info.roi.width = dict_cam_info['roi']['width']
    cam_info.roi.do_rectify = dict_cam_info['roi']['do_rectify']

    return cam_info


# RK Type Annotations

def get_geometry_msgs_pose_from_position_annotation(position_annotation: robokudo.types.annotation.PositionAnnotation):
    pose = geometry_msgs.msg.Pose()
    pose.position.x = position_annotation.translation[0]
    pose.position.y = position_annotation.translation[1]
    pose.position.z = position_annotation.translation[2]
    pose.orientation.x = float(0)
    pose.orientation.y = float(0)
    pose.orientation.z = float(0)
    pose.orientation.w = float(1)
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
