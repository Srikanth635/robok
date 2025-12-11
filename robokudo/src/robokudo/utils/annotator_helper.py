from copy import deepcopy
from typing import Callable

import cv2
import numpy
import numpy.typing as npt
import open3d as o3d

import robokudo.cas
import robokudo.types.annotation
import robokudo.utils.transform


def transform_pose_from_cam_to_world(cas: robokudo.cas.CAS,
                                     pose: robokudo.types.annotation.PoseAnnotation) \
        -> robokudo.types.annotation.PoseAnnotation:
    """
    Transform a RoboKudo PoseAnnotation from camera coordinates to world coordinates. Transform will be looked up from the CAS.
    Might throw when cam to world transform viewpoint is not in the CAS!

    returns transformed pose
    """
    cam_to_world = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)
    assert (isinstance(cam_to_world, robokudo.types.tf.StampedTransform))

    pose_quat = robokudo.utils.transform.get_rotation_matrix_from_q(numpy.asarray(pose.rotation))
    pose_in_cam = robokudo.utils.transform.get_transform_matrix(pose_quat,
                                                                numpy.asarray(pose.translation))

    cam_to_world_transform = robokudo.utils.transform.get_transform_matrix_from_q(
        cam_to_world.rotation,
        cam_to_world.translation)

    pose_in_world = numpy.matmul(cam_to_world_transform, pose_in_cam)
    pose_quat_in_world = robokudo.utils.transform.get_quaternion_from_transform_matrix(pose_in_world[:3, :3])
    pose_translation_in_world = robokudo.utils.transform.get_translation_from_transform_matrix(pose_in_world)

    new_pose = robokudo.types.annotation.PoseAnnotation()
    new_pose.rotation = list(pose_quat_in_world)
    new_pose.translation = list(pose_translation_in_world)

    return new_pose


def transform_pose_from_world_to_cam(cas: robokudo.cas.CAS,
                                     pose: robokudo.types.annotation.PoseAnnotation) \
        -> robokudo.types.annotation.PoseAnnotation:
    """
    Transform a RoboKudo PoseAnnotation from world coordinates to camera coordinates.
    Transform will be looked up from the CAS.
    Might throw when cam to world transform viewpoint is not in the CAS!

    returns transformed pose
    """
    cam_to_world = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)
    assert (isinstance(cam_to_world, robokudo.types.tf.StampedTransform))

    pose_quat = robokudo.utils.transform.get_rotation_matrix_from_q(numpy.asarray(pose.rotation))
    pose_in_world = robokudo.utils.transform.get_transform_matrix(pose_quat,
                                                                numpy.asarray(pose.translation))

    cam_to_world_transform = robokudo.utils.transform.get_transform_matrix_from_q(
        cam_to_world.rotation,
        cam_to_world.translation)

    world_to_cam_transform = numpy.linalg.inv(cam_to_world_transform)
    # TODO Adapt following names (switch cam and world)
    pose_in_cam = numpy.matmul(world_to_cam_transform, pose_in_world)
    pose_quat_in_cam = robokudo.utils.transform.get_quaternion_from_transform_matrix(pose_in_cam)
    pose_translation_in_cam = robokudo.utils.transform.get_translation_from_transform_matrix(pose_in_cam)

    new_pose = robokudo.types.annotation.PoseAnnotation()
    new_pose.rotation = list(pose_quat_in_cam)
    new_pose.translation = list(pose_translation_in_cam)

    return new_pose



def transform_cloud_from_cam_to_world(cas: robokudo.cas.CAS, cloud: o3d.geometry.PointCloud,
                                      transform_inplace: bool = False) -> o3d.geometry.PointCloud:
    """
    Get the camera transform between camera and world and transform the incoming cloud from sensor coordinates to
    world coordinates.

    Might throw when viewpoint is not in the CAS!

    :param: transform_inplace This bool will control if the given 'cloud' is deepcopied before the transformation is done.
    Set this value to True, if it is OK that the given cloud variable is changed.
    Set this to value to False (default), if a deepcopy should performed beforehand.

    returns transformed cloud
    """
    cam_to_world_transform = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

    t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                             cam_to_world_transform.translation)

    if transform_inplace:
        return cloud.transform(t)

    return deepcopy(cloud).transform(t)


def transform_cloud_from_world_to_cam(cas: robokudo.cas.CAS, cloud: o3d.geometry.PointCloud,
                                      transform_inplace: bool = False) -> o3d.geometry.PointCloud:
    """
    Get the camera transform between world and the camera and transform the incoming cloud from world coordinates to
    sensor coordinates

    Might throw when viewpoint is not in the CAS!

    :param: transform_inplace This bool will control if the given 'cloud' is deepcopied before the transformation is done.
    Set this value to True, if it is OK that the given cloud variable is changed.
    Set this to value to False (default), if a deepcopy should performed beforehand.

    returns transformed cloud
    """
    cam_to_world_transform = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

    t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                             cam_to_world_transform.translation)
    t = numpy.linalg.inv(t)

    if transform_inplace:
        return cloud.transform(t)

    return deepcopy(cloud).transform(t)


def get_cam_to_world_transform_matrix(cas: robokudo.cas.CAS):
    cam_to_world = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

    cam_to_world_transform = robokudo.utils.transform.get_transform_matrix_from_q(
        cam_to_world.rotation,
        cam_to_world.translation)

    return cam_to_world_transform


def get_world_to_cam_transform_matrix(cas: robokudo.cas.CAS):
    world_to_cam_transform = numpy.linalg.inv(get_cam_to_world_transform_matrix(cas))

    return world_to_cam_transform


def draw_bounding_boxes_from_object_hypotheses(img: npt.NDArray, object_hypotheses: list, text_function: Callable):
    """
    Draw BoundingBoxes to an input image based on existing Object Hypotheses.

    :param img: A cv2 image represented as a numpy array
    :param object_hypotheses: A list with robokudo Object Hypotheses
    :param text_function:  Use this parameter to create the label for each bounding box.
    It will get each ObjectHypothesis passed. Must return a string.
    """

    for oh in object_hypotheses:
        if not isinstance(oh, robokudo.types.scene.ObjectHypothesis):
            continue

        oh_roi = oh.roi.roi
        upper_left = (oh_roi.pos.x, oh_roi.pos.y)
        upper_left_text = (oh_roi.pos.x, oh_roi.pos.y - 5)

        font = cv2.FONT_HERSHEY_COMPLEX
        img = cv2.putText(img, text_function(oh),
                          upper_left_text, font, 0.5, (0, 0, 255), 1, 2)
        img = cv2.rectangle(img,
                            upper_left,
                            (oh_roi.pos.x + oh_roi.width, oh_roi.pos.y + oh_roi.height),
                            (0, 0, 255), 2)


def scale_cam_intrinsics(annotator: robokudo.annotators.core.BaseAnnotator):
    """
    If the color2depth ratio is not 1,1, we will usually scale the color image to the same size
    the depth image has. This also requires an adjustment of the cam intrinsics.

    If color2depth ratio is not 1,1, we'll scale the cam intrinsics in annotator.
    You need to have a self.cam_intrinsics variable!

    :param annotator:
    :param cas:
    """
    color2depth_ratio = annotator.get_cas().get(robokudo.cas.CASViews.COLOR2DEPTH_RATIO)
    c2d_ratio_x = color2depth_ratio[0]
    c2d_ratio_y = color2depth_ratio[1]
    if color2depth_ratio != (1, 1):
        annotator.cam_intrinsics = \
            robokudo.utils.o3d_helper.scale_o3d_cam_intrinsics(annotator.cam_intrinsics, c2d_ratio_x, c2d_ratio_y)
