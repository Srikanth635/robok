import math

import numpy
import numpy as np
import numpy.typing as npt
import tf.transformations as transformations

import geometry_msgs.msg

"""
This module provides conversion methods for usual transformation calculation one has to do.
It is not dependent on RK Annotation Types. It should just calculate with ROS types and numpy datastructures.
For type conversions on RK Annotation types, please check out robokudo.utils.type_conversion.
"""


def get_pose_from_transform_matrix(transform: npt.NDArray) -> geometry_msgs.msg.Pose:
    """
    Get a ROS geometry_msgs Pose from a 4x4 transformation matrix.

    :param transform: 4x4 transformation matrix
    :return: Equivalent pose
    """
    pose = geometry_msgs.msg.Pose()

    translation = transform[:3, 3]
    rotation = transform[:3, :3]
    quaternion = get_quaternion_from_rotation_matrix(rotation)

    pose.position.x = translation[0]
    pose.position.y = translation[1]
    pose.position.z = translation[2]

    pose.orientation.x = quaternion[0]
    pose.orientation.y = quaternion[1]
    pose.orientation.z = quaternion[2]
    pose.orientation.w = quaternion[3]

    return pose


def get_transform_matrix_from_pose(pose: geometry_msgs.msg.Pose) -> npt.NDArray:
    """
    Get a 4x4 transformation matrix from a ROS geometry_msgs Pose.

    :param pose: Equivalent pose
    :return: 4x4 transformation matrix
    """
    orientation = numpy.asarray([
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w, ])

    translation = numpy.asarray([
        pose.position.x,
        pose.position.y,
        pose.position.z,
    ])

    pose_t = get_transform_matrix(
        get_rotation_matrix_from_q(orientation),
        translation,
    )

    return pose_t


def get_transform_matrix(rotation: npt.NDArray, translation: npt.NDArray) -> npt.NDArray:
    """
    rotation: 3x3
    translation 3dim vector

    returns 4x4 transformation matrix
    """
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation
    return T


def get_transform_matrix_from_translation(translation: npt.NDArray) -> npt.NDArray:
    """
    translation 3dim vector

    returns 4x4 transformation matrix
    """
    T = np.eye(4)
    T[:3, 3] = translation
    return T


def get_transform_matrix_for_rotation_around_axis(angle: float, axis: tuple) -> npt.NDArray:
    return get_transform_matrix_from_q(transformations.quaternion_about_axis(angle, axis),
                                       numpy.asarray([0, 0, 0]))


def get_transform_matrix_from_q(quaternion: npt.NDArray, translation: npt.NDArray) -> npt.NDArray:
    """
    rotation: quaternion (x,y,z,w) in an array
    translation 3dim vector

    returns 4x4 transformation matrix
    """
    T = transformations.quaternion_matrix(quaternion)  # this is a 4x4 matrix without the translation part
    T[:3, 3] = translation
    return T


def get_rotation_matrix_from_euler_angles(x: float, y: float, z: float) -> npt.NDArray:
    """
    Euler angles in X,Y,Z order

    returns 3x3 rotation matrix
    """
    T = transformations.euler_matrix(x, y, z)
    return T[:3, :3]


def get_rotation_matrix_from_q(quaternion: npt.NDArray) -> npt.NDArray:
    """
    rotation: quaternion (x,y,z,w) in an array

    returns 3x3 rotation matrix
    """
    T = transformations.quaternion_matrix(quaternion)  # this is a 4x4 matrix without the translation part
    return T[:3, :3]


def get_quaternion_from_rotation_matrix(rotation_matrix: npt.NDArray) -> npt.NDArray:
    """
    rotation: 3x3 rotation matrix

    returns quaternion(x,y,z,w) in an array
    """

    # the input of quaternion_from_matrix is 4x4
    T = np.eye(4)
    T[:3, :3] = rotation_matrix

    return transformations.quaternion_from_matrix(T)


def get_quaternion_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """
    transform_matrix: 4x4 transformation matrix

    returns quaternion(x,y,z,w) in an array
    """

    return transformations.quaternion_from_matrix(transform_matrix)


def get_translation_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """
    transform_matrix: 4x4 transformation matrix

    returns translation(x,y,z) in an array
    """

    return transform_matrix[:3, 3]


def get_rotation_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """
    transform_matrix: 4x4 transformation matrix

    returns rotation 3x3
    """

    return transform_matrix[:3, :3]


def get_transform_from_plane_equation(plane_equation: npt.NDArray) -> npt.NDArray:
    """
    Given a plane equation in the general form (a,b,c,d), calculate a transformation matrix
    that can be used to transform a geometry onto that plane with the rotation based on the plane normal.

    :param plane_equation: Numpy array containing 4 elements (a,b,c,d)
    :return: A 4x4 transformation matrix
    """

    # Build transform from plane equation
    # 1. Build translation
    [a, b, c, d] = plane_equation
    normal = numpy.array([a, b, c])
    normal_length = numpy.linalg.norm(normal)
    unit_normal = normal / normal_length
    plane_translation = (-d / normal_length) * unit_normal

    # 2. Build rotation
    un_x = unit_normal[0]
    un_y = unit_normal[1]
    un_z = unit_normal[2]
    un_xy_sqrt = math.sqrt(un_x ** 2 + un_y ** 2)
    plane_rotation = numpy.array([[un_y / un_xy_sqrt, -un_x / un_xy_sqrt, 0],
                                  [(un_x * un_z) / un_xy_sqrt, (un_y * un_z) / un_xy_sqrt, -un_xy_sqrt],
                                  [un_x, un_y, un_z]])

    transform = get_transform_matrix(numpy.linalg.inv(plane_rotation),
                                     plane_translation)

    return transform


def construct_rotation_matrix(pose_orientation: npt.NDArray, axis_order: list) -> npt.NDArray:
    """
    Constructs a rotation matrix based on the given pose orientation and axis order.
    This method can be used if you want to exchange axes with each other, for example when the z axis shall
    be switched with the x-axis.

    :param pose_orientation: A matrix representing the pose orientation as a 3x3 rotation matrix
    :param axis_order: A list of integers [a, b, c] where each element specifies the order of the axis
                       (0 for the first axis, 1 for the second, and so on).
    :return: A new rotation matrix based on the specified axis order.
    """
    # Initialize a matrix filled with zeros
    new_rotation = np.zeros((3, 3))

    # Assign the specified axes to the new rotation matrix
    for i, axis_index in enumerate(axis_order):
        if i < 2:  # For the first two axes, we directly use the pose orientation
            new_rotation[:, i] = pose_orientation[:, axis_index]
        else:  # For the third axis, we compute the cross product
            cross_product_axis = np.cross(pose_orientation[:, axis_order[0]], pose_orientation[:, axis_order[1]])
            new_rotation[:, i] = cross_product_axis

    return new_rotation
