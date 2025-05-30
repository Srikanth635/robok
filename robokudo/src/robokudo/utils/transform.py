"""Transformation utilities for RoboKudo.

This module provides conversion methods for common transformation calculations.
It operates on ROS types and NumPy data structures, independent of RK Annotation Types.
For RK Annotation type conversions, see :mod:`robokudo.utils.type_conversion`.

The module supports:

* Converting between ROS poses and transformation matrices
* Working with rotation matrices, quaternions and Euler angles
* Handling coordinate frame transformations
* Constructing transformations from geometric primitives

Dependencies:

* NumPy for numerical operations
* TF for transformation calculations
* ROS geometry_msgs for pose data types
"""

import math

import numpy
import numpy as np
import numpy.typing as npt
import tf.transformations as transformations

import geometry_msgs.msg


def get_pose_from_transform_matrix(transform: npt.NDArray) -> geometry_msgs.msg.Pose:
    """Convert a 4x4 transformation matrix to a ROS pose.

    :param transform: 4x4 homogeneous transformation matrix
    :type transform: npt.NDArray
    :return: Equivalent ROS pose
    :rtype: geometry_msgs.msg.Pose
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
    """Convert a ROS pose to a 4x4 transformation matrix.

    :param pose: Input ROS pose
    :type pose: geometry_msgs.msg.Pose
    :return: 4x4 homogeneous transformation matrix
    :rtype: npt.NDArray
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
    """Create a 4x4 transformation matrix from rotation and translation.

    :param rotation: 3x3 rotation matrix
    :type rotation: npt.NDArray
    :param translation: 3D translation vector
    :type translation: npt.NDArray
    :return: 4x4 homogeneous transformation matrix
    :rtype: npt.NDArray
    """
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = translation
    return T


def get_transform_matrix_from_translation(translation: npt.NDArray) -> npt.NDArray:
    """Create a 4x4 transformation matrix from translation only.

    :param translation: 3D translation vector
    :type translation: npt.NDArray
    :return: 4x4 homogeneous transformation matrix with identity rotation
    :rtype: npt.NDArray
    """
    T = np.eye(4)
    T[:3, 3] = translation
    return T


def get_transform_matrix_for_rotation_around_axis(angle: float, axis: tuple) -> npt.NDArray:
    """Create a 4x4 transformation matrix for rotation around an axis.

    :param angle: Rotation angle in radians
    :type angle: float
    :param axis: 3D vector defining rotation axis
    :type axis: tuple
    :return: 4x4 homogeneous transformation matrix
    :rtype: npt.NDArray
    """
    return get_transform_matrix_from_q(transformations.quaternion_about_axis(angle, axis),
                                       numpy.asarray([0, 0, 0]))


def get_transform_matrix_from_q(quaternion: npt.NDArray, translation: npt.NDArray) -> npt.NDArray:
    """Create a 4x4 transformation matrix from quaternion and translation.

    :param quaternion: Rotation quaternion [x,y,z,w]
    :type quaternion: npt.NDArray
    :param translation: 3D translation vector
    :type translation: npt.NDArray
    :return: 4x4 homogeneous transformation matrix
    :rtype: npt.NDArray
    """
    T = transformations.quaternion_matrix(quaternion)  # this is a 4x4 matrix without the translation part
    T[:3, 3] = translation
    return T


def get_rotation_matrix_from_euler_angles(x: float, y: float, z: float) -> npt.NDArray:
    """Create a 3x3 rotation matrix from Euler angles.

    :param x: Rotation around X axis in radians
    :type x: float
    :param y: Rotation around Y axis in radians
    :type y: float
    :param z: Rotation around Z axis in radians
    :type z: float
    :return: 3x3 rotation matrix
    :rtype: npt.NDArray

    .. note::
       Applies rotations in X,Y,Z order.
    """
    T = transformations.euler_matrix(x, y, z)
    return T[:3, :3]


def get_rotation_matrix_from_q(quaternion: npt.NDArray) -> npt.NDArray:
    """Create a 3x3 rotation matrix from quaternion.

    :param quaternion: Rotation quaternion [x,y,z,w]
    :type quaternion: npt.NDArray
    :return: 3x3 rotation matrix
    :rtype: npt.NDArray
    """
    T = transformations.quaternion_matrix(quaternion)  # this is a 4x4 matrix without the translation part
    return T[:3, :3]


def get_quaternion_from_rotation_matrix(rotation_matrix: npt.NDArray) -> npt.NDArray:
    """Convert a 3x3 rotation matrix to quaternion.

    :param rotation_matrix: 3x3 rotation matrix
    :type rotation_matrix: npt.NDArray
    :return: Rotation quaternion [x,y,z,w]
    :rtype: npt.NDArray
    """
    # the input of quaternion_from_matrix is 4x4
    T = np.eye(4)
    T[:3, :3] = rotation_matrix

    return transformations.quaternion_from_matrix(T)


def get_quaternion_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """Extract quaternion from 4x4 transformation matrix.

    :param transform_matrix: 4x4 homogeneous transformation matrix
    :type transform_matrix: npt.NDArray
    :return: Rotation quaternion [x,y,z,w]
    :rtype: npt.NDArray
    """
    return transformations.quaternion_from_matrix(transform_matrix)


def get_translation_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """Extract translation from 4x4 transformation matrix.

    :param transform_matrix: 4x4 homogeneous transformation matrix
    :type transform_matrix: npt.NDArray
    :return: 3D translation vector [x,y,z]
    :rtype: npt.NDArray
    """
    return transform_matrix[:3, 3]


def get_rotation_from_transform_matrix(transform_matrix: npt.NDArray) -> npt.NDArray:
    """Extract rotation matrix from 4x4 transformation matrix.

    :param transform_matrix: 4x4 homogeneous transformation matrix
    :type transform_matrix: npt.NDArray
    :return: 3x3 rotation matrix
    :rtype: npt.NDArray
    """
    return transform_matrix[:3, :3]


def get_transform_from_plane_equation(plane_equation: npt.NDArray) -> npt.NDArray:
    """Create transformation matrix from plane equation.

    Creates a transformation that aligns with the plane defined by ax + by + cz + d = 0.
    The transformation's Z axis aligns with the plane normal.

    :param plane_equation: Plane coefficients [a,b,c,d]
    :type plane_equation: npt.NDArray
    :return: 4x4 homogeneous transformation matrix
    :rtype: npt.NDArray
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
    """Construct rotation matrix with reordered axes.

    Creates a rotation matrix by reordering the axes from an input orientation.
    Useful for switching coordinate axes, e.g. exchanging Z with X axis.

    :param pose_orientation: Input 3x3 rotation matrix
    :type pose_orientation: npt.NDArray
    :param axis_order: List [a,b,c] specifying axis order (0=X, 1=Y, 2=Z)
    :type axis_order: list
    :return: Reordered 3x3 rotation matrix
    :rtype: npt.NDArray

    .. note::
       The third axis is computed as cross product of first two to ensure orthogonality.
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
