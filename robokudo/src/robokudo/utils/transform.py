import numpy
import numpy as np
import numpy.typing as npt
import tf.transformations as transformations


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
