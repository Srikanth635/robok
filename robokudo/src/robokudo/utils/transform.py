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

def get_transform_matrix_from_q(quaternion: npt.NDArray, translation: npt.NDArray) -> npt.NDArray:
    """
    rotation: quaternion (x,y,z,w) in an array
    translation 3dim vector

    returns 4x4 transformation matrix
    """
    T = transformations.quaternion_matrix(quaternion) # this is a 4x4 matrix without the translation part
    T[:3, 3] = translation
    return T
