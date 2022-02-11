import numpy
import numpy as np
import numpy.typing as npt
import open3d as o3d

import robokudo_bt.utils.transform

def put_obb_on_target_obb(input_obb, target_obb):
    """
    We assume that positive z is 'up'
    """
    put_on_translation = numpy.eye(4)
    # set the z(height) based on the extents of the input_obb
    # OBB origins are center of bounds
    put_on_translation[2, 3] = input_obb.extent[2]/2 + target_obb.extent[2]/2

    return transform_obb_relative_to_obb_center(input_obb, target_obb, put_on_translation)


def transform_obb_relative_to_obb_center(input_obb, target_obb, transform: npt.NDArray):
    target_obb_transform = robokudo_bt.utils.transform.get_transform_matrix(target_obb.R, target_obb.center)
    input_to_target_transform = np.matmul(target_obb_transform, transform)

    # Build a new OBB from the input_obb by reusing the size
    # of the input OBB and then use the transformation we computed
    transformed_obb = o3d.geometry.OrientedBoundingBox(center=input_to_target_transform[:3, 3],
                                                       R=input_to_target_transform[:3, :3],
                                                       extent=input_obb.extent)
    return transformed_obb
