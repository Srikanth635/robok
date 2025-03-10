import numpy
import open3d as o3d
import robokudo.semantic_map
import robokudo.utils.transform


def get_obb_from_semantic_map_region(region: robokudo.semantic_map.SemanticMapEntry) -> o3d.geometry.OrientedBoundingBox:
    """
    Instantiate an Open3D OrientedBoundingBox that represents a Semantic Map region.
    It can be used to crop pointclouds. It doesn't carry any frame information, so
    make sure to translate/rotate it to the desired coordinate frame if necessary.

    :param region: A semantic map entry that defines the region of interest in 3D
    :return: The bounding box with the pose and extent defined by region
    """
    obb = o3d.geometry.OrientedBoundingBox(
        center=numpy.array([region.position_x, region.position_y, region.position_z]),
        R=robokudo.utils.transform.get_rotation_matrix_from_q(
            numpy.array([region.orientation_x, region.orientation_y,
                         region.orientation_z, region.orientation_w])),
        extent=numpy.array([region.x_size, region.y_size, region.z_size])
    )
    return obb


def get_obb_from_semantic_map_region_in_cam_coordinates(region, world_frame_name, world_to_cam_transform_matrix):
    # If the Semantic Map Region is in camera coordinates, we can keep the OBB as-is.
    # Otherwise, check if and how we shall transform it
    if region.frame_id == world_frame_name:
        obb = get_obb_from_semantic_map_region(region)
        # Use the cam to world transform in the CAS.
        # The benefit is, that this transform can also be recorded for our stored percepts in mongo
        # and therefore allows using the region filter even without having live tf data
        obb.rotate(
            robokudo.utils.transform.get_rotation_from_transform_matrix(world_to_cam_transform_matrix),
            center=(0, 0, 0))
        obb.translate(
            robokudo.utils.transform.get_translation_from_transform_matrix(world_to_cam_transform_matrix))

    else:
        # TODO Handle non-empty frames by using TF to transform them properly
        obb = get_obb_from_semantic_map_region(region)

    return obb

def get_obb_from_semantic_map_region_with_transform_matrix(region, transform_matrix):
    obb = get_obb_from_semantic_map_region(region)
    obb.rotate(
        robokudo.utils.transform.get_rotation_from_transform_matrix(transform_matrix),
        center=(0, 0, 0))
    obb.translate(
        robokudo.utils.transform.get_translation_from_transform_matrix(transform_matrix))


    return obb