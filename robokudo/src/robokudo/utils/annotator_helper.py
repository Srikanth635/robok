import numpy

import robokudo.cas
import open3d as o3d


def transform_cloud_from_cam_to_world(cas: robokudo.cas.CAS, cloud: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """
    Get the camera transform between camera and world and transform the incoming cloud from sensor coordinates to
    world coordinates.

    Might throw when viewpoint is not in the CAS!

    returns transformed cloud
    """
    cam_to_world_transform = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

    t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                             cam_to_world_transform.translation)
    return cloud.transform(t)


def transform_cloud_from_world_to_cam(cas: robokudo.cas.CAS, cloud: o3d.geometry.PointCloud) -> o3d.geometry.PointCloud:
    """
    Get the camera transform between world and the camera and transform the incoming cloud from world coordinates to
    sensor coordinates

    Might throw when viewpoint is not in the CAS!

    returns transformed cloud
    """
    cam_to_world_transform = cas.get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

    t = robokudo.utils.transform.get_transform_matrix_from_q(cam_to_world_transform.rotation,
                                                             cam_to_world_transform.translation)
    t = numpy.linalg.inv(t)
    return cloud.transform(t)
