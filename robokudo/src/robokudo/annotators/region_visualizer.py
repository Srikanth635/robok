import sys

from timeit import default_timer

import numpy
import numpy as np
import open3d as o3d
import py_trees
import rospy
import robokudo.types.scene
import robokudo.io.tf_listener_proxy
import robokudo.annotators.core
import robokudo.semantic_map
import robokudo.utils.error_handling
import robokudo.utils.transform
from robokudo.cas import CASViews
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.semantic_map import get_obb_from_semantic_map_region_in_cam_coordinates, \
    get_obb_from_semantic_map_region_with_transform_matrix
from scipy.spatial.transform import Rotation as R

import robokudo.annotators
import robokudo.types.annotation


class RegionVisualizer(robokudo.annotators.core.ThreadedAnnotator):
    """
    This Annotator retrieves a semantic map and visualizes the regions in:
      1) The 3D Annotator output
      2) ROS Visualization Markers
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.world_frame_name = "map"
                self.semantic_map_ros_package = "robokudo"
                self.semantic_map_name = "semantic_map_iai_kitchen"  # should be in descriptors/semantic_maps/

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="RegionVisualizer", descriptor=Descriptor()):
        super().__init__(name=name, descriptor=descriptor)
        self.world_frame_name = self.descriptor.parameters.world_frame_name
        self.semantic_map = None
        self.load_semantic_map()

    def load_semantic_map(self) -> None:
        module_loader = ModuleLoader()
        self.semantic_map = module_loader.load_semantic_map(self.descriptor.parameters.semantic_map_ros_package,
                                                            self.descriptor.parameters.semantic_map_name)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def compute(self):
        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)

        self.load_semantic_map()
        self.semantic_map.publish_visualization_markers()

        active_regions = self.semantic_map.entries

        visualized_geometries = []

        for key, region in active_regions.items():
            assert (isinstance(region, robokudo.semantic_map.SemanticMapEntry))
            # Will be used for saving the indices of the cloud for this specific region

            # if region is defined in the world frame, the region can be transformed with the transformation matrix from world to cam
            if region.frame_id == self.world_frame_name:
                cam_to_world_transform = self.get_cas().get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

                cam_to_world_transform_matrix = robokudo.utils.transform.get_transform_matrix_from_q(
                    cam_to_world_transform.rotation,
                    cam_to_world_transform.translation)
                transform_matrix = numpy.linalg.inv(cam_to_world_transform_matrix)
                obb = get_obb_from_semantic_map_region_in_cam_coordinates(region,
                                                                          self.descriptor.parameters.world_frame_name,
                                                                          transform_matrix)

            # if the region is not defined in the world frame
            else:
                # get translation and rotation of region
                transform_listener = robokudo.io.tf_listener_proxy.instance()
                newest = rospy.Time(0)
                try:
                    transform_listener.waitForTransform("/" + self.world_frame_name, region.frame_id, newest,
                                                        rospy.Duration(2.0))

                    translation_region_frame, rotation_region_frame = \
                        transform_listener.lookupTransform("/" + self.world_frame_name, region.frame_id, newest)

                except Exception as err:
                    print(f"Camera Interface lookup_transform: Exception caught: {err}")
                    return False

                # calculate the transformation matrix from region frame to cam
                # get transformation of cam to world
                st = self.get_cas().get(CASViews.VIEWPOINT_CAM_TO_WORLD)
                camera_translation = st.translation
                camera_rotation = st.rotation

                translation_region_frame = np.array(translation_region_frame)
                rotation_region_frame = np.array(
                    rotation_region_frame)

                translation_camera = np.array(camera_translation)
                rotation_camera = np.array(
                    camera_rotation)

                # calculate transformation matrix
                matrix_region_frame_to_world_frame = R.from_quat(rotation_region_frame).as_matrix()
                matrix_region_frame_to_world_frame = np.hstack(
                    (matrix_region_frame_to_world_frame, translation_region_frame.reshape(-1, 1)))
                matrix_region_frame_to_world_frame = np.vstack(
                    (matrix_region_frame_to_world_frame, np.array([0, 0, 0, 1])))

                matrix_camera_to_world_frame = R.from_quat(rotation_camera).as_matrix()
                matrix_camera_to_world_frame = np.hstack(
                    (matrix_camera_to_world_frame, translation_camera.reshape(-1, 1)))
                matrix_camera_to_world_frame = np.vstack((matrix_camera_to_world_frame, np.array([0, 0, 0, 1])))

                # invert cam to world transformation
                matrix_world_frame_to_camera = np.linalg.inv(matrix_camera_to_world_frame)

                # calculate transformation from region to cam
                matrix_region_frame_to_camera = matrix_world_frame_to_camera @ matrix_region_frame_to_world_frame

                transform_matrix = matrix_region_frame_to_camera
                obb = get_obb_from_semantic_map_region_with_transform_matrix(region,
                                                                             transform_matrix)

            visualized_geometries.append({"name": region.name, "geometry": obb})

        # Place the filtered PointCloud into the CAS, overwriting the previous one

        visualized_geometries.append({"name": "cloud", "geometry": cloud})

        world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        visualized_geometries.append(
            {"name": "world_frame", "geometry": world_frame.transform(transform_matrix)})
        self.get_annotator_output_struct().set_geometries(visualized_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
