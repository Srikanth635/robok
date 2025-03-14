from timeit import default_timer

import numpy
import open3d as o3d
import py_trees
import robokudo.types
import robokudo.annotators.core
import robokudo.semantic_map
import robokudo.utils.transform
import robokudo.utils.error_handling
from robokudo.cas import CASViews
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.semantic_map import get_obb_from_semantic_map_region_in_cam_coordinates


class LocationAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    """
    The purpose of this location annotator is to receive a list of intriguing regions and incorporate the
    corresponding region names into the location annotations for objects that reside within those specific regions.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.percentage = 50  # Threshold percentage for an object to be considered in a region
                self.world_frame_name = "map"
                self.semantic_map_ros_package = "robokudo"
                self.semantic_map_name = "semantic_map_iai_kitchen"  # should be in descriptors/semantic_maps/
                self.desired_regions = ["kitchen_island"]  # Considered region from semantic_maps list, all regions
                # will be considered if list is empty

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="LocationAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name=name, descriptor=descriptor)
        self.load_semantic_map()
        self.semantic_map = None

    def load_semantic_map(self) -> None:
        module_loader = ModuleLoader()
        self.semantic_map = module_loader.load_semantic_map(self.descriptor.parameters.semantic_map_ros_package,
                                                            self.descriptor.parameters.semantic_map_name)

    def add_location_in_object_hypotheses(self, region_name: str, region,
                                          world_to_cam_transform_matrix,
                                          object_hypotheses) -> None:
        obb = get_obb_from_semantic_map_region_in_cam_coordinates(region, self.descriptor.parameters.world_frame_name,
                                                                  world_to_cam_transform_matrix)
        for object_hypothesis in object_hypotheses:
            # Extract the indices of an object that lies inside the region
            object_indices = obb.get_point_indices_within_bounding_box(object_hypothesis.points.points)
            # Total number of object indices
            total_indices = len(object_hypothesis.points.points)
            if total_indices == 0:
                continue
            # Calculate the percentage
            percentage_indices_inside = (len(object_indices) / total_indices) * 100
            if percentage_indices_inside >= self.descriptor.parameters.percentage:
                # Create a location annotation object
                location_annotation = robokudo.types.annotation.LocationAnnotation()
                # Insert the region name to the location annotation
                location_annotation.name = region_name
                object_hypothesis.annotations.append(location_annotation)

    @robokudo.utils.error_handling.catch_and_raise_to_blackboard
    def compute(self):
        start_timer = default_timer()
        self.load_semantic_map()
        self.semantic_map.publish_visualization_markers()

        active_regions = self.semantic_map.entries
        # TODO Filter active regions by either:
        #  - QUERY
        #  - FRUSTUM CULLING

        cam_to_world_transform = self.get_cas().get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

        cam_to_world_transform_matrix = robokudo.utils.transform.get_transform_matrix_from_q(
            cam_to_world_transform.rotation,
            cam_to_world_transform.translation)
        world_to_cam_transform_matrix = numpy.linalg.inv(cam_to_world_transform_matrix)
        object_hypotheses = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        for region_name, region in active_regions.items():

            if len(self.descriptor.parameters.desired_regions) == 0:
                self.add_location_in_object_hypotheses(region_name, region, world_to_cam_transform_matrix,
                                                       object_hypotheses)

            elif region_name in self.descriptor.parameters.desired_regions:
                assert (isinstance(region, robokudo.semantic_map.SemanticMapEntry))
                self.add_location_in_object_hypotheses(region_name, region, world_to_cam_transform_matrix,
                                                       object_hypotheses)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
