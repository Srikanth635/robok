from timeit import default_timer

import numpy
import open3d as o3d
import py_trees
import robokudo.types
import robokudo.annotators.core
import robokudo.semantic_map
import robokudo.utils.transform
from robokudo.cas import CASViews
from robokudo.utils.module_loader import ModuleLoader




def get_obb_from_semantic_map_region(
        region: robokudo.semantic_map.SemanticMapEntry) -> o3d.geometry.OrientedBoundingBox:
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


class LocationAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.world_frame_name = "map"
                self.semantic_map_ros_package = "robokudo"
                self.semantic_map_name = "semantic_map_iai_kitchen"  # should be in descriptors/semantic_maps/
                self.desired_regions = ["A","B"]  # Regions to be considered

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="LocationAnnotator",descriptor=Descriptor()):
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


    def compute(self):


        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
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


        for key, region in active_regions.items():
            if key in self.descriptor.parameters.desired_regions:
                assert (isinstance(region, robokudo.semantic_map.SemanticMapEntry))
                # If the Semantic Map Region is in camera coordinates, we can keep the OBB as-is.
                # Otherwise, check if and how we shall transform it
                if region.frame_id == self.descriptor.parameters.world_frame_name:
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

                for object_hypothesis in object_hypotheses:
                    # Extract the indices of an object that lies inside the region
                    object_indices = obb.get_point_indices_within_bounding_box(object_hypothesis.points.points)
                    # Total number of object indices
                    total_indices = len(object_hypothesis.points.points)
                    # Calculate the percentage
                    percentage_indices_inside = (len(object_indices) / total_indices) * 100
                    if percentage_indices_inside >= 50:
                        # Create a location annotation object
                        location_annotation = robokudo.types.annotation.LocationAnnotation()
                        # Insert the region name to the location annotation
                        location_annotation.L = key
                        object_hypothesis.annotations.append(location_annotation)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
