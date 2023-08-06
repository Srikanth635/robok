from timeit import default_timer

import numpy
import open3d as o3d
import py_trees

import robokudo.annotators.core
import robokudo.semantic_map
import robokudo.utils.error_handling
import robokudo.utils.transform
from robokudo.cas import CASViews
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.semantic_map import get_obb_from_semantic_map_region_in_cam_coordinates


class RegionFilter(robokudo.annotators.core.ThreadedAnnotator):
    """
    The RegionFilter can be used to filter point clouds based on a environment model based on different
    regions. These regions are collected in a 'SemanticMap' which has one 'SemanticMapEntry' per region of interest.
    Semantics to these regions are linked by referencing well-known names from your URDF and/or knowledge base.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.world_frame_name = "map"
                self.semantic_map_ros_package = "robokudo"
                self.semantic_map_name = "semantic_map_iai_kitchen"  # should be in descriptors/semantic_maps/

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="RegionFilter", descriptor=Descriptor()):
        super().__init__(name=name, descriptor=descriptor)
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

        query = None
        if self.get_cas().contains(CASViews.QUERY):
            query = self.get_cas().get(CASViews.QUERY)

        self.load_semantic_map()
        self.semantic_map.publish_visualization_markers()

        active_regions = self.semantic_map.entries

        # Overwrite active_regions, if location is explicitly mentioned
        if query is not None:
            queried_location = query.obj.location
            if queried_location != "":
                self.rk_logger.info(f"Setting region filter to check for location '{queried_location}'")
                active_regions = dict()
                try:
                    active_regions[queried_location] = self.semantic_map.entries[queried_location]
                except KeyError as ke:
                    raise Exception(f"Couldn't find requested location {queried_location} in semantic map")

        cam_to_world_transform = self.get_cas().get(robokudo.cas.CASViews.VIEWPOINT_CAM_TO_WORLD)

        cam_to_world_transform_matrix = robokudo.utils.transform.get_transform_matrix_from_q(
            cam_to_world_transform.rotation,
            cam_to_world_transform.translation)
        world_to_cam_transform_matrix = numpy.linalg.inv(cam_to_world_transform_matrix)

        visualized_geometries = []
        filtered_indices = set()

        self.rk_logger.debug(f"Analyzing {len(active_regions.keys())}")

        for key, region in active_regions.items():
            assert (isinstance(region, robokudo.semantic_map.SemanticMapEntry))
            obb = get_obb_from_semantic_map_region_in_cam_coordinates(region,
                                                                      self.descriptor.parameters.world_frame_name,
                                                                      world_to_cam_transform_matrix)

            # To avoid copying the whole points per region into a new cloud, we'll only collect and save
            # the indices of matching points
            region_indices = obb.get_point_indices_within_bounding_box(cloud.points)
            filtered_indices.update(region_indices)

            visualized_geometries.append({"name": region.name, "geometry": obb})

        # Place the filtered PointCloud into the CAS, overwriting the previous one
        filtered_cloud = cloud.select_by_index(list(filtered_indices))
        self.get_cas().set(CASViews.CLOUD, filtered_cloud)

        visualized_geometries.append({"name": "filtered cloud", "geometry": filtered_cloud})

        world_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.2)
        visualized_geometries.append(
            {"name": "world_frame", "geometry": world_frame.transform(world_to_cam_transform_matrix)})
        self.get_annotator_output_struct().set_geometries(visualized_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
