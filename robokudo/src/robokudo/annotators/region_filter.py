import numpy
import open3d as o3d
import py_trees

import robokudo.annotators.core
import robokudo.semantic_map
import robokudo.utils.transform
from robokudo.cas import CASViews
from robokudo.utils.module_loader import ModuleLoader


class RegionFilter(robokudo.annotators.core.BaseAnnotator):
    def load_semantic_map(self):
        module_loader = ModuleLoader()
        self.semantic_map = module_loader.load_semantic_map("robokudo", "semantic_map_iai_kitchen")

    def __init__(self, name="RegionFilter"):
        super().__init__(name=name)
        self.semantic_map = None
        self.load_semantic_map()

    def update(self):
        cloud = self.get_cas().get(CASViews.CLOUD)

        self.load_semantic_map()
        self.semantic_map.publish_visualization_markers()

        active_regions = self.semantic_map.entries
        # TODO Filter active regions by either:
        #  - QUERY
        #  - FRUSTUM CULLING

        visualized_geometries = []
        filtered_indices = []

        for key, region in active_regions.items():
            assert (isinstance(region, robokudo.semantic_map.SemanticMapEntry))

            obb = o3d.geometry.OrientedBoundingBox(
                center=numpy.array([region.position_x, region.position_y, region.position_z]),
                R=robokudo.utils.transform.get_rotation_matrix_from_q(
                    numpy.array([region.orientation_x, region.orientation_y,
                                 region.orientation_z, region.orientation_w])),
                extent=numpy.array([region.x_size, region.y_size, region.z_size])
            )

            # To avoid copying the whole points per region into a new cloud, we'll only collect and save
            # the indices of matching points
            region_indices = obb.get_point_indices_within_bounding_box(cloud.points)
            filtered_indices.extend(region_indices)

            visualized_geometries.append({"name": region.name, "geometry": obb})

        filtered_cloud = cloud.select_by_index(filtered_indices)
        visualized_geometries.append({"name": "full cloud", "geometry": cloud})
        visualized_geometries.append({"name": "filtered cloud", "geometry": filtered_cloud})
        self.get_annotator_output_struct().set_geometries(visualized_geometries)

        return py_trees.Status.SUCCESS
