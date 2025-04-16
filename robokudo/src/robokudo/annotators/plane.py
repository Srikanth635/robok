import copy
import math
from queue import Queue
from timeit import default_timer
import threading

import numpy
import open3d as o3d

import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.utils.transform
import robokudo.types.annotation
from robokudo.cas import CASViews



class PlaneAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    """
    Find the biggest plane in a cloud and store it as an annotation in the CAS.
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.visualize_plane_model = True

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="PlaneAnnotator", descriptor=Descriptor()):
        super().__init__(name, descriptor)




    def compute(self):
        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        color_image = self.get_cas().get(CASViews.COLOR_IMAGE)   # shape [H, W, 3], usually RGB
        depth_image = self.get_cas().get(CASViews.DEPTH_IMAGE)   # shape [H, W], float or uint16
        cam_intrinsics = self.get_cas().get(CASViews.CAM_INTRINSIC)
        # print(f"Loaded cloud with {len(cloud.points)} points")

        plane_model, inliers = cloud.segment_plane(distance_threshold=0.02,
                                                   ransac_n=3,
                                                   num_iterations=50)

        [a, b, c, d] = plane_model
        # print(f"Plane equation: {a:.2f}x + {b:.2f}y + {c:.2f}z + {d:.2f} = 0")

        plane_annotation = robokudo.types.annotation.Plane()
        plane_annotation.model = plane_model
        plane_annotation.inliers = inliers
        self.get_cas().annotations.append(plane_annotation)
        cas = self.get_cas()

        cas.annotations.append(plane_annotation)



        # Visualization

        # a) Show the points on the found plane
        plane_cloud = cloud.select_by_index(inliers)
        visualized_geometries = []
        visualized_geometries.append({"name": "plane_cloud", "geometry": plane_cloud})

        if self.descriptor.parameters.visualize_plane_model:
            # b) Show the plane model itself by a flat mesh
            plane_model_mesh = o3d.geometry.TriangleMesh.create_box(width=1.0, height=1.0, depth=0.01)
            plane_model_mesh.translate(numpy.array([-0.5, -0.5, 0]))  # Shift origin to center instead of corner
            plane_model_mesh.paint_uniform_color(numpy.array([1, 0, 0]))

            transform = robokudo.utils.transform.get_transform_from_plane_equation(plane_model)
            plane_model_mesh.transform(transform)

            visualized_geometries.append(
                {"name": "plane_model", "geometry": plane_model_mesh})
            self.get_annotator_output_struct().set_geometries(visualized_geometries)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        cas = self.get_cas()
        return py_trees.common.Status.SUCCESS
