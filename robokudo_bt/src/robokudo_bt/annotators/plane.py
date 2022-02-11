import copy
from timeit import default_timer

import cv2
import py_trees

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
import robokudo_bt.types.annotation
from robokudo_bt.cas import CASViews
import open3d as o3d
from queue import Queue


class PlaneAnnotator(robokudo_bt.annotators.core.ThreadedAnnotator):
    def __init__(self, name="PlaneAnnotator", ):
        super(PlaneAnnotator, self).__init__(name)

    def compute(self, success: Queue, feedback_message: Queue):
        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        print(f"Loaded cloud with {len(cloud.points)} points")

        start_timer = default_timer()
        plane_model, inliers = cloud.segment_plane(distance_threshold=0.02,
                                                   ransac_n=3,
                                                   num_iterations=50)

        [a, b, c, d] = plane_model
        print(f"Plane equation: {a:.2f}x + {b:.2f}y + {c:.2f}z + {d:.2f} = 0")

        plane_annotation = robokudo_bt.types.annotation.Plane()
        plane_annotation.model = plane_model
        plane_annotation.inliers = inliers
        self.get_cas().set(CASViews.PLANE, plane_annotation)

        # Visualization
        plane_cloud = cloud.select_by_index(inliers)
        self.get_annotator_output_struct().set_cloud(plane_cloud)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
