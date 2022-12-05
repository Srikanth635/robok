import copy
from queue import Queue
from timeit import default_timer

import py_trees

import robokudo.annotators
import robokudo.annotators.core
import robokudo.annotators.outputs
import robokudo.types.annotation
from robokudo.cas import CASViews


class PlaneAnnotator(robokudo.annotators.core.ThreadedAnnotator):
    """
    Find the biggest plane in a cloud and store it as an annotation in the CAS.
    """

    def __init__(self, name="PlaneAnnotator", ):
        super(PlaneAnnotator, self).__init__(name)

    def compute(self, success: Queue, feedback_message: Queue):
        start_timer = default_timer()
        cloud = self.get_cas().get(CASViews.CLOUD)
        # print(f"Loaded cloud with {len(cloud.points)} points")

        plane_model, inliers = cloud.segment_plane(distance_threshold=0.02,
                                                   ransac_n=3,
                                                   num_iterations=50)

        # [a, b, c, d] = plane_model
        # print(f"Plane equation: {a:.2f}x + {b:.2f}y + {c:.2f}z + {d:.2f} = 0")

        plane_annotation = robokudo.types.annotation.Plane()
        plane_annotation.model = plane_model
        plane_annotation.inliers = inliers
        self.get_cas().annotations.append(plane_annotation)

        # Visualization
        plane_cloud = cloud.select_by_index(inliers)
        self.get_annotator_output_struct().set_geometries(plane_cloud)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
