from timeit import default_timer

import cv2
import numpy as np
import py_trees.common

import robokudo.pipeline
import robokudo.types.annotation
import robokudo.types.cv
import robokudo.utils.annotator_helper
from robokudo.annotators.core import BaseAnnotator
from robokudo.io.semantic_world import SemanticWorldAdapter, Object
from robokudo.types.scene import ObjectHypothesis

font = cv2.FONT_HERSHEY_COMPLEX


class SemanticWorldConnector(BaseAnnotator):
    def __init__(self, name="WorldValidator"):
        """ Default construction. Minimal one-time init! """
        super().__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        self.sw_adapter = SemanticWorldAdapter(self.get_cas)

        self.tracked_sw_objects = []

    def extract_data(self, oh: ObjectHypothesis) -> dict:
        data = {}
        cas = self.get_cas()

        positions = cas.filter_by_type(robokudo.types.annotation.PositionAnnotation, oh.annotations)
        if len(positions) > 0:
            translation_vector = np.array(positions[0].translation)
            data["translation_vector"] = translation_vector

        poses = cas.filter_by_type(robokudo.types.annotation.PoseAnnotation, oh.annotations)
        if len(poses) > 0:
            translation_vector = np.array(poses[0].translation)
            data["translation_vector"] = translation_vector

        classes = cas.filter_by_type(robokudo.types.annotation.Classification, oh.annotations)
        if len(classes) > 0:
            data["class"] = classes[0]

        bboxs = cas.filter_by_type(robokudo.types.annotation.BoundingBox3DAnnotation, oh.annotations)
        if len(bboxs) > 0:
            data["bbox"] = bboxs[0]

        semantic_colors = cas.filter_by_type(robokudo.types.annotation.SemanticColor, oh.annotations)
        if len(semantic_colors) > 0:
            data["semantic_color"] = semantic_colors[0]

        color_histograms = cas.filter_by_type(robokudo.types.annotation.ColorHistogram, oh.annotations)
        if len(color_histograms) > 0:
            data["color_histogram"] = color_histograms[0]

        return data

    def update(self) -> py_trees.common.Status:
        start_timer = default_timer()

        ohs: list[ObjectHypothesis] = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        # Get the best data from oh
        new_objects = [Object(data=self.extract_data(oh)) for oh in ohs]

        diffs = self.sw_adapter.compute_diffs(new_objects)

        self.sw_adapter.apply_diffs(diffs)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.common.Status.SUCCESS
