import cv2
import numpy as np
import py_trees.common

import robokudo.pipeline
import robokudo.types.annotation
import robokudo.types.cv
import robokudo.utils.annotator_helper
from robokudo.annotators.core import BaseAnnotator
from robokudo.beliefstate import BeliefState, BSEntry
from robokudo.cas import CASViews
from robokudo.io.semantic_world import SemanticWorldAdapter
from robokudo.types.scene import ObjectHypothesis

font = cv2.FONT_HERSHEY_COMPLEX


class WorldValidator(BaseAnnotator):
    def __init__(self, name="WorldValidator"):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name)

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.sw_adapter = SemanticWorldAdapter()
        self.belief_state = BeliefState()

    def update(self) -> py_trees.common.Status:
        # self.sw_adapter.reset()  # TODO: Remove, find objects in sw and update

        # Create a BeliefState from the current state
        new_belief_state = BeliefState()
        ohs: list[ObjectHypothesis] = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)
        for oh in ohs:
            bs_entry = BSEntry()

            bs_entry.add_data("roi", oh.roi.roi)

            positions = self.get_cas().filter_by_type(robokudo.types.annotation.PositionAnnotation, oh.annotations)
            if len(positions) > 0:
                translation_vector = np.array(positions[0].translation)
                bs_entry.add_data("translation_vector", translation_vector)

            poses = self.get_cas().filter_by_type(robokudo.types.annotation.PoseAnnotation, oh.annotations)
            if len(poses) > 0:
                translation_vector = np.array(poses[0].translation)
                bs_entry.add_data("translation_vector", translation_vector)

            classes = self.get_cas().filter_by_type(robokudo.types.annotation.Classification, oh.annotations)
            if len(classes) > 0:
                bs_entry.add_data("class", classes[0])

            sizes = self.get_cas().filter_by_type(robokudo.types.annotation.BoundingBox3DAnnotation, oh.annotations)
            if len(sizes) > 0:
                bs_entry.add_data("size", sizes[0])

            semantic_colors = self.get_cas().filter_by_type(robokudo.types.annotation.SemanticColor, oh.annotations)
            if len(semantic_colors) > 0:
                bs_entry.add_data("semantic_color", semantic_colors[0])

            color_histograms = self.get_cas().filter_by_type(robokudo.types.annotation.ColorHistogram, oh.annotations)
            if len(color_histograms) > 0:
                bs_entry.add_data("color_histogram", color_histograms[0])

            new_belief_state.add_entry(bs_entry)

        # Returned a list of diffs
        diffs = self.belief_state.compute_diffs(new_belief_state)

        for diff in diffs:
            self.rk_logger.info(f"{type(diff).__name__}: {diff.old_object} -> {diff.new_object}")

        # Update internal BeliefState based on diff
        self.belief_state.apply_diffs(diffs)

        # Update Semantic World based on diff
        self.sw_adapter.apply_diffs(diffs)

        # Visualize the Belief State
        visualization_img = self.get_cas().get(CASViews.COLOR_IMAGE)
        for entry in self.belief_state.bs_entries.values():
            roi = entry.data["roi"]
            upper_left_text = (roi.pos.x, roi.pos.y - 5)
            visualization_img = cv2.putText(visualization_img, f"{entry.uuid}",
                                            upper_left_text, font, 0.5, (0, 0, 0), 1, 2)

        # for oh in ohs:
        #     self.rk_logger.info(f"converting object hypothesis {oh.id} to view")
        #     self.sw_adapter.object_hypothesis_to_sw(oh)

        # self.rk_logger.info(
        #     f"bodies={len(self.sw_adapter.world.bodies)} "
        #     f"connections={len(self.sw_adapter.world.connections)} "
        #     f"views={len(self.sw_adapter.world.views)}")
        self.get_annotator_output_struct().set_image(visualization_img)

        return py_trees.common.Status.SUCCESS
