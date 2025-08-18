import py_trees.common

import robokudo.types.annotation
import robokudo.types.cv
from robokudo.annotators.core import BaseAnnotator
from robokudo.io.semantic_world import SemanticWorldAdapter
from robokudo.types.scene import ObjectHypothesis


class WorldValidator(BaseAnnotator):
    def __init__(self, name="WorldValidator"):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name)

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.sw_adapter = SemanticWorldAdapter()

    def update(self) -> py_trees.common.Status:
        self.sw_adapter.reset()  # TODO: Remove, find objects in sw and update

        ohs: list[ObjectHypothesis] = self.get_cas().filter_annotations_by_type(robokudo.types.scene.ObjectHypothesis)

        for oh in ohs:
            self.rk_logger.info(f"converting object hypothesis {oh.id} to view")
            self.sw_adapter.object_hypothesis_to_sw(oh)

        self.rk_logger.info(
            f"bodies={len(self.sw_adapter.world.bodies)} "
            f"connections={len(self.sw_adapter.world.connections)} "
            f"views={len(self.sw_adapter.world.views)}")

        return py_trees.common.Status.SUCCESS
