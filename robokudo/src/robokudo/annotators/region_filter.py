import py_trees

import robokudo.annotators.core
import robokudo.semantic_map
from robokudo.utils.module_loader import ModuleLoader


class RegionFilter(robokudo.annotators.core.BaseAnnotator):
    def load_semantic_map(self):
        module_loader = ModuleLoader()
        self.semantic_map = module_loader.load_semantic_map("robokudo", "semantic_map_iai_kitchen")

    def __init__(self):
        super().__init__()
        self.semantic_map = None
        self.load_semantic_map()

    def update(self):
        self.load_semantic_map()
        self.semantic_map.publish_visualization_markers()
        self.rk_logger.info(f"X={self.semantic_map.entries['kitchen_island'].position_x}")

        return py_trees.Status.SUCCESS
