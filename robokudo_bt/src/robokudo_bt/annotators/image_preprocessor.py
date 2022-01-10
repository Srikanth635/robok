import py_trees

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
from robokudo_bt.cas import CASViews


class ImagePreprocessorAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    class ViewMode:
        color = 1
        depth = 2

    def __init__(self, name="ImagePreprocessor"):
        """
        Default construction. Minimal one-time init!
        """
        super(ImagePreprocessorAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None
        self.depth = None

        self.display_mode = self.ViewMode.color

    def update(self):
        if self.display_mode == self.ViewMode.depth:
            self.depth = self.get_cas().get(CASViews.DEPTH_IMAGE)
            self.get_annotator_output_struct().set_image(self.depth)
        else:
            self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
            self.get_annotator_output_struct().set_image(self.color)

        return py_trees.Status.SUCCESS

    def key_callback(self, key):
        if key==ord('1'):
            self.display_mode = self.ViewMode.color
        if key==ord('2'):
            self.display_mode = self.ViewMode.depth

