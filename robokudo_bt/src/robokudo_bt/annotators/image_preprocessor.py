import py_trees

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs
from robokudo_bt.cas import CASViews


class ImagePreprocessorAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="ImagePreprocessor"):
        """
        Default construction. Minimal one-time init!
        """
        super(ImagePreprocessorAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        self.color = self.get_cas().get(CASViews.COLOR_IMAGE)
        # annotator_outputs = self.get_annotator_outputs()
        # annotator_outputs.outputs[self.name]["image"] = self.color
        # annotator_outputs.outputs[self.name]["renderNextTime"] = True

        self.get_annotator_output_struct().set_image(self.color)

        return py_trees.Status.SUCCESS
