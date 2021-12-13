import py_trees

import robokudo_bt.annotators
import robokudo_bt.annotators.core
import robokudo_bt.annotators.outputs


class ImagePreprocessorAnnotator(robokudo_bt.annotators.core.BaseAnnotator):
    def __init__(self, name="ImagePreprocessor"):
        """
        Default construction. Minimal one-time init!
        """
        super(ImagePreprocessorAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.color = None

    def update(self):
        self.color = self.get_cas().get("color_image")
        annotator_outputs = self.get_annotator_outputs()
        annotator_outputs.outputs[self.name]["image"] = self.color
        annotator_outputs.outputs[self.name]["renderNextTime"] = True

        return py_trees.Status.SUCCESS
