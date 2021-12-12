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

        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap))

        pipeline = self.get_parent_pipeline()
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))

        annotator_outputs.outputs[self.name]["image"] = self.color
        annotator_outputs.outputs[self.name]["renderNextTime"] = True

        return py_trees.Status.SUCCESS
