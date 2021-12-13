import numpy as np
import py_trees
import robokudo_bt.annotators.outputs

# TODO get away from dict and use this struct instead
class AnnotatorOutputStruct:
    def __init__(self):
        self.image = np.zeros((640, 480, 3), dtype="uint8")
        self.cloud = None
        self.lock = None
        self.render_next_time = True  # render defaults on first run

    def set_image(self, img):
        """
        Set the image in this AnnotatorOutputStruct and instruct the GUI to render it next time.
        """
        self.image = img
        self.render_next_time = True

class AnnotatorOutputs:
    def __init__(self):
        self.outputs = {}  # key : Annotatorname, value: {'image' = x ,'cloud' =  y, 'lock' = RLock? , 'renderNextTime' = True/False}
        self.redraw = True

    def init_annotator(self, annotator_name):
        self.outputs[annotator_name] = AnnotatorOutputStruct()
        # self.outputs[annotator_name] = {
        #     "image": np.zeros((640, 480, 3), dtype="uint8"),
        #     "cloud": None,
        #     "lock": None,
        #     "renderNextTime": True  # render defaults on first run
        # }

    def clear_outputs(self):
        annotator_names = [key for key in self.outputs]
        for name in annotator_names:
            self.init_annotator(name)


class AnnotatorOutputPerPipelineMap:
    def __init__(self):
        self.map = {} # Key: Pipeline Name, Value: AnnotatorOutputs


class ClearAnnotatorOutputs(py_trees.Behaviour):
    """
    Put directly in the corresponding RK Pipeline
    """
    def __init__(self,name='ClearAnnotatorOutputs'):
        super(ClearAnnotatorOutputs, self).__init__("ClearAnnotatorOutputs")

    def update(self):
        self.logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo_bt.annotators.outputs.AnnotatorOutputPerPipelineMap))

        # TODO This should maybe be a method in BaseAnnotator
        pipeline = self.parent
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo_bt.annotators.outputs.AnnotatorOutputs))
        annotator_outputs.clear_outputs()

        return py_trees.Status.SUCCESS


