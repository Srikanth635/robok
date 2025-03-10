import logging
import numpy as np
import py_trees
import robokudo.annotators.outputs
import robokudo.defs
from py_trees.behaviour import Behaviour

class AnnotatorOutputStruct:
    """
    This class is the main data representation for visual outputs that the annotators generated.
    These will get consumed by the GUI after the pipeline is ran or you have used the SetPipelineRedraw Behaviour.
    Check out the GUI related classes for more details.
    """

    def __init__(self):
        self.image = np.zeros((640, 480, 3), dtype="uint8")
        self.geometries = None
        #self.lock = None
        self.render_next_time = True  # render defaults on first run

    def set_image(self, img):
        """
        Set the image in this AnnotatorOutputStruct and instruct the GUI to render it next time.
        """
        self.image = img
        self.render_next_time = True

    def set_geometries(self, geometries):
        """
        Set the geometries in this AnnotatorOutputStruct and instruct the GUI to render it next time.

        :param geometries: This parameter holds the geometries to be drawn. It should behave like o3d.visualization.draw,
        which means that you can either pass a drawable geometry, a dict with a drawable geometry
        (see
        https://github.com/isl-org/Open3D/blob/73bbddc8851b1670b7e74b7cf7af969360f48317/examples/python/visualization/draw.py#L123
        for an example) or a list of both.
        """
        self.geometries = geometries
        self.render_next_time = True

class AnnotatorOutputs:
    def __init__(self):
        self.outputs = {}
        self.redraw = True

    def init_annotator(self, annotator_name):
        self.outputs[annotator_name] = AnnotatorOutputStruct()

    def clear_outputs(self):
        annotator_names = [key for key in self.outputs]
        for name in annotator_names:
            self.init_annotator(name)


class AnnotatorOutputPerPipelineMap:
    def __init__(self):
        self.map = {} # Key: Pipeline Name, Value: AnnotatorOutputs


class ClearAnnotatorOutputs(Behaviour):
    """
    Put directly in the corresponding RK Pipeline
    """
    def __init__(self,name='ClearAnnotatorOutputs'):
        super().__init__("ClearAnnotatorOutputs")
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)

    def update(self):
        self.rk_logger.debug("%s.update()" % (self.__class__.__name__))
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert (isinstance(annotator_output_pipeline_map_buffer,
                           robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap))

        # TODO This should maybe be a method in BaseAnnotator
        pipeline = robokudo.utils.tree.find_parent_of_type(self, robokudo.pipeline.Pipeline)
        annotator_outputs = annotator_output_pipeline_map_buffer.map[pipeline.name]
        assert (isinstance(annotator_outputs, robokudo.annotators.outputs.AnnotatorOutputs))
        annotator_outputs.clear_outputs()

        return py_trees.common.Status.SUCCESS


