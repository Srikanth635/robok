import logging
from timeit import default_timer
import py_trees

from robokudo.annotators.outputs import AnnotatorOutputs
from robokudo.cas import CAS
import robokudo.defs
import robokudo.annotators
import robokudo.annotators.outputs
import robokudo.annotators.core
import robokudo.utils.tree



class Pipeline(py_trees.composites.Sequence):
    """
    A RoboKudo pipeline composed of annotators and their own cas
    """
    def __init__(self, name="Sequence", children=None, *args, **kwargs):
        super().__init__(name, memory=True, children=children)
        self.cas = None
        self.cas_start_timer = None
        self.rk_logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)


        self.create_new_cas()
        # self.update_gui_for_this_pipeline = False
        # self.annotator_outputs = AnnotatorOutputs()

    def create_new_cas(self):
        self.cas = CAS()
        self.cas_start_timer = default_timer()

    def setup(self, timeout=None, node=None,visitor=None):
        blackboard = py_trees.blackboard.Blackboard()
        annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
        assert(isinstance(annotator_output_pipeline_map_buffer,
                          robokudo.annotators.outputs.AnnotatorOutputPerPipelineMap))
        if self.name not in annotator_output_pipeline_map_buffer.map:
            annotator_output_pipeline_map_buffer.map[self.name] = AnnotatorOutputs()

        annotators = self.get_annotators()
        for a in annotators:
            a.add_self_to_annotator_output_struct()
        annotator_output_pipeline_map_buffer.map[self.name].redraw = True
        return True

    def get_cas(self):
        return self.cas

    def get_annotators(self):
        # return [child for child in self.children if isinstance(child, robokudo_bt.annotators.core.BaseAnnotator)]
        return [child for child in self.pipeline_children()
                if isinstance(child, robokudo.annotators.core.BaseAnnotator)]

    def pipeline_children(self):
        """
        Return a list with all children this pipeline contains.
        In contrast to the normal children method, this method will stop the traversal if it encounters a nested
        Pipeline object. The order is given by utils.tree.behavior_iterate_except_type.
        """
        return [child for child in
                robokudo.utils.tree.behavior_iterate_except_type(self, Pipeline)]

    def update(self):
        super().update()
        self.rk_logger.debug("%s.update()" % self.__class__.__name__)
        if self.status == py_trees.common.Status.FAILURE:
            self.rk_logger.debug("%s: Previous execution was a failure. Update GUI." % self.status)
            blackboard = py_trees.blackboard.Blackboard()
            annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
            annotator_output_pipeline_map_buffer.map[self.name].redraw = True

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

        if new_status == py_trees.common.Status.SUCCESS:
            blackboard = py_trees.blackboard.Blackboard()
            annotator_output_pipeline_map_buffer = blackboard.get("annotator_output_pipeline_map_buffer")
            annotator_output_pipeline_map_buffer.map[self.name].redraw = True

        if new_status == py_trees.common.Status.SUCCESS or new_status == py_trees.common.Status.FAILURE:
            self.feedback_message = f'Processing took {(default_timer() - self.cas_start_timer):.4f}s'
            self.rk_logger.debug(f'Pipeline Processing took in total {(default_timer() - self.cas_start_timer):.4f}s')
            self.cas_start_timer = default_timer()
