import py_trees

from robokudo_bt.annotators.outputs import AnnotatorOutputs
from robokudo_bt.cas import CAS
import robokudo_bt.annotators


# A RoboKudo pipeline composed of annotators and their own cas
class Pipeline(py_trees.composites.Sequence):
    def __init__(self, name="Sequence", children=None, *args, **kwargs):
        super(Pipeline, self).__init__(name, children, *args, **kwargs)
        self.cas = CAS()
        self.annotator_outputs = AnnotatorOutputs()

    def setup(self, timeout):
        annotators = self.get_annotators()
        for a in annotators:
            self.annotator_outputs.init_annotator(a.name)

        return True

    def get_annotators(self):
        return [child for child in self.children if isinstance(child, robokudo_bt.annotators.core.BaseAnnotator)]
