import py_trees

from robokudo_bt.cas import CAS

# A RoboKudo pipeline composed of annotators and their own cas
class Pipeline(py_trees.composites.Sequence):
    def __init__(self, name="Sequence", children=None, *args, **kwargs):
        super(Pipeline, self).__init__(name, children, *args, **kwargs)
        self.cas = CAS()
