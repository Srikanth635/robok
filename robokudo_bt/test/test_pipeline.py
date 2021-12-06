import py_trees
import pytest
import robokudo_bt.cas
import robokudo_bt.types.annotation
import robokudo_bt.types.scene
from src.robokudo.robokudo_bt.scripts.bt_main import CollectionReader, FailingAnnotator, CaffeAnnotator
from robokudo_bt.annotators.core import BaseAnnotator


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass

def create_test_tree():
    root = py_trees.composites.Sequence("Sequence")

    # for annotator in [CollectionReader(), ThreadedAnnotator("ImagePreprocessor"), CaffeAnnotator("CaffeAnnotator")]:
    for annotator in [CollectionReader(), FailingAnnotator("FailingAnnotator"), CaffeAnnotator("CaffeAnnotator")]:
        root.add_child(annotator)

    return root

class TestPipeline(object):
    def test_find_cas(self, function_setup):
        root = py_trees.composites.Sequence("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator2 = BaseAnnotator("2")
        root.add_child(annotator1)
        root.add_child(annotator2)

        annotator1.getCAS()



