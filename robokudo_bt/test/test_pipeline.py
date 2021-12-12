import py_trees
import pytest
import robokudo_bt.cas
import robokudo_bt.types.annotation
import robokudo_bt.types.scene
from robokudo_bt.pipeline import Pipeline
from src.robokudo.robokudo_bt.scripts.bt_main import FakeCollectionReaderAnnotator, FailingAnnotator, CaffeAnnotator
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
    for annotator in [FakeCollectionReaderAnnotator(), FailingAnnotator("FailingAnnotator"), CaffeAnnotator("CaffeAnnotator")]:
        root.add_child(annotator)

    return root

class TestPipeline(object):
    def test_find_cas_direct(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator2 = BaseAnnotator("2")
        root.add_child(annotator1)
        root.add_child(annotator2)

        assert(root.cas == annotator1.get_cas())

    def test_find_cas_from_deeper_leaf(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator2 = BaseAnnotator("2")
        annotatorInSelector = BaseAnnotator("annotatorInSelector")

        selector = py_trees.composites.Selector("Selector")
        success_after_two = py_trees.behaviours.Count(name="After Two",
                                                      fail_until=2,
                                                      running_until=2,
                                                      success_until=10)
        always_running = py_trees.behaviours.Running(name="Running")
        selector.add_children([success_after_two, always_running, annotatorInSelector])

        root.add_child(annotator1)
        root.add_child(annotator2)
        root.add_child(selector)




        assert(root.cas == annotatorInSelector.get_cas())




