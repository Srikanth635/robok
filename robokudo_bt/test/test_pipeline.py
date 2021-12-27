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

    def test_get_annotators_nested(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator3 = BaseAnnotator("3")

        sub_sequence = py_trees.Sequence("SubSequence")
        annotator2 = BaseAnnotator("2")
        sub_sequence.add_child(annotator2)

        root.add_child(annotator1)
        root.add_child(sub_sequence)
        root.add_child(annotator3)

        assert(root.get_annotators() == [annotator1, annotator2, annotator3])

    def test_pipeline_children1(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator3 = BaseAnnotator("3")

        sub_sequence = py_trees.Sequence("SubSequence")
        annotator2 = BaseAnnotator("2")
        sub_sequence.add_child(annotator2)

        root.add_child(annotator1)
        root.add_child(sub_sequence)
        root.add_child(annotator3)

        assert(root.pipeline_children() == [annotator1, annotator2, sub_sequence, annotator3])

    def test_pipeline_children2(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator3 = BaseAnnotator("3")

        sub_pipeline = Pipeline("Subsequence")
        annotator2 = BaseAnnotator("2")
        sub_pipeline.add_child(annotator2)

        root.add_child(annotator1)
        root.add_child(sub_pipeline)
        root.add_child(annotator3)

        assert(root.pipeline_children() == [annotator1, annotator3])

    def test_pipeline_children3(self, function_setup):
        root = Pipeline("Sequence")
        annotator1 = BaseAnnotator("1")
        annotator3 = BaseAnnotator("3")

        # Pipeline children will not be fetched in nested RK Pipelines
        sub_pipeline = Pipeline("Subsequence")
        annotator2 = BaseAnnotator("2")
        sub_pipeline.add_child(annotator2)

        root.add_child(annotator1)
        root.add_child(annotator3)
        root.add_child(sub_pipeline)

        assert(root.pipeline_children() == [annotator1, annotator3])

