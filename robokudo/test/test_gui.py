import py_trees
import pytest

from robokudo.vis.visualizer import Visualizer, CVVisualizer, O3DVisualizer

from robokudo.pipeline import Pipeline


@pytest.fixture(scope=u'module')
def module_setup(request):
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    print("Module setup")
    # rospy.init_node('RoboKudo')
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    Visualizer.clear_visualizer_instances()
    FakeVisualizer.test_number = 0 # Reset test number to count calls in static post tick test

class FakeVisualizer(Visualizer):
    test_number = 0
    @staticmethod
    def static_post_tick():
        FakeVisualizer.test_number += 1
        return FakeVisualizer.test_number

class TestVisualizerObject(object):
    def test_visualizer_instantiation_unique_objects(self, function_setup):
        root = Pipeline("TestPipeline")
        vis1 = Visualizer.new_visualizer_instance(pipeline=root)
        vis2 = Visualizer.new_visualizer_instance(pipeline=root)

        assert (id(vis1) != id(vis2))

    def test_visualizer_instantiation_bookkeeping(self, function_setup):
        root = Pipeline("TestPipeline")
        Visualizer.new_visualizer_instance(pipeline=root)
        Visualizer.new_visualizer_instance(pipeline=root)

        assert(len(Visualizer.instances) == 2)

    def test_visualizer_instantiation_subtypes(self, function_setup):
        root = Pipeline("TestPipeline")
        CVVisualizer.new_visualizer_instance(pipeline=root)
        O3DVisualizer.new_visualizer_instance(pipeline=root)

        assert(len(Visualizer.instances) == 2)

    def test_visualizer_instantiation_get_unique_visualizer_types(self, function_setup):
        root = Pipeline("TestPipeline")
        CVVisualizer.new_visualizer_instance(pipeline=root)
        CVVisualizer.new_visualizer_instance(pipeline=root)
        O3DVisualizer.new_visualizer_instance(pipeline=root)
        O3DVisualizer.new_visualizer_instance(pipeline=root)
        FakeVisualizer.new_visualizer_instance(pipeline=root)
        FakeVisualizer.new_visualizer_instance(pipeline=root)

        assert(len(Visualizer.instances) == 6)
        types_of_visualizers = Visualizer.get_unique_types_of_visualizer_instances()
        assert(len(types_of_visualizers) == 3)
        assert(CVVisualizer in types_of_visualizers)
        assert(O3DVisualizer in types_of_visualizers)
        assert(FakeVisualizer in types_of_visualizers)

    def test_visualizer_instantiation_call_static_post_tick(self, function_setup):
        root = Pipeline("TestPipeline")
        O3DVisualizer.new_visualizer_instance(pipeline=root)
        O3DVisualizer.new_visualizer_instance(pipeline=root)
        FakeVisualizer.new_visualizer_instance(pipeline=root)
        FakeVisualizer.new_visualizer_instance(pipeline=root)

        assert(FakeVisualizer.static_post_tick() == 1)
