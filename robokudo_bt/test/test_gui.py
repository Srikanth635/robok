import py_trees
import pytest
import rospy

import robokudo_bt.gui
import robokudo_bt.gui_manager
from robokudo_bt import garden

from robokudo_bt.pipeline import Pipeline
from robokudo_bt.annotators.core import BaseAnnotator
import robokudo_bt.garden
import robokudo_bt.gui


@pytest.fixture(scope=u'module')
def module_setup(request):
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    print("Module setup")
    rospy.init_node('RoboKudo')
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


# TODO
# GUI testing needs to be re-considered when the design is settled
# Might require testing modes to work on headless systems
# class TestGUIObject(object):
    # def test_pipeline_trigger_gui_update(self, function_setup):
    #     root = Pipeline("Sequence")
    #     annotator1 = BaseAnnotator("1")
    #     annotator2 = BaseAnnotator("2")
    #     pipeline_gui = robokudo_bt.gui.SetPipelineRedraw("P1")
    #
    #     root.add_child(annotator1)
    #     root.add_child(annotator2)
    #     root.add_child(pipeline_gui)
    #
    #     tree = robokudo_bt.garden.grow_tree(root)
    #     gui_manager = tree.root.children[0]
    #     assert (isinstance(gui_manager, robokudo_bt.gui_manager.GUIManager))
    #     assert (len(gui_manager.pipelines_to_update) == 0)
    #     tree.tick()
    #
    #     assert (len(gui_manager.pipelines_to_update) == 1)
    #
    # def test_pipeline_annotator_registration(self, function_setup):
    #     root = Pipeline("Sequence")
    #     annotator1 = BaseAnnotator("1")
    #     annotator2 = BaseAnnotator("2")
    #     pipeline_gui = robokudo_bt.gui.SetPipelineRedraw("P1")
    #
    #     root.add_child(annotator1)
    #     root.add_child(annotator2)
    #     root.add_child(pipeline_gui)
    #
    #     tree = robokudo_bt.garden.grow_tree(root)
    #     gui_manager = tree.root.children[0]
    #     assert isinstance(gui_manager, robokudo_bt.gui_manager.GUIManager)
    #     tree.tick()
    #     assert len(gui_manager.pipelines) == 1
    #     assert gui_manager.pipelines[0] == root
