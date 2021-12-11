import py_trees

import robokudo_bt.pipeline
# from robokudo_bt.gui_manager import GUIManager
import robokudo_bt.pipeline


class PipelineGUI(py_trees.behaviour.Behaviour):
    """
    A Behavior that is used to indicate that a Pipeline should get handled by the GUI Manager.
    Put this Behavior directly as a child on a robokudo_bt.pipeline.Pipeline
    """
    def __init__(self, name):
        super(PipelineGUI, self).__init__(name=name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

    def initialise(self):
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

    def setup(self, timeout):
        self.logger.debug("%s.setup()" % self.__class__.__name__)

        return True

    def update(self):
        self.logger.debug("%s.update()" % self.__class__.__name__)
        gui_manager = self.find_gui_manager()
        if gui_manager is None:
            self.logger.warning(
                "You've put a PipelineGUI behavior in your tree but the tree doesn't contain a GUI Manager")
        else:
            # assert (isinstance(gui_manager, GUIManager))

            assert (isinstance(self.parent, robokudo_bt.pipeline.Pipeline))
            gui_manager.trigger_gui_update(self.parent)

        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    # Return the instance of the GUIManager which should be in a Parallel composite right after the root
    def find_gui_manager(self):
        current_parent = self.parent
        while current_parent is not None:
            if current_parent.parent is None:  # found the root node
                root = current_parent
                break
            else:
                current_parent = current_parent.parent

        assert (isinstance(root, py_trees.composites.Parallel))

        if not len(root.children) >= 2:
            return None

        gui_manager = root.children[0]
        # if not isinstance(gui_manager, GUIManager):
        #     return None

        return gui_manager
