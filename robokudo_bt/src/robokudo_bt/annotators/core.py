import py_trees
import robokudo_bt.pipeline

class BaseAnnotator(py_trees.behaviour.Behaviour):
    def __init__(self, name="Annotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(BaseAnnotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        # self.logger.debug("%s" % (get_line_context(self)))

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

    def keyCallback(self, key):
        self.logger.debug("%s.keyCallback() got %i" % (self.__class__.__name__, key))

    def getCAS(self):
        """
        Get the CAS that is in the parent Robokudo pipeline.
        """
        if self.parent == None:
            return None
        if type(self.parent) == robokudo_bt.pipeline.Pipeline:
            self.logger.debug("found pipeline parent")
            return self.parent.cas
        else:
            # TODO - make this better How can we traverse over bt nodes that are no annotators?
            return None
