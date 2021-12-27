import py_trees


class JobScheduler(py_trees.behaviour.Behaviour):
    def __init__(self, name="JobScheduler"):
        """
        Default construction. Minimal one-time init!
        """
        super(JobScheduler, self).__init__(name)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

        # Save a reference to the initial job with all the possible sub-behaviours
        self.job_behaviour = None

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

        # Make sanity checks that we are in a correctly configured environment
        #          JOB_SCHEDULING [SEQUENCE]
        #         /             |
        #  JOB_SCHEDULER      JOB [BEHAVIOUR]
        #                       |
        #
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        assert (parent.children[0] == self)
        assert (len(parent.children) == 2)

        assert (isinstance(parent.children[1], py_trees.Behaviour))

        self.job_behaviour = parent.children[1]

    def update(self):
        """
        Called every time the behavior is ticked.

        This will happen only once for the job scheduling.
        """

        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        job = parent.children[1]

        parent.remove_child(parent.children[1])  # remove the job

        # TODO
        # infer which subtree to add

        parent.add_child(job)  # re-add child

        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))
