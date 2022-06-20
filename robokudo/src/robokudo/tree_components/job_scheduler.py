from typing import Optional

import py_trees

from robokudo.utils.tree import find_children_with_name


class JobSchedulerBase(py_trees.behaviour.Behaviour):
    """
    This Behaviour enables a dynamic arrangement of known Behaviours.
    It assumes that it is placed in a certain configuration in a behaviour tree:
        #
        #          JOB_SCHEDULING [SEQUENCE]
        #         /             |
        #  JOB_SCHEDULER      JOB [SEQUENCE]
        #                       |
        #
    During startup this class will save the Job Sequence which contains as a (direct) children all
    the Annotators that might need to get scheduled.

    Please note:
    In order to use this class, please use one of the deriving classes.
    """

    def __init__(self, name="JobScheduler"):
        """
        Default construction. Minimal one-time init!
        """
        super(JobSchedulerBase, self).__init__(name)
        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)

        # Save a reference to the initial job with all the possible sub-behaviours
        self.job_behaviour = None

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.rk_logger.debug("%s.setup()" % self.__class__.__name__)
        return True

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.rk_logger.debug("%s.initialise()" % self.__class__.__name__)

        # Make sanity checks that we are in a correctly configured environment
        parent = self.parent
        assert (isinstance(parent, py_trees.Sequence))

        assert (parent.children[0] == self)
        assert (len(parent.children) == 2)

        assert (isinstance(parent.children[1], py_trees.Sequence))

        # Save the original job behaviour on the first run
        if self.job_behaviour is None:
            self.job_behaviour = parent.children[1]

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        """
        Get the new job that should be applied by the JobScheduler.

        It is the responsibility of your method to return a valid py_trees.Sequence.
        This means especially that you have to make sure that your parent and children relations
        should be intact. This is important if you have to keep Instances of your Behaviours/Annotators
        which might get changed when being put into different py_trees.Behaviours.

        :return: py_trees.Sequence if it can be computed or None if no plan could be found.
        """
        return None

    def update(self):
        """
        Called every time the behavior is ticked.

        This will happen only once for the job scheduling.
        """

        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        new_job = self.plan_new_job()

        if new_job is None:
            self.rk_logger.debug("Couldn't find solution for Job Scheduling. Aborting...")
            self.feedback_message = "Couldn't find solution for Job Scheduling. Aborting..."
            return py_trees.common.Status.FAILURE

        parent.remove_child(parent.children[1])  # remove the job
        parent.add_child(new_job)  # add new job with instances from the original one

        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.rk_logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


class TogglingJobScheduler(JobSchedulerBase):
    def __init__(self, name="TogglingJobScheduler"):
        """
        Default construction. Minimal one-time init!
        """
        super(TogglingJobScheduler, self).__init__(name)

        # Save a reference to the initial job with all the possible sub-behaviours
        self.count = 0

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        super(TogglingJobScheduler, self).initialise()  # initialize the Job Scheduler

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        new_job = py_trees.Sequence("Job")

        if self.count == 0:
            self.rk_logger.debug("Setting the original job")
            # parent.add_child(self.job_behaviour)  # Please note that this will not work,
            #                                         because add_child for the individual annotators
            #                                         will set the parent attribute on the child to the new job sequence
            #                                         and therefore the parent reference in the childs might not point
            #                                         to the original job_behavior anymore.
            new_job.add_child(find_children_with_name(self.job_behaviour, "CollectionReader"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "ImagePreprocessor"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "Slow1"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "Slow2"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "Slow3"))

            self.count = 1
        else:
            self.rk_logger.debug("Setting the new job")
            new_job.add_child(find_children_with_name(self.job_behaviour, "CollectionReader"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "ImagePreprocessor"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "Slow3"))
            new_job.add_child(find_children_with_name(self.job_behaviour, "Slow1"))

            self.count = 0

        return new_job
