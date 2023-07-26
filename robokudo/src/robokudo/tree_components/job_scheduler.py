import logging
from typing import Optional

import py_trees

import robokudo.utils.tree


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
        super().__init__(name)
        self.logger = logging.getLogger(__name__)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.fix_parent_relationships_after_plan = True

    def initialise(self):
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

        # Make sanity checks that we are in a correctly configured environment
        parent = self.parent
        assert (isinstance(parent, py_trees.Sequence))

        assert (parent.children[0] == self)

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
            self.logger.debug("Couldn't find solution for Job Scheduling. Aborting...")
            self.feedback_message = "Couldn't find solution for Job Scheduling. Aborting..."
            return py_trees.common.Status.FAILURE

        if len(parent.children) > 1:
            parent.remove_child(parent.children[1])  # remove the old job, if existing

        if self.fix_parent_relationships_after_plan:
            robokudo.utils.tree.fix_parent_relationship_of_childs(new_job)
        parent.add_child(new_job)  # add new job with instances from the original one

        return py_trees.common.Status.SUCCESS


class TaskbasedScheduler(JobSchedulerBase):
    def __init__(self, name="TaskbasedScheduler", tasks=dict()):
        """
        tasks should be a dict with key='task-identifier' and value a py_trees.Behaviour)
        """
        super().__init__(name)
        self.tasks = tasks

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        super().initialise()  # initialize the Job Scheduler

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        new_job = py_trees.Sequence("Job")

        if len(self.belief.belief.items()) == 0:
            task = "detect"
        else:
            task = "track"

        if task in self.tasks:
            job_elements = self.tasks[task]
            new_job.add_child(job_elements)
        else:
            self.logger.debug(f"Can't find task pipeline for '{task}'")

        return new_job


class IterativeJobScheduler(JobSchedulerBase):
    """
    A Job Scheduler that cycles iteratively through a list of given subtrees.
    Repeats from the beginning after the end of the list is reached.
    """

    def __init__(self, name="IterativeJobScheduler", tree_list=[]):
        super().__init__(name)
        self.tree_list = tree_list

        # Save a reference to the initial job with all the possible sub-behaviours
        self.idx = 0

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        assert (len(self.tree_list) > 0)

        new_job = py_trees.Sequence("Job")
        new_subtree = self.tree_list[self.idx]
        new_job.add_child(new_subtree)

        if self.idx < len(self.tree_list) - 1:
            self.idx += 1
        else:
            self.idx = 0

        return new_job
