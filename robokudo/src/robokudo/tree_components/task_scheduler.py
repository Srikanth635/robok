import logging
from typing import Optional

import py_trees

import robokudo.utils.tree
from py_trees.composites import Sequence



from robokudo.utils.error_handling import catch_and_raise_to_blackboard


class TaskSchedulerBase(py_trees.behaviour.Behaviour):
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

    def __init__(self, name="TaskSchedulerBase"):
        super().__init__(name)
        self.logger = logging.getLogger(__name__)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.fix_parent_relationships_after_plan = True

    def initialise(self):
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

        # Make sanity checks that we are in a correctly configured environment
        parent = self.parent
        assert (isinstance(parent, Sequence))

        assert (parent.children[0] == self)

    def plan_new_job(self) -> Optional[Sequence]:
        """
        Get the new job that should be applied by the JobScheduler.

        It is the responsibility of your method to return a valid py_trees.Sequence.
        This means especially that you have to make sure that your parent and children relations
        should be intact. This is important if you have to keep Instances of your Behaviours/Annotators
        which might get changed when being put into different py_trees.Behaviours.

        :return: py_trees.Sequence if it can be computed or None if no plan could be found.
        """
        return None

    @catch_and_raise_to_blackboard
    def update(self):
        """
        Called every time the behavior is ticked.

        This will happen only once for the job scheduling.
        """

        parent = self.parent
        assert (isinstance(parent, Sequence))

        new_job = self.plan_new_job()

        if new_job is None:
            self.logger.debug("Couldn't find solution for Job Scheduling. Aborting...")
            self.feedback_message = "Couldn't find solution for Job Scheduling. Aborting..."
            raise Exception(self.feedback_message)

        if len(parent.children) > 1:
            parent.remove_child(parent.children[1])  # remove the old job, if existing

        if self.fix_parent_relationships_after_plan:
            robokudo.utils.tree.fix_parent_relationship_of_childs(new_job)
        parent.add_child(new_job)  # add new job with instances from the original one

        return py_trees.common.Status.SUCCESS


class IterativeTaskScheduler(TaskSchedulerBase):
    """
    A Task Scheduler that cycles iteratively through a list of given subtrees.
    Repeats from the beginning after the end of the list is reached.
    """

    def __init__(self, name="IterativeTaskScheduler", tree_list=[]):
        super().__init__(name)
        self.tree_list = tree_list

        # Save a reference to the initial job with all the possible sub-behaviours
        self.idx = 0

    def setup(self, timeout):
        # TODO Since we might have the same node in multiple trees, we might call setup multiple times
        #   => Find a way to get around this
        for tree in self.tree_list:
            robokudo.utils.tree.setup_with_descendants_on_behavior(tree)
        return True

    def plan_new_job(self) -> Optional[Sequence]:
        parent = self.parent
        assert (isinstance(parent, Sequence))

        assert (len(self.tree_list) > 0)

        new_job = Sequence(name="Task",memory=True)
        new_subtree = self.tree_list[self.idx]
        new_job.add_child(new_subtree)

        if self.idx < len(self.tree_list) - 1:
            self.idx += 1
        else:
            self.idx = 0

        return new_job
