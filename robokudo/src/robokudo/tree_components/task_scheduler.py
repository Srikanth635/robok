"""Task scheduling components for behavior trees.

This module provides base classes for implementing task schedulers in behavior trees.
Task schedulers are responsible for dynamically arranging and managing behavior tree
nodes during execution.

The module supports:

* Dynamic behavior arrangement
* Task scheduling policies
* Job sequence management
* Tree structure validation
"""

import logging
from typing import Optional

import py_trees

import robokudo.utils.tree


class TaskSchedulerBase(py_trees.behaviour.Behaviour):
    """Base class for task scheduling behaviors.

    This behavior enables dynamic arrangement of known behaviors in a tree.
    It requires a specific tree structure:

    .. code-block:: text

        JOB_SCHEDULING [SEQUENCE]
        /             |
        JOB_SCHEDULER      JOB [SEQUENCE]
                        |

    :ivar fix_parent_relationships_after_plan: Whether to fix parent relationships after planning
    :type fix_parent_relationships_after_plan: bool
    """

    def __init__(self, name="TaskSchedulerBase"):
        """Initialize the task scheduler.

        :param name: Name of the scheduler node
        :type name: str
        """
        super().__init__(name)
        self.logger = logging.getLogger(__name__)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)
        self.fix_parent_relationships_after_plan = True

    def initialise(self):
        """Initialize and validate tree structure.

        Performs sanity checks to ensure the scheduler is in a correctly
        configured environment.
        """
        self.logger.debug("%s.initialise()" % self.__class__.__name__)

        # Make sanity checks that we are in a correctly configured environment
        parent = self.parent
        assert (isinstance(parent, py_trees.Sequence))

        assert (parent.children[0] == self)

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        """Plan the next job to be executed.

        This method must be implemented by derived classes to return a valid
        py_trees.Sequence representing the next job. The implementation must ensure
        proper parent-child relationships in the returned sequence.

        :return: New job sequence or None if no plan found
        :rtype: Optional[py_trees.Sequence]
        """
        return None

    def update(self):
        """Update the scheduler state.

        This method:
        * Gets a new job plan
        * Removes old job if present
        * Adds new job to tree
        * Fixes parent relationships if needed

        :return: SUCCESS if job planned and added, FAILURE otherwise
        :rtype: :class:`py_trees.common.Status`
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


class IterativeTaskScheduler(TaskSchedulerBase):
    """Task scheduler that cycles through a list of subtrees.

    This scheduler iteratively executes each subtree in its list in sequence,
    returning to the beginning after reaching the end.

    :ivar tree_list: List of subtrees to cycle through
    :type tree_list: list
    :ivar idx: Current index in tree_list
    :type idx: int
    """

    def __init__(self, name="IterativeTaskScheduler", tree_list=[]):
        """Initialize the iterative scheduler.

        :param name: Name of the scheduler node
        :type name: str
        :param tree_list: List of subtrees to cycle through
        :type tree_list: list
        """
        super().__init__(name)
        self.tree_list = tree_list
        self.idx = 0

    # TODO Since we might have the same node in multiple trees, we should not call setup on the same node multiple times.
    def setup(self, timeout):
        """Set up all trees in the list.

        .. note::
           Since nodes may appear in multiple trees, setup may be called
           multiple times on the same node.

        :param timeout: Maximum time allowed for setup
        :type timeout: float
        :return: True if setup successful
        :rtype: bool
        """
        for tree in self.tree_list:
            robokudo.utils.tree.setup_with_descendants_on_behavior(tree)
        return True

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        """Plan the next job by selecting the next tree in sequence.

        :return: New job sequence with next tree, or None if tree_list empty
        :rtype: Optional[py_trees.Sequence]
        """
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        assert (len(self.tree_list) > 0)

        new_job = py_trees.Sequence("Task")
        new_subtree = self.tree_list[self.idx]
        new_job.add_child(new_subtree)

        if self.idx < len(self.tree_list) - 1:
            self.idx += 1
        else:
            self.idx = 0

        return new_job
