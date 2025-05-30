"""Query-based task scheduling for behavior trees.

This module provides a task scheduler that uses queries in the CAS (Common Analysis Structure)
to determine which perception subtree to execute. It allows dynamic selection of perception
pipelines based on the current query state.

Original implementation by Malte Huerkamp.
"""

import logging
from typing import Optional, Callable

import py_trees

import robokudo.tree_components.task_scheduler
import robokudo.utils.tree
from robokudo.cas import CASViews
from robokudo_msgs.msg import QueryGoal


class QueryBasedScheduler(robokudo.tree_components.task_scheduler.TaskSchedulerBase,
                          robokudo.annotators.core.BaseAnnotator):
    """Task scheduler that uses CAS queries to select perception subtrees.

    This scheduler examines the active Query in the CAS to determine which perception
    subtree should be executed. It uses a configurable filter function to map queries
    to specific perception trees.

    :ivar tasks: Dictionary mapping task identifiers to behavior trees
    :type tasks: dict
    :ivar filter_fn: Function that maps queries to task identifiers
    :type filter_fn: Callable[[QueryGoal], str]
    """

    def __init__(self, name="QueryBasedScheduler", tasks=None, filter_fn: Callable[[QueryGoal], str] = None):
        """Initialize the query-based scheduler.

        :param name: Name of the scheduler node
        :type name: str
        :param tasks: Dictionary mapping task IDs to behavior trees
        :type tasks: dict
        :param filter_fn: Function that maps queries to task identifiers
        :type filter_fn: Callable[[QueryGoal], str]
        """
        super().__init__(name)
        if tasks is None:
            tasks = dict()
        self.tasks = tasks
        self.filter_fn = filter_fn

    def setup(self, timeout):
        """Set up all task trees.

        :param timeout: Maximum time allowed for setup
        :type timeout: float
        :return: True if setup successful
        :rtype: bool
        """
        for task in self.tasks:
            robokudo.utils.tree.setup_with_descendants_on_behavior(self.tasks[task])
        return True

    def plan_new_job(self) -> Optional[py_trees.Sequence]:
        """Plan the next job based on the current query.

        This method:
        * Gets the current query from CAS
        * Uses filter_fn to determine which task to run
        * Creates a new sequence with the selected task

        :return: New job sequence containing selected task, or None if no task found
        :rtype: Optional[py_trees.Sequence]
        """
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        new_job = py_trees.Sequence("Task")

        query = self.get_cas().get(CASViews.QUERY)

        task_key = self.filter_fn(query)
        self.logger.info(f"Running perception task: {task_key}")

        if task_key in self.tasks.keys():
            job_elements = self.tasks[task_key]
            new_job.add_child(job_elements)
        else:
            self.logger.debug(f"Can't find task pipeline for '{task_key}'")

        return new_job
