import logging
from typing import Optional, Callable

import py_trees

import robokudo.tree_components.task_scheduler
import robokudo.utils.tree
from robokudo.cas import CASViews
from robokudo_msgs.action import Query
from robokudo.utils.tree import add_child_to_parent


class QueryBasedScheduler(robokudo.tree_components.task_scheduler.TaskSchedulerBase,
                          robokudo.annotators.core.BaseAnnotator):
    """
    A Task Scheduler that checks the active Query in the CAS to infer which perception subtree to execute.
    You can apply a function to infer per use-case which perception tree you want to incorporate.

    Original implementation by Malte Huerkamp
    """

    def __init__(self, name="QueryBasedScheduler", tasks=None, filter_fn: Callable[[Query.Goal], str] = None):
        """
        Tasks should be a dict with key='task-identifier' and value a py_trees.Behaviour)

        :param: filter_fn a callable/function which returns a string with the identifier of the subtree to include.
        This function will receive the CASViews.QUERY and can then decide which subtree identifier is the desired one.
        """
        super().__init__(name)
        if tasks is None:
            tasks = dict()
        self.tasks = tasks
        self.filter_fn = filter_fn

    def setup(self, timeout=None,node=None,**kwargs):
        for task in self.tasks:
            robokudo.utils.tree.setup_with_descendants_on_behavior(self.tasks[task])
        return True

    def plan_new_job(self) -> Optional[py_trees.composites.Sequence]:
        parent = self.parent
        assert (isinstance(parent, py_trees.composites.Sequence))

        new_job = py_trees.composites.Sequence("Task",memory=True)

        query = self.get_cas().get(CASViews.QUERY)

        task_key = self.filter_fn(query)
        self.logger.info(f"Running perception task: {task_key}")

        if task_key in self.tasks.keys():
            job_elements = self.tasks[task_key]
            # p = job_elements.parent
            add_child_to_parent(new_job, job_elements)
        else:
            self.logger.debug(f"Can't find task pipeline for '{task_key}'")
            return None

        return new_job
