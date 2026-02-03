from typing import Any

import py_trees
from py_trees.composites import Sequence

from robokudo.tree_components.task_scheduler import TaskSchedulerBase, IterativeTaskScheduler

class DummyBehaviour(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super().__init__(name)
        self._setup = False

    def setup(self, **kwargs: Any):
        self._setup = True

    def update(self):
        return py_trees.common.Status.SUCCESS

class TestTreeComponents:
    def test_iterative_task_scheduler(self):
        leaf_behaviour1 = DummyBehaviour("Behaviour1")
        par1 = py_trees.composites.Parallel("Par1", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par1.add_child(leaf_behaviour1)

        leaf_behaviour2 = DummyBehaviour("Behaviour2")
        par2 = py_trees.composites.Parallel("Par2", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par2.add_child(leaf_behaviour2)

        leaf_behaviour3 = DummyBehaviour("Behaviour3")
        par3 = py_trees.composites.Parallel("Par3", policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        par3.add_child(leaf_behaviour3)

        scheduler = IterativeTaskScheduler(tree_list=[par1, par2, par3])
        seq = Sequence("Seq1", memory=True, children=[scheduler])

        scheduler.initialise()

        scheduler.setup(timeout=1.0)
        assert all([leaf_behaviour1._setup, leaf_behaviour2._setup, leaf_behaviour3._setup])

        for job in [par1, par2, par3, par1]:
            status = scheduler.update()
            assert status == py_trees.common.Status.SUCCESS
            task = scheduler.parent.children[1]
            assert task.children[0].name == job.name
