import os
from timeit import default_timer
from concurrent.futures import ThreadPoolExecutor

import py_trees

import robokudo.display
import robokudo.utils.tree


def create_dir_if_not_exists(path):
    if not os.path.exists(path):
        os.makedirs(path)


def render_now(behaviour: py_trees.Behaviour):
    """
    The rendering method to generate the behaviour tree snapshots on the disk.
    :param behaviour:  A RenderTreeToDot or RenderTreeToDotDecorator instance.
    """
    start_timer = default_timer()

    if behaviour.create_dir_for_path:
        create_dir_if_not_exists(behaviour.path)

    # Go up until we find the root
    root = robokudo.utils.tree.find_root(behaviour)

    robokudo.display.render_dot_tree(root, name=f'RKTree{behaviour.suffix}-{behaviour.counter}',
                                     threadpool_executor=behaviour.executor, path_prefix=behaviour.path)

    behaviour.counter += 1
    end_timer = default_timer()
    behaviour.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'


class RenderTreeToDot(py_trees.Behaviour):
    def __init__(self, path=None, suffix=""):
        super().__init__(name="RenderToDot")
        self.path = path  # This should be a directory.
        self.counter = 0
        self.create_dir_for_path = True
        self.executor = ThreadPoolExecutor(max_workers=10)
        self.suffix = suffix

    def update(self):
        render_now(self)
        return py_trees.Status.SUCCESS


class RenderTreeToDotDecorator(py_trees.decorators.Decorator):
    def __init__(self, child=None, path=None, suffix="", trigger_when_status_is=None):
        """

        :param path: The directory where logs shall be written to
        :param suffix: The suffix to append to the filename after the static prefic
        :param trigger_when_status_is: Only trigger the rendering action if the decorated child returns
                                       one of the status types in this list
        """
        super().__init__(name="RenderToDotDecorator", child=child)

        if trigger_when_status_is is None:
            trigger_when_status_is = [py_trees.Status.SUCCESS, py_trees.Status.FAILURE]
        self.trigger_when_status_is = trigger_when_status_is

        self.path = path  # This should be a directory.
        self.counter = 0
        self.create_dir_for_path = True
        self.executor = ThreadPoolExecutor(max_workers=10)
        self.suffix = suffix

    def update(self):
        if self.decorated.status in self.trigger_when_status_is:
            render_now(self)

        return self.decorated.status
