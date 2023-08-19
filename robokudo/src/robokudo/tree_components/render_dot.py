import os
from timeit import default_timer
from concurrent.futures import ThreadPoolExecutor

import py_trees

import robokudo.display


class RenderTreeToDot(py_trees.Behaviour):
    def __init__(self, path=None, suffix=""):
        super().__init__(name="RenderToDot")
        self.path = path # This shold be a directory.
        self.counter = 0
        self.create_dir_for_path = True
        self.executor = ThreadPoolExecutor(max_workers=10)
        self.suffix = suffix

    def update(self):
        start_timer = default_timer()

        if self.create_dir_for_path:
            if not os.path.exists(self.path):
                os.makedirs(self.path)

        # Go up until we find the root
        # cwd = os.getcwd()
        # print(f"Logging to: {cwd}")
        current_parent = self.parent
        previous_node = self
        while current_parent is not None:
            previous_node = current_parent
            current_parent = current_parent.parent
        robokudo.display.render_dot_tree(previous_node, name=f'RKTree{self.suffix}-{self.counter}',
                                         threadpool_executor=self.executor, path_prefix=self.path)

        self.counter += 1
        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
