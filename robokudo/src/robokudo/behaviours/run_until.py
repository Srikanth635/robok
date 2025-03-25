import time

import py_trees


class RunUntil(py_trees.Behaviour):
    """
    Returns py_trees.Status.RUNNING until wait_seconds is reached starting from the first call to update. If update is
    called after the Behaviour waited for wait_seconds or longer py_trees.Status.SUCCESS will be returned.
    If reset_on_done is True this will start over after returning py_trees.Status.SUCCESS once.
    """

    def __init__(self, name="RunUntil", wait_seconds: float = 10, reset_on_done: bool = True) -> None:
        super().__init__(name=name)
        self.wait_seconds = wait_seconds
        self.reset_on_done = reset_on_done
        self.waited_seconds = 0
        self.last_time = None

    def initialise(self) -> None:
        self.waited_seconds = 0
        self.last_time = None

    def update(self) -> py_trees.common.Status:
        current_time: float = time.time()
        if self.last_time is not None:
            self.waited_seconds += current_time - self.last_time
        self.last_time = current_time

        if self.waited_seconds >= self.wait_seconds:
            if self.reset_on_done:
                self.initialise()
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING
