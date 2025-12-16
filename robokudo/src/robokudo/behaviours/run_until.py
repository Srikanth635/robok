"""
Timing behavior for RoboKudo behavior trees.

This module provides a behavior that runs for a specified duration before
succeeding. It can be used to:

* Create timed delays in behavior trees
* Implement timeout mechanisms
* Create periodic behaviors with reset capability

The behavior tracks elapsed time across multiple ticks and supports optional
automatic reset after completion.
"""
import time

import py_trees


class RunUntil(py_trees.Behaviour):
    """
    Returns py_trees.Status.RUNNING until wait_seconds is reached starting from the first call to update. If update is
    called after the Behaviour waited for wait_seconds or longer py_trees.Status.SUCCESS will be returned.
    If reset_on_done is True this will start over after returning py_trees.Status.SUCCESS once.

    :ivar wait_seconds: Number of seconds to wait before succeeding
    :type wait_seconds: float
    :ivar reset_on_done: Whether to reset timer after succeeding
    :type reset_on_done: bool
    :ivar waited_seconds: Accumulated wait time so far
    :type waited_seconds: float
    :ivar last_time: Timestamp of last update
    :type last_time: float
    """

    def __init__(self, name="RunUntil", wait_seconds: float = 10, reset_on_done: bool = True) -> None:
        """
        Initialize the RunUntil behavior.

        :param name: Name of the behavior node, defaults to "RunUntil"
        :type name: str, optional
        :param wait_seconds: Number of seconds to wait before succeeding, defaults to 10
        :type wait_seconds: float, optional
        :param reset_on_done: Whether to reset timer after succeeding, defaults to True
        :type reset_on_done: bool, optional
        """
        super().__init__(name=name)
        self.wait_seconds = wait_seconds
        self.reset_on_done = reset_on_done
        self.waited_seconds = 0
        self.last_time = None

    def initialise(self) -> None:
        """
        Reset the behavior's internal timing state.

        Called when the behavior is first ticked and after it completes
        if reset_on_done is True.
        """
        self.waited_seconds = 0
        self.last_time = None

    def update(self) -> py_trees.common.Status:
        """
        Update the behavior's elapsed time and check for completion.

        This method:
        * Updates the total elapsed time since initialization
        * Checks if the wait duration has been reached
        * Handles resetting if configured to do so
        * Returns appropriate status based on elapsed time

        :return: SUCCESS if wait_seconds has elapsed, RUNNING otherwise
        :rtype: py_trees.common.Status
        """
        current_time: float = time.time()
        if self.last_time is not None:
            self.waited_seconds += current_time - self.last_time
        self.last_time = current_time

        if self.waited_seconds >= self.wait_seconds:
            if self.reset_on_done:
                self.initialise()
            return py_trees.Status.SUCCESS

        return py_trees.Status.RUNNING
