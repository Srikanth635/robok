"""Tree execution utilities for RoboKudo.

This module provides utilities for executing behavior trees in ROS environments.
It supports:

* One-shot tree execution with GUI option
* Rate-limited tree ticking
* Status monitoring and completion detection
* ROS time handling

Dependencies:

* py_trees for behavior tree functionality
* rospy for ROS integration
"""

import py_trees
import rospy
import typing

import robokudo


def run_tree_once(tree: py_trees.Behaviour, include_gui: bool = False,
                  max_iterations: int = 500,
                  tick_rate: int = 5) -> typing.Optional[py_trees.Status]:
    """Execute a behavior tree once with monitoring.

    This function:
    * Grows the tree with optional GUI
    * Sets up all descendants
    * Ticks the tree at specified rate
    * Monitors for completion via OneShot decorator
    * Handles ROS time exceptions

    :param tree: Root behavior of tree to execute
    :type tree: py_trees.Behaviour
    :param include_gui: Whether to show GUI visualization, defaults to False
    :type include_gui: bool, optional
    :param max_iterations: Maximum number of ticks before timeout, defaults to 500
    :type max_iterations: int, optional
    :param tick_rate: Rate to tick tree in Hz, defaults to 5
    :type tick_rate: int, optional
    :return: Final tree status (SUCCESS/FAILURE) or None if timed out
    :rtype: Optional[py_trees.Status]
    """
    ae_root = robokudo.garden.grow_tree(tree, include_gui=include_gui, run_once=True)
    robokudo.utils.tree.setup_with_descendants_rk(ae_root)
    rate = rospy.Rate(tick_rate)  # in hz
    i = 0
    while not rospy.is_shutdown() and i < max_iterations:
        ae_root.tick()
        i = i + 1
        # print(f"Tick {i}")

        # We need to lookup the existence of the OneShot Decorator
        # It will take care that we have a central point to check the overall execution status
        assert (isinstance(ae_root.root, py_trees.decorators.OneShot))

        one_shot = ae_root.root
        # Is execution done? OneShot should either be FAILURE or SUCCESS. Otherwise the tree has to be ticked longer
        if one_shot.status in [py_trees.Status.SUCCESS, py_trees.Status.FAILURE]:
            return one_shot.status

        try:
            rate.sleep()
        except rospy.ROSTimeMovedBackwardsException:
            # This might happen when bag files are looped with sim time.
            pass

    return None
