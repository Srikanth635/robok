#!/usr/bin/env python3
import os

os.environ['TF_CPP_MIN_LOG_LEVEL'] = '2'

import argparse
import logging
import rclpy
from rclpy.node import Node
import re
import sys


import py_trees
import py_trees_ros.trees
from timeit import default_timer as timer

import robokudo.defs
import robokudo.garden
from robokudo.utils.tree import setup_with_descendants_rk
from robokudo.utils.logging_configuration import configure_logging
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.file_loader import FileLoader


##############################################################################
# Main
##############################################################################


def run_ae(ae_name: str, ae_root: py_trees_ros.trees.BehaviourTree, tickrate: int = 5):
    """
    Run Analysis Engine (AE) given the AE behavior tree root.

    Parameters
    ----------
    ae_name : str
        name of the AE
    ae_root: py_trees_ros.trees.BehaviourTree
        root of the AE behavior tree
    tickrate: int
        The rate in hz which is used to tick the Behavior Tree
    """
    logger.info(f"running AE with name '{ae_name}'...")

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)

    rate = rospy.Rate(tickrate)  # in hz
    i = 0
    while not rospy.is_shutdown():
        try:
            # logger.info(f"--------- Tick {i} ---------")
            assert (isinstance(ae_root, py_trees.BehaviourTree))
            start = timer()
            ae_root.tick()
            end = timer()
            # logger.info(f"Execution took {end - start} seconds\n")

            if ae_root.root.children[0].status == py_trees.Status.FAILURE:
                rospy.signal_shutdown("GUI exit called.")

            i = i + 1

        except KeyboardInterrupt:
            break

        try:
            rate.sleep()
        except rospy.ROSTimeMovedBackwardsException:
            # This might happen when bag files are looped with sim time.
            pass


def main():
    parser = argparse.ArgumentParser(description='This script runs a specified Analysis Engine (AE) from a given ROS package. It can run in GUI mode or headless mode, and the behavior tree tick rate can be adjusted.')
    parser.add_argument('--ae', type=str, default='demo', help='Analysis Engine to run')
    parser.add_argument('--ros_pkg', type=str, default=robokudo.defs.PACKAGE_NAME, help='ROS package containing the Analysis Engine to run')
    parser.add_argument('--headless', action='store_true', help='Boolean parameter to define, if RoboKudo should run with a GUI (true) or headless (false)')
    parser.add_argument('--nodesuffix', type=str, default="", help='A suffix to be added to the ROS node of RoboKudo')
    parser.add_argument('--tickrate', type=int, default=5, help='The rate in hz which is used to tick the Behavior Tree')
    args = parser.parse_args()

    module_loader = ModuleLoader()
    loaded_ae = module_loader.load_ae(ros_pkg_name=args.ros_pkg, module_name=args.ae)
    ae_root = robokudo.garden.grow_tree(loaded_ae.implementation(), include_gui=not args.headless)
    robokudo.utils.tree.setup_with_descendants_rk(ae_root)
    run_ae(ae_name=args.ae, ae_root=ae_root, tickrate=args.tickrate)



def get_logging_levels_path():
    package_path = robokudo.utils.file_loader.FileLoader().get_ros_pkg_path(robokudo.defs.PACKAGE_NAME)

    ll_path = package_path.joinpath("scripts").joinpath("logging_levels.yaml")
    if not ll_path.exists():
        raise OSError(f"there is no logging_levels.yaml at '{ll_path}'")
    return ll_path


if __name__ == '__main__':
    parser = argparse.ArgumentParser(prefix_chars='_')
    parser.add_argument('_ae', dest='ae', type=str, nargs='?', const=1, default="demo",
                        help='Analysis Engine to run')
    parser.add_argument('_ros_pkg', dest='ros_pkg', type=str, nargs='?', const=1,
                        default=robokudo.defs.PACKAGE_NAME,
                        help='ROS package containing the Analysis Engine to run')
    parser.add_argument('_headless', action='store_true',
                        help='Boolean parameter to define, if RoboKudo should run with a GUI (true) or headless ('
                             'false).')
    parser.set_defaults(headless=False)
    parser.add_argument('_nodesuffix', dest='nodesuffix', type=str, nargs='?', const=1, default="",
                        help='A suffix to be added to the ROS node of RoboKudo')
    parser.add_argument('_tickrate', dest='tickrate', type=int, nargs='?', const=1, default=5,
                        help='The rate in hz which is used to tick the Behavior Tree')

    args = parser.parse_args()

    if not re.match("^[A-Za-z0-9_-]*$", args.ae):
        print(f"Invalid AE name supplied: {args.ae} contains chars other than alphanum, - and _.")
        sys.exit(1)

    rospy.init_node(robokudo.defs.PACKAGE_NAME + args.nodesuffix)
    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

    ll_path = get_logging_levels_path()
    configure_logging(logging_config_file_name=ll_path)

    ros_nodes = rosnode.get_node_names()
    logger.debug(f"visible ros nodes: {ros_nodes}")

    main(ae=args.ae, ros_pkg=args.ros_pkg, include_gui=not args.headless, tickrate=args.tickrate)
