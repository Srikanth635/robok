#!/usr/bin/env python3
import os

os.environ['TF_CPP_MIN_LOG_LEVEL'] = '2'

import argparse
import logging
from pathlib import Path

import rosnode
import re
import sys

import rospy
import py_trees
import py_trees_ros.trees
from timeit import default_timer as timer

import robokudo.defs
import robokudo.garden
from robokudo.utils.logging_configuration import configure_logging
from robokudo.utils.module_loader import ModuleLoader


##############################################################################
# Main
##############################################################################


def run_ae(ae_name: str, ae_root: py_trees_ros.trees.BehaviourTree):
    """
    Run Analysis Engine (AE) given the AE behavior tree root.

    Parameters
    ----------
    ae_name : str
        name of the AE
    ae_root: py_trees_ros.trees.BehaviourTree
        root of the AE behavior tree
    """
    logger.info(f"running AE with name '{ae_name}'...")

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)

    rate = rospy.Rate(5)  # in hz
    i = 0
    while not rospy.is_shutdown():
        try:
            logger.info(f"--------- Tick {i} ---------")
            assert (isinstance(ae_root, py_trees.BehaviourTree))
            start = timer()
            ae_root.tick()
            end = timer()
            logger.info(f"Execution took {end - start} seconds\n")
            # py_trees.display.print_ascii_tree(root.root, show_status=True)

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


def main(ae: str, ros_pkg: str):
    module_loader = ModuleLoader()

    for file in Path("../src/robokudo/action_servers").iterdir():
        file_name = file.name
        if file_name.endswith(".py") and file_name != "action_server_base.py":
            server_name = file_name.removesuffix(".py")
            action_server = module_loader.load_action_server(
                ros_pkg_name=robokudo.defs.PACKAGE_NAME,
                module_name=server_name)
            logger.info(f"started action server '{action_server.node_name}'")

    loaded_ae = module_loader.load_ae(ros_pkg_name=ros_pkg, module_name=ae)
    ae_root = robokudo.garden.grow_tree(loaded_ae.implementation())
    # mimic the setup_with_descendants available in newer versions
    for child in ae_root.root.children:
        for node in child.iterate():
            node.setup(0)
        ae_root.root.setup(0)
    run_ae(ae_name=ae, ae_root=ae_root)


if __name__ == '__main__':
    rospy.init_node(robokudo.defs.PACKAGE_NAME)
    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")
    configure_logging(logging_config_file_name="logging_levels.yaml")
    ros_nodes = rosnode.get_node_names()
    logger.info(f"visible ros nodes: {ros_nodes}")

    parser = argparse.ArgumentParser(prefix_chars='_')
    parser.add_argument('_ae', dest='ae', type=str, nargs='?', const=1, default="demo",
                        help='Analysis Engine to run')
    parser.add_argument('_ros_pkg', dest='ros_pkg', type=str, nargs='?', const=1,
                        default=robokudo.defs.PACKAGE_NAME,
                        help='ROS package containing the Analysis Engine to run')
    args = parser.parse_args()

    if not re.match("^[A-Za-z0-9_-]*$", args.ae):
        logger.error(
            f"Invalid AE name supplied: {args.ae} contains chars other than alphanum, - and _.")
        sys.exit(1)

    main(ae=args.ae, ros_pkg=args.ros_pkg)
