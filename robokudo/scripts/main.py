#!/usr/bin/env python3
import os

import rospkg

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


def main(ae: str, ros_pkg: str, include_gui: bool = True):
    module_loader = ModuleLoader()

    loaded_ae = module_loader.load_ae(ros_pkg_name=ros_pkg, module_name=ae)
    ae_root = robokudo.garden.grow_tree(loaded_ae.implementation(), include_gui=include_gui)
    # mimic the setup_with_descendants available in newer versions
    for child in ae_root.root.children:
        for node in child.iterate():
            node.setup(0)
        ae_root.root.setup(0)
    run_ae(ae_name=ae, ae_root=ae_root)


def get_logging_levels_path():
    rospack = rospkg.RosPack()
    try:
        package_path = Path(rospack.get_path(robokudo.defs.PACKAGE_NAME))
    except:
        raise Exception(f"ROS package with name '{robokudo.defs.PACKAGE_NAME}' does not exist")
    else:
        ll_path = package_path.joinpath("scripts").joinpath("logging_levels.yaml")
        if not ll_path.exists():
            logger.error(
                f"there is no logging_levels.yaml at '{ll_path}'")
        return ll_path


if __name__ == '__main__':
    rospy.init_node(robokudo.defs.PACKAGE_NAME)
    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

    ll_path = get_logging_levels_path()
    configure_logging(logging_config_file_name=ll_path)

    ros_nodes = rosnode.get_node_names()
    logger.debug(f"visible ros nodes: {ros_nodes}")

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

    args = parser.parse_args()

    if not re.match("^[A-Za-z0-9_-]*$", args.ae):
        logger.error(
            f"Invalid AE name supplied: {args.ae} contains chars other than alphanum, - and _.")
        sys.exit(1)

    main(ae=args.ae, ros_pkg=args.ros_pkg, include_gui=not args.headless)
