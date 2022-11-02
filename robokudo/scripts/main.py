#!/usr/bin/env python3
import argparse
import logging
import yaml
import re
import sys

import rospy
import py_trees
import py_trees_ros.trees
from timeit import default_timer as timer

import robokudo.defs
from robokudo.utils.module_loader import ModuleLoader


##############################################################################
# Main
##############################################################################

def configure_logging():
    """
    Configures the python default logger.

    The logging level for each logger of each module can be set in logging_levels.py.
    If you add a new library you may add its loggers to that file.
    All loggers are forwarded to the standard python logging module (incl. rospy).
    This forwarding is necessary because rospy has its own logging system and disables pythons
    default logging system.

    Fix logging since rospy disables standard python logging.
    discussion: https://github.com/ros/ros_comm/issues/1384
    might get fixed soon: https://github.com/ros/ros_comm/pull/2243
    """
    console = logging.StreamHandler()
    formatter = logging.Formatter(
        '%(name)-28s %(levelname)-8s %(asctime)-28s %(filename)s:%(lineno)-20s %(funcName)-28s %(message)s')
    console.setFormatter(formatter)
    logging.getLogger().addHandler(console)
    with open('logging_levels.yaml', 'r') as yaml_file:
        logging_config = yaml.safe_load(yaml_file)
        for logger_name, level in logging_config.items():
            logging.getLogger(logger_name).setLevel(level)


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
    ae_root = module_loader.load_ae(ros_pkg_name=ros_pkg, module_name=ae, include_gui=include_gui)
    run_ae(ae_name=ae, ae_root=ae_root)


if __name__ == '__main__':
    rospy.init_node(robokudo.defs.PACKAGE_NAME)
    configure_logging()
    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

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
