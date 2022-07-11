#!/usr/bin/env python3
import argparse
import logging
import re
import sys
from pathlib import Path

import click
import py_trees
import py_trees_ros.trees

import robokudo.cas
import robokudo.annotators.core
import robokudo.tree_components
import robokudo.tree_components.better_parallel
import robokudo.pipeline
import robokudo.garden
import robokudo.gui
import robokudo.annotators.outputs
import robokudo.annotators.core
import robokudo.annotators.query
import robokudo.io.collection_reader
import robokudo.defs
from timeit import default_timer as timer

import rospkg

import rospy



##############################################################################
# Main
##############################################################################

def fix_logging(level: int = logging.WARNING):
    """
    Fix logging since rospy disables standard python logging.

    discussion: https://github.com/ros/ros_comm/issues/1384
    might get fixed soon: https://github.com/ros/ros_comm/pull/2243
    alternatively, you can redirect pythons logging to rospy with: logger = logging.getLogger(f'rosout.{__name__}')

    Parameters
    ----------
    level : int, optional
        logging level from standard python logging
    """
    console = logging.StreamHandler()
    formatter = logging.Formatter(
        '%(name)-28s %(levelname)-8s %(asctime)-28s %(filename)s:%(lineno)-20s %(funcName)-28s %(message)s')
    console.setFormatter(formatter)
    logging.getLogger().addHandler(console)
    logging.getLogger().setLevel(level)


def get_ros_package_path_by_name(ros_pkg_name: str) -> Path:
    """
    Get the ros package path given the name of the package.

    The ros package has to be in located in the same workspace.

    Parameters
    ----------
    ros_pkg_name : str
        name of the ros package where the AE is located

    Returns
    -------
    ros_pkg_path : Path
        path object for the ros package path
    """
    rospack = rospkg.RosPack()
    try:
        package_path = Path(rospack.get_path(ros_pkg_name))
    except:
        raise Exception(f"ROS package with name '{ros_pkg_name}' does not exist")
    else:
        logger.debug(f"found ros package path: {package_path}")
        return package_path


def get_ae_path(ae_name: str, ros_pkg_name: str) -> Path:
    """
    Run Analysis Engine (AE) given the AE name and the ros package name where the AE is located.

    The AE path within the package is meant to be: $package_path/src/robokudo_example_package/descriptors/analysis_engines/.

    Parameters
    ----------
    ae_name : str
        name of the AE
    ros_pkg_name : str
        name of the ros package where the AE is located

    Returns
    -------
    ae_path : Path
        path object for the AE
    """
    package_path = get_ros_package_path_by_name(ros_pkg_name=ros_pkg_name)
    ae_dir = Path("src").joinpath(ros_pkg_name).joinpath("descriptors").joinpath(
        "analysis_engines")
    ae_dir_path = package_path.joinpath(ae_dir)

    if not ae_dir_path.exists():
        logger.error(f"The path for AEs does not exist in the '{ros_pkg_name}' package, expected path: {ae_dir_path}")
        sys.exit(1)

    ae_path = ae_dir_path.joinpath(f"{ae_name}.py")
    if not ae_path.exists():
        logger.error(f"Couldn't find AE with name '{ae_name}' in '{ae_path}'")
        sys.exit(1)

    logger.debug(f"found path to AE: {ae_path}")
    return ae_path


def load_ae(ae_name: str, ros_pkg_name: str):
    """
    Run Analysis Engine (AE) given the AE name and the ros package name where the AE is located.

    The ros package has to be in located in the same workspace.
    The AE path within the package is meant to be: $package_path/src/robokudo_example_package/descriptors/analysis_engines/.

    Parameters
    ----------
    ae_name : str
        name of the AE
    ros_pkg_name : str
        name of the ros package where the AE is located

    Returns
    -------
    ae_root
        root of the AE
    """
    ae_path = get_ae_path(ae_name=ae_name, ros_pkg_name=ros_pkg_name)
    logger.info(f"loading AE with name '{ae_name}' from package '{ros_pkg_name}'...")

    from importlib.util import spec_from_loader, module_from_spec
    from importlib.machinery import SourceFileLoader

    spec = spec_from_loader("robokudo.LoadedAnalysisEngine",
                            SourceFileLoader("robokudo.LoadedAnalysisEngine", str(ae_path)))
    mod = module_from_spec(spec)
    spec.loader.exec_module(mod)
    loaded_ae = mod.AnalysisEngine()
    ae_root = robokudo.garden.grow_tree(loaded_ae.implementation())

    # mimic the setup_with_descendants available in newer versions
    for child in ae_root.root.children:
        for node in child.iterate():
            node.setup(0)
        ae_root.root.setup(0)

    return ae_root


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
    ae_root = load_ae(ae_name=ae, ros_pkg_name=ros_pkg)
    run_ae(ae_name=ae, ae_root=ae_root)


if __name__ == '__main__':
    # py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node(robokudo.defs.PACKAGE_NAME)
    fix_logging(level=logging.DEBUG)
    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

    parser = argparse.ArgumentParser(prefix_chars='_')
    parser.add_argument('_ae', dest='ae', type=str, nargs='?', const=1, default="demo", help='Analysis Engine to run')
    parser.add_argument('_ros_pkg', dest='ros_pkg', type=str, nargs='?', const=1, default=robokudo.defs.PACKAGE_NAME,
                        help='ROS package containing the Analysis Engine to run')
    args = parser.parse_args()

    if not re.match("^[A-Za-z0-9_-]*$", args.ae):
        logger.error(f"Invalid AE name supplied: {args.ae} contains chars other than alphanum, - and _.")
        sys.exit(1)

    main(ae=args.ae, ros_pkg=args.ros_pkg)
