#!/usr/bin/env python3
import asyncio
import os
from rclpy.task import Future
os.environ['TF_CPP_MIN_LOG_LEVEL'] = '2'
import re
import py_trees
import py_trees_ros.trees
from timeit import default_timer as timer
from py_trees_ros.trees import BehaviourTree
import robokudo.defs
import robokudo.garden
from robokudo.utils.tree import setup_with_descendants_rk
from robokudo.utils.logging_configuration import configure_logging
from robokudo.utils.module_loader import ModuleLoader
from robokudo.utils.file_loader import FileLoader
from rclpy.executors import SingleThreadedExecutor
import argparse
import sys
import logging
import rclpy
from rclpy.parameter import Parameter
import rclpy.exceptions
from rclpy.executors import MultiThreadedExecutor
import time
# Ensure rclpy is not shutdown twice



def run_ae(ae_name: str, node: rclpy.node.Node, ae_root: py_trees_ros.trees.BehaviourTree, tickrate: int = 5):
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
    logger=logging.getLogger('logger')
    logger.info(f"running AE with name '{ae_name}'...")

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)
    i=0

    # Create a timer to tick the behavior tree at the specified tickrate
    def tick_tree() :
        nonlocal i
        try :

            logger.warning(f"--------- Tick {i} ---------")
            assert isinstance(ae_root, py_trees_ros.trees.BehaviourTree)
            start = timer()
            ae_root.tick()
            end = timer()
            logger.warning(f"Execution took {end - start} seconds\n")
            child_statuses = [child.status for child in ae_root.root.children]
            logger.warning(f"Child statuses: {child_statuses}")
            logger.info("Current Behavior Tree:")
            if ae_root.root.children[0].status == py_trees.common.Status.FAILURE :
                rclpy.signal_shutdown("GUI exit called.")
            i += 1
        except Exception as e :
            logger.error(f"Exception occurred: {e}")
        # except KeyboardInterrupt:
        #     break
    node.create_timer(1.0 / tickrate, tick_tree)

def main(ae: str, ros_pkg: str, node: rclpy.node.Node, include_gui: bool = True, tickrate: int = 5):
    module_loader = ModuleLoader()
    # camera_config = robokudo.descriptors.camera_configs.config_kinect_robot_wo_transform.CameraConfig()
    # camera_interface = KinectCameraInterface(camera_config, node=node)

    loaded_ae = module_loader.load_ae(ros_pkg_name=ros_pkg, module_name=ae)
    ae_root = robokudo.garden.grow_tree(loaded_ae.implementation(), node=node, include_gui=include_gui)
    # mimic the setup_with_descendants available in newer versions of py_trees
    robokudo.utils.tree.setup_with_descendants_rk(ae_root)
    run_ae(ae_name=ae, node=node,ae_root=ae_root, tickrate=tickrate)




def get_logging_levels_path():
    package_path = robokudo.utils.file_loader.FileLoader().get_ros_pkg_path(robokudo.defs.PACKAGE_NAME)

    ll_path = package_path.joinpath("lib").joinpath("robokudo").joinpath("logging_levels.yaml")
    if not ll_path.exists():
        raise OSError(f"there is no logging_levels.yaml at '{ll_path}'")
    return ll_path
#
#
#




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
    rclpy.init(args=sys.argv)

    if not re.match("^[A-Za-z0-9_-]*$", args.ae):
        print(f"Invalid AE name supplied: {args.ae} contains chars other than alphanum, - and _.")
        sys.exit(1)

    node1 = rclpy.create_node(robokudo.defs.PACKAGE_NAME + args.nodesuffix, parameter_overrides=[
        Parameter("default_snapshot_stream",Parameter.Type.BOOL, True),
        Parameter("default_snapshot_period", Parameter.Type.DOUBLE, 2.0),
    ])

    logger = logging.getLogger(robokudo.defs.PACKAGE_NAME)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

    ll_path = get_logging_levels_path()
    configure_logging(logging_config_file_name=ll_path)

    executor = SingleThreadedExecutor()
    executor.add_node(node1)
    try :
        main(ae=args.ae, ros_pkg=args.ros_pkg, node=node1, include_gui=not args.headless, tickrate=args.tickrate)
        executor.spin()
    except KeyboardInterrupt :
        pass
    finally :
        node1.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()