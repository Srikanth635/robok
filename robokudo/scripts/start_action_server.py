import argparse
import logging

import rosnode
import rospy

import robokudo
from robokudo.utils.logging_configuration import configure_logging
from robokudo.utils.module_loader import ModuleLoader


def start_action_server(action_server_name: str, ros_pkg: str):
    module_loader = ModuleLoader()
    action_server = module_loader.load_action_server(ros_pkg_name=ros_pkg,
                                                     module_name=action_server_name)
    rospy.spin()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(prefix_chars='_')
    parser.add_argument('_server', dest='server', type=str, nargs='?', const=1,
                        default="dummy_server",
                        help='ROS action server to run')
    parser.add_argument('_ros_pkg', dest='ros_pkg', type=str, nargs='?', const=1,
                        default=robokudo.defs.PACKAGE_NAME,
                        help='ROS package containing the action server to run')
    args = parser.parse_args()

    rospy.init_node(args.server)
    configure_logging(logging_config_file_name="logging_levels.yaml")
    logger = logging.getLogger(args.server)
    logger.setLevel(logging.DEBUG)
    logger.info(f"initialized ros node with name '{robokudo.defs.PACKAGE_NAME}'")

    ros_nodes = rosnode.get_node_names()
    logger.info(f"visible ros nodes: {ros_nodes}")

    start_action_server(action_server_name=args.server, ros_pkg=args.ros_pkg)
