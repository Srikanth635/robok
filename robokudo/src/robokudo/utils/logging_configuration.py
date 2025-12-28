"""Logging configuration utilities for Robokudo.

This module provides functionality for configuring Python logging in a ROS environment.
It handles:

* Logger configuration from YAML files
* ROS-Python logging integration
* Custom log formatting
* Per-module log level control

.. note::
   ROS normally disables Python's default logging system. This module provides
   a workaround to enable proper Python logging alongside ROS logging.
"""

import logging
import sys

import yaml


def configure_logging(logging_config_file_name: str):
    """Configure Python logging system with ROS integration.

    Sets up Python logging with:
    
    * Console output to stdout
    * Custom formatter for detailed log messages
    * Per-module log levels from YAML config
    * ROS logging integration

    The YAML config file should map logger names to logging levels:

    .. code-block:: yaml

        logger_name1: INFO
        logger_name2: DEBUG
        ...

    :param logging_config_file_name: Path to YAML config file
    :type logging_config_file_name: str
    :raises FileNotFoundError: If config file not found
    :raises yaml.YAMLError: If config file has invalid format

    .. note::
       This is needed because ROS disables standard Python logging.
       See: https://github.com/ros/ros_comm/issues/1384
    """
    console = logging.StreamHandler(stream=sys.stdout)
    formatter = logging.Formatter(
        '%(name)-28s %(levelname)-8s %(asctime)-28s %(filename)-36s in %(lineno)-8s %('
        'funcName)-42s %(message)s')
    console.setFormatter(formatter)
    logging.getLogger().addHandler(console)
    with open(logging_config_file_name, 'r') as yaml_file:
        logging_config = yaml.safe_load(yaml_file)
        for logger_name, level in logging_config.items():
            logging.getLogger(logger_name).setLevel(level)
