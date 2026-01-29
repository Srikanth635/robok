"""Dynamic module loading utilities for Robokudo.

This module provides functionality for dynamically loading Robokudo modules and components.
It supports loading:

* Analysis engines
* Annotators
* Camera configurations
* Action servers
* IO modules
* Semantic maps
* Object knowledge bases
* Tree components
* Types and utilities

The module handles:

* ROS package path resolution
* Module type management
* Dynamic module importing
* File path resolution
"""
import importlib
import logging
import sys
import warnings
from enum import Enum
from typing import List


class RobokudoModuleType(Enum):
    """Enumeration of Robokudo module types.

    Defines the standard module types and their paths within a ROS package.

    :cvar ActionServer: Action server modules
    :cvar Annotator: Annotator modules
    :cvar AnalysisEngine: Analysis engine descriptors
    :cvar CameraConfig: Camera configuration descriptors
    :cvar IO: Input/output modules
    :cvar SemanticMap: Semantic map descriptors
    :cvar ObjectKnowledgeBase: Object knowledge base descriptors
    :cvar TreeComponents: Behavior tree components
    :cvar Types: Type definitions
    :cvar Utils: Utility modules
    :cvar Data: Data files
    """
    ActionServer = ["action_servers"]
    Annotator = ["annotators"]
    AnalysisEngine = ["descriptors", "analysis_engines"]
    CameraConfig = ["descriptors", "camera_configs"]
    IO = ["io"]
    SemanticMap = ["descriptors", "semantic_maps"]
    ObjectKnowledgeBase = ["descriptors", "object_knowledge"]
    TreeComponents = ["tree_components"]
    Types = ["types"]
    Utils = ["utils"]
    Data = ["data"]  # If you have Python modules in `robokudo.data`


class ModuleLoader:
    """Dynamic module loader for Robokudo components.

    Handles loading of various Robokudo module types from ROS packages.
    Provides path resolution and module importing functionality.
    """

    def __init__(self):
        """Initialize module loader with logger."""
        self.logger = logging.getLogger(self.__class__.__name__)

    def _load_module(self, ros_pkg_name: str, module_type: RobokudoModuleType, module_name: str):
        """
        Dynamically import a submodule of the 'robokudo' package (or another package).
        E.g., 'robokudo.descriptors.analysis_engines.demo'

        :param ros_pkg_name: Name of ROS package
        :type ros_pkg_name: str
        :param module_type: Type of module to load
        :type module_type: RobokudoModuleType
        :param module_name: Name of module to load
        :type module_name: str
        :return: Loaded module object
        :rtype: module
        """
        # Remove any trailing '.py' from the user's input, if present
        module_name = module_name.replace('.py', '')

        # Combine [ros_pkg_name, *subfolders, module_name] into a single dotted path
        subfolders = module_type.value
        import_path = ".".join([ros_pkg_name, *subfolders, module_name])

        self.logger.debug(f"Loading module: {import_path}")

        if import_path in sys.modules:
            self.logger.debug(f"Reloading module: {import_path}")
            loaded_module = importlib.reload(sys.modules[import_path])
        else:
            loaded_module = importlib.import_module(import_path)
        return loaded_module

    def load_ae(self, ros_pkg_name: str, module_name: str):
        """Load an Analysis Engine (AE). Expects a class `AnalysisEngine` in the loaded module.

        The ROS package must be in the same workspace with path structure:
        ``$package_path/src/robokudo_example_package/descriptors/analysis_engines/``

        :param ros_pkg_name: Name of ROS package containing AE
        :type ros_pkg_name: str
        :param module_name: Name of analysis engine module
        :type module_name: str
        :return: Root of loaded analysis engine
        :rtype: AnalysisEngine
        """
        module_type = RobokudoModuleType.AnalysisEngine
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)

        # e.g. the module should define: class AnalysisEngine: ...
        loaded_ae = loaded_module.AnalysisEngine()
        return loaded_ae

    def load_annotator(self, ros_pkg_name: str, module_name: str):
        """Load an annotator module. You can adjust the returned object as needed.

        :param ros_pkg_name: Name of ROS package containing annotator
        :type ros_pkg_name: str
        :param module_name: Name of annotator module
        :type module_name: str
        :return: None (TODO: implement annotator loading)
        :rtype: None
        """
        module_type = RobokudoModuleType.Annotator
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        # Example: If the module defines class Annotator:
        # return loaded_module.Annotator()
        return loaded_module  # Or return an instance

    def load_camera_config(self, ros_pkg_name: str, module_name: str):
        """Load a camera config module. Expects class `CameraConfig`.

        :param ros_pkg_name: Name of ROS package containing config
        :type ros_pkg_name: str
        :param module_name: Name of camera config module
        :type module_name: str
        :return: Loaded camera configuration
        :rtype: CameraConfig
        """
        module_type = RobokudoModuleType.CameraConfig
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.CameraConfig()

    def load_action_server(self, ros_pkg_name: str, module_name: str):
        """Load an action server module. Expects class `ActionServer`.

        :param ros_pkg_name: Name of ROS package containing action server
        :type ros_pkg_name: str
        :param module_name: Name of action server module
        :type module_name: str
        :return: Loaded action server
        :rtype: ActionServer
        """
        module_type = RobokudoModuleType.ActionServer
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.ActionServer()

    def load_io(self, ros_pkg_name: str, module_name: str):
        """Load an I/O module. Customize this if there's a specific class to instantiate.

        :param ros_pkg_name: Name of ROS package containing IO module
        :type ros_pkg_name: str
        :param module_name: Name of IO module
        :type module_name: str
        :return: Loaded IO module
        :rtype: IOModule
        """
        module_type = RobokudoModuleType.IO
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        # return loaded_module.YourIoClass()
        return loaded_module

    def load_object_knowledge_base(self, ros_pkg_name: str, module_name: str):
        """Load an ObjectKnowledgeBase given the module name and the ros package name.

        The path to the AE within the package is meant to be:
        $package_path/src/PACKAGE_NAME/descriptors/object_knowledge/.

        :param ros_pkg_name: Name of ROS package containing knowledge base
        :type ros_pkg_name: str
        :param module_name: Name of knowledge base module
        :type module_name: str
        :return: Loaded object knowledge base
        :rtype: BaseObjectKnowledgeBase
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.ObjectKnowledgeBase

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_object_knowledge_base = loaded_module.ObjectKnowledgeBase()
        return loaded_object_knowledge_base

    def load_semantic_map(self, ros_pkg_name: str, module_name: str):
        """Load a semantic map module. Expects class `SemanticMap`.

        :param ros_pkg_name: Name of ROS package containing semantic map
        :type ros_pkg_name: str
        :param module_name: Name of semantic map module
        :type module_name: str
        :return: Loaded semantic map
        :rtype: SemanticMap
        """
        module_type = RobokudoModuleType.SemanticMap
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.SemanticMap()

    def load_tree_components(self, ros_pkg_name: str, module_name: str):
        """Load tree components. If there's a main class, instantiate it here.

        :param ros_pkg_name: Name of ROS package containing components
        :type ros_pkg_name: str
        :param module_name: Name of tree components module
        :type module_name: str
        :return: Loaded tree components module
        :rtype: module
        """
        module_type = RobokudoModuleType.TreeComponents
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def load_types(self, ros_pkg_name: str, module_name: str):
        """Load a 'types' module, or a class if needed.

        :param ros_pkg_name: Name of ROS package containing types
        :type ros_pkg_name: str
        :param module_name: Name of types module
        :type module_name: str
        :return: Loaded types module
        :rtype: module
        """
        module_type = RobokudoModuleType.Types
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def load_utils(self, ros_pkg_name: str, module_name: str):
        """Load a 'utils' module, or a class if needed.

        :param ros_pkg_name: Name of ROS package containing utilities
        :type ros_pkg_name: str
        :param module_name: Name of utility module
        :type module_name: str
        :return: Loaded utility module
        :rtype: module
        """
        module_type = RobokudoModuleType.Utils
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def get_file_paths(self, ros_pkg_name: str, module_type: RobokudoModuleType,
                       dir_name: str, file_extension: str = None) -> List[str]: # pragma: no cover
        """Get paths to files in module directory.

        If you previously used this to read data files from the 'source' folder, you can
        either remove it or refactor to read from:
          1) get_package_share_directory('robokudo'), or
          2) standard Python package resources.

        If you truly need to load data from the installed package, see:
          - `ament_index_python` (to find share dir)
          - or `importlib.resources`

        For now, you might remove this method or keep it if you adapt the logic.

        :param ros_pkg_name: Name of ROS package
        :type ros_pkg_name: str
        :param module_type: Type of module to search
        :type module_type: RobokudoModuleType
        :param dir_name: Name of directory to search
        :type dir_name: str
        :param file_extension: Optional file extension filter
        :type file_extension: str, optional
        :return: List of paths to matching files
        :rtype: List[Path]
        """
        warnings.warn("`get_file_paths()` no longer scans source directories. "
                            "Please store data files in share/robokudo and retrieve them via "
                            "`ament_index_python.packages.get_package_share_directory` or "
                            "`importlib.resources`.")
        return []
