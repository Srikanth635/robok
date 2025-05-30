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

import logging
import sys
from enum import Enum
from pathlib import Path
from typing import List

import robokudo.utils.file_loader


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
    ActionServer = Path("action_servers")
    Annotator = Path("annotators")
    AnalysisEngine = Path("descriptors").joinpath("analysis_engines")
    CameraConfig = Path("descriptors").joinpath("camera_configs")
    IO = Path("io")
    SemanticMap = Path("descriptors").joinpath("semantic_maps")
    ObjectKnowledgeBase = Path("descriptors").joinpath("object_knowledge")
    TreeComponents = Path("tree_components")
    Types = Path("types")
    Utils = Path("utils")
    Data = Path("data")


class ModuleLoader:
    """Dynamic module loader for Robokudo components.

    Handles loading of various Robokudo module types from ROS packages.
    Provides path resolution and module importing functionality.
    """

    def __init__(self):
        """Initialize module loader with logger."""
        self.logger = logging.getLogger(self.__class__.__name__)

    def _get_ros_pkg_src_path(self, ros_pkg_name: str) -> Path:
        """Get source path of ROS package.

        :param ros_pkg_name: Name of ROS package
        :type ros_pkg_name: str
        :return: Path to package source directory
        :rtype: Path
        :raises OSError: If source directory doesn't exist
        """
        file_loader = robokudo.utils.file_loader.FileLoader()
        package_path = file_loader.get_ros_pkg_path(ros_pkg_name=ros_pkg_name)

        self.logger.debug(f"found ros package path: {package_path}")
        src_path = package_path.joinpath("src").joinpath(ros_pkg_name)
        if not src_path.exists():
            raise OSError(
                f"there is no source directory in the robokudo package '{package_path}', "
                f"expected: {src_path}")

        return src_path

    def _get_module_dir_path(self, package_src_path: Path, module_type: RobokudoModuleType) -> Path:
        """Get directory path for module type.

        :param package_src_path: Path to package source
        :type package_src_path: Path
        :param module_type: Type of module to locate
        :type module_type: RobokudoModuleType
        :return: Path to module directory
        :rtype: Path
        :raises SystemExit: If module directory doesn't exist
        """
        module_dir_path = package_src_path.joinpath(module_type.value)

        if not module_dir_path.exists():
            self.logger.error(
                f"The path for module directory of type '{module_type.name}' does not exist in the "
                f"robokudo package source directory, expected: {module_dir_path}")
            sys.exit(1)
        return module_dir_path

    def _get_module_path(self, package_src_path: Path, module_type: RobokudoModuleType,
                         module_name: str) -> Path:
        """Get full path to specific module.

        :param package_src_path: Path to package source
        :type package_src_path: Path
        :param module_type: Type of module to locate
        :type module_type: RobokudoModuleType
        :param module_name: Name of module to find
        :type module_name: str
        :return: Path to specific module
        :rtype: Path
        :raises SystemExit: If module doesn't exist
        """
        module_dir_path = self._get_module_dir_path(package_src_path=package_src_path,
                                                    module_type=module_type)

        module_path = module_dir_path.joinpath(module_name)
        if not module_path.exists():
            self.logger.error(
                f"there is no module called '{module_name}' in the robokudo module directory "
                f"'{module_dir_path}', expected: {module_path}")
            sys.exit(1)

        self.logger.debug(
            f"found path to module called '{module_name}' of type '{module_type}': {module_path}")
        return module_path

    def _load_module(self, ros_pkg_name: str, module_type: RobokudoModuleType, module_name: str):
        """Load module from ROS package.

        :param ros_pkg_name: Name of ROS package
        :type ros_pkg_name: str
        :param module_type: Type of module to load
        :type module_type: RobokudoModuleType
        :param module_name: Name of module to load
        :type module_name: str
        :return: Loaded module object
        :rtype: module
        """
        package_src_path = self._get_ros_pkg_src_path(ros_pkg_name=ros_pkg_name)
        module_path = self._get_module_path(package_src_path=package_src_path,
                                            module_type=module_type,
                                            module_name=module_name)
        self.logger.debug(
            f"loading module '{module_name}' of type '{module_type}' from package "
            f"'{ros_pkg_name}'...")

        from importlib.util import spec_from_loader, module_from_spec
        from importlib.machinery import SourceFileLoader

        loaded_file_name = f"robokudo.Loaded{module_type}.{module_name}"
        spec = spec_from_loader(name=loaded_file_name,
                                loader=SourceFileLoader(fullname=loaded_file_name,
                                                        path=str(module_path)))
        loaded_module = module_from_spec(spec)
        spec.loader.exec_module(loaded_module)
        self.logger.debug(
            f"loaded module '{module_name}' of type '{module_type}' from package '{ros_pkg_name}'")
        return loaded_module

    def load_ae(self, ros_pkg_name: str, module_name: str):
        """Load analysis engine from ROS package.

        The ROS package must be in the same workspace with path structure:
        ``$package_path/src/robokudo_example_package/descriptors/analysis_engines/``

        :param ros_pkg_name: Name of ROS package containing AE
        :type ros_pkg_name: str
        :param module_name: Name of analysis engine module
        :type module_name: str
        :return: Root of loaded analysis engine
        :rtype: AnalysisEngine
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.AnalysisEngine

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_ae = loaded_module.AnalysisEngine()
        return loaded_ae

    def load_annotator(self, ros_pkg_name: str, module_name: str):
        """Load annotator from ROS package.

        :param ros_pkg_name: Name of ROS package containing annotator
        :type ros_pkg_name: str
        :param module_name: Name of annotator module
        :type module_name: str
        :return: None (TODO: implement annotator loading)
        :rtype: None
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Annotator

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_camera_config(self, ros_pkg_name: str, module_name: str):
        """Load camera configuration from ROS package.

        :param ros_pkg_name: Name of ROS package containing config
        :type ros_pkg_name: str
        :param module_name: Name of camera config module
        :type module_name: str
        :return: Loaded camera configuration
        :rtype: CameraConfig
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.CameraConfig

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_config = loaded_module.CameraConfig()
        return loaded_config

    def load_action_server(self, ros_pkg_name: str, module_name: str):
        """Load action server from ROS package.

        :param ros_pkg_name: Name of ROS package containing action server
        :type ros_pkg_name: str
        :param module_name: Name of action server module
        :type module_name: str
        :return: Loaded action server
        :rtype: ActionServer
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.ActionServer

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_action_server = loaded_module.ActionServer()
        return loaded_action_server

    def load_io(self, ros_pkg_name: str, module_name: str):
        """Load IO module from ROS package.

        :param ros_pkg_name: Name of ROS package containing IO module
        :type ros_pkg_name: str
        :param module_name: Name of IO module
        :type module_name: str
        :return: Loaded IO module
        :rtype: IOModule
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.IO

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_object_knowledge_base(self, ros_pkg_name: str, module_name: str):
        """Load object knowledge base from ROS package.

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
        """Load semantic map from ROS package.

        :param ros_pkg_name: Name of ROS package containing semantic map
        :type ros_pkg_name: str
        :param module_name: Name of semantic map module
        :type module_name: str
        :return: Loaded semantic map
        :rtype: SemanticMap
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.SemanticMap

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_sem_map = loaded_module.SemanticMap()
        return loaded_sem_map

    def load_tree_components(self, ros_pkg_name: str, module_name: str):
        """Load tree components from ROS package.

        :param ros_pkg_name: Name of ROS package containing components
        :type ros_pkg_name: str
        :param module_name: Name of tree components module
        :type module_name: str
        :return: Loaded tree components module
        :rtype: module
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.TreeComponents

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_types(self, ros_pkg_name: str, module_name: str):
        """Load type definitions from ROS package.

        :param ros_pkg_name: Name of ROS package containing types
        :type ros_pkg_name: str
        :param module_name: Name of types module
        :type module_name: str
        :return: Loaded types module
        :rtype: module
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Types

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_utils(self, ros_pkg_name: str, module_name: str):
        """Load utility module from ROS package.

        :param ros_pkg_name: Name of ROS package containing utilities
        :type ros_pkg_name: str
        :param module_name: Name of utility module
        :type module_name: str
        :return: Loaded utility module
        :rtype: module
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Utils

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def get_file_paths(self, ros_pkg_name: str, module_type: RobokudoModuleType,
                       dir_name: str, file_extension: str = None) -> List[Path]:
        """Get paths to files in module directory.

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
        package_src_path = self._get_ros_pkg_src_path(ros_pkg_name=ros_pkg_name)
        module_dir_path = self._get_module_dir_path(package_src_path=package_src_path,
                                                    module_type=module_type)

        dir_path = module_dir_path.joinpath(dir_name)
        if not dir_path.exists():
            self.logger.error(
                f"there is no directory called '{dir_name}' in the robokudo module directory "
                f"'{module_dir_path}', expected: {dir_path}")
            sys.exit(1)

        self.logger.debug(
            f"found path to directory called '{dir_name}' of type '{module_type}': {dir_path}")

        if file_extension is not None:
            file_paths = [file for file in dir_path.glob(f'*{file_extension}')]
        else:
            file_paths = [file for file in dir_path.iterdir() if file.is_file()]

        self.logger.debug(
            f"found {file_extension} files in directory '{dir_path}': {file_paths}")
        return file_paths
