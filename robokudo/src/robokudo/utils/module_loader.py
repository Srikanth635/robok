import logging
import sys
from enum import Enum
from pathlib import Path
from typing import List

import robokudo.utils.file_loader


class RobokudoModuleType(Enum):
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

    def __init__(self):
        self.logger = logging.getLogger(self.__class__.__name__)

    def _get_ros_pkg_src_path(self, ros_pkg_name: str) -> Path:
        """
        Get the ros package src path given the name of the package.

        Parameters
        ----------
        ros_pkg_name : str
            name of a ros package

        Returns
        -------
        ros_pkg_path : Path
            path object with the ros package path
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

    def _get_module_dir_path(self, package_src_path: Path, module_type: RobokudoModuleType):
        """
        Get the path of a directory in a robokudo module of a given ros package.

        Parameters
        ----------
        package_src_path : Path
            path to the src of a robokudo ros package
        module_type: RobokudoModuleType
            type of the robokudo module to load

        Returns
        -------
        module_dir_path : Path
            path object with the directory path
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
        """
        Get the path of a robokudo module given the ros package src path.

        Parameters
        ----------
        package_src_path : Path
            path to the src of a robokudo ros package
        module_type: RobokudoModuleType
            type of the robokudo module to load
        module_name: str
            name of the module to load, e.g. the name of an analysis engine or annotator

        Returns
        -------
        module_path : Path
            path object with the module path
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
        """
        Load a robokudo module from given the ros package.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package
        module_type: RobokudoModuleType
            type of the robokudo module to load
        module_name: str
            name of the module to load, e.g. the name of an analysis engine or annotator

        Returns
        -------
        loaded_module
            object of the module to load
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
        """
        Load an Analysis Engine (AE) given the AE module name and the ros package name.

        The ros package has to be in located in the same workspace.
        The path to the AE within the package is meant to be:
        $package_path/src/robokudo_example_package/descriptors/analysis_engines/.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the AE is located
        module_name: str
            name of the module to load, e.g. the name of an analysis engine or annotator

        Returns
        -------
        ae_root
            root of the AE
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.AnalysisEngine

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_ae = loaded_module.AnalysisEngine()
        return loaded_ae

    def load_annotator(self, ros_pkg_name: str, module_name: str):
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Annotator

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_camera_config(self, ros_pkg_name: str, module_name: str):
        """
        Load a camera config module given the ros package and module name.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the camera config is located
        module_name: str
            name of the camera config module to load
            annotator

        Returns
        -------
        loaded_config
            loaded camera config class
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.CameraConfig

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_config = loaded_module.CameraConfig()
        return loaded_config

    def load_action_server(self, ros_pkg_name: str, module_name: str):
        """
        Load an action server module given the ros package name where the module is located the
        module name.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the action server is located
        module_name: str
            name of action server module to load

        Returns
        -------
        loaded_action_server
            loaded action server class
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.ActionServer

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_action_server = loaded_module.ActionServer()
        return loaded_action_server

    def load_io(self, ros_pkg_name: str, module_name: str):
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.IO

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_object_knowledge_base(self, ros_pkg_name: str, module_name: str):
        """
        Load an ObjectKnowledgeBase given the module name and the ros package name.

        The path to the AE within the package is meant to be:
        $package_path/src/PACKAGE_NAME/descriptors/object_knowledge/.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the semantic map is located
        module_name: str
            name of the module to load, e.g. the name of a object knowledge base

        Returns
        -------
        object_knowledge_base
            The object knowledge base
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.ObjectKnowledgeBase

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_object_knowledge_base = loaded_module.ObjectKnowledgeBase()
        return loaded_object_knowledge_base


    def load_semantic_map(self, ros_pkg_name: str, module_name: str):
        """
        Load an Analysis Engine (AE) given the AE module name and the ros package name.

        The path to the AE within the package is meant to be:
        $package_path/src/PACKAGE_NAME/descriptors/semantic_maps/.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the semantic map is located
        module_name: str
            name of the module to load, e.g. the name of a semantic map

        Returns
        -------
        ae_root
            root of the AE
        """
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.SemanticMap

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        loaded_sem_map = loaded_module.SemanticMap()
        return loaded_sem_map


    def load_tree_components(self, ros_pkg_name: str, module_name: str):
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.TreeComponents

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_types(self, ros_pkg_name: str, module_name: str):
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Types

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def load_utils(self, ros_pkg_name: str, module_name: str):
        module_name = f"{module_name}.py"
        module_type = RobokudoModuleType.Utils

        loaded_module = self._load_module(ros_pkg_name=ros_pkg_name, module_type=module_type,
                                          module_name=module_name)
        # todo: write loader for annotator
        return None

    def get_file_paths(self, ros_pkg_name: str, module_type: RobokudoModuleType,
                       dir_name: str, file_extension: str = None) -> List[Path]:
        """
        Get the path of a robokudo module given the ros package src path.

        Parameters
        ----------
        ros_pkg_name : str
            name of the ros package where the AE is located
        module_type: RobokudoModuleType
            type of the robokudo module to load
        dir_name: str
            name of the directory where the files are located relative to the module
        file_extension: str
            extension of files to load, e.g. '.txt', '.png', '.yaml' etc.

        Returns
        -------
        file_paths : List[Path]
            list of file path objects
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
