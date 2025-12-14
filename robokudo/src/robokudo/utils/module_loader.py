import importlib
import logging
import sys
from enum import Enum
from typing import List


class RobokudoModuleType(Enum):
    """
    Instead of storing Path objects, each enum stores the package subfolders
    for standard Python imports. E.g. 'AnalysisEngine' is in:
      robokudo.descriptors.analysis_engines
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

    def __init__(self):
        self.logger = logging.getLogger(self.__class__.__name__)

    def _load_module(self, ros_pkg_name: str, module_type: RobokudoModuleType, module_name: str):
        """
        Dynamically import a submodule of the 'robokudo' package (or another package).
        E.g., 'robokudo.descriptors.analysis_engines.demo'
        """
        # Remove any trailing '.py' from the user's input, if present
        module_name = module_name.replace('.py', '')

        # Combine [ros_pkg_name, *subfolders, module_name] into a single dotted path
        subfolders = module_type.value
        import_path = ".".join([ros_pkg_name, *subfolders, module_name])

        self.logger.debug(f"Loading module: {import_path}")
        loaded_module = importlib.import_module(import_path)
        return loaded_module

    def load_ae(self, ros_pkg_name: str, module_name: str):
        """
        Load an Analysis Engine (AE). Expects a class `AnalysisEngine` in the loaded module.
        """
        module_type = RobokudoModuleType.AnalysisEngine
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)

        # e.g. the module should define: class AnalysisEngine: ...
        loaded_ae = loaded_module.AnalysisEngine()
        return loaded_ae

    def load_annotator(self, ros_pkg_name: str, module_name: str):
        """
        Load an annotator module. You can adjust the returned object as needed.
        """
        module_type = RobokudoModuleType.Annotator
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        # Example: If the module defines class Annotator:
        # return loaded_module.Annotator()
        return loaded_module  # Or return an instance

    def load_camera_config(self, ros_pkg_name: str, module_name: str):
        """
        Load a camera config module. Expects class `CameraConfig`.
        """
        module_type = RobokudoModuleType.CameraConfig
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.CameraConfig()

    def load_action_server(self, ros_pkg_name: str, module_name: str):
        """
        Load an action server module. Expects class `ActionServer`.
        """
        module_type = RobokudoModuleType.ActionServer
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.ActionServer()

    def load_io(self, ros_pkg_name: str, module_name: str):
        """
        Load an I/O module. Customize this if there's a specific class to instantiate.
        """
        module_type = RobokudoModuleType.IO
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        # return loaded_module.YourIoClass()
        return loaded_module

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
        Load a semantic map module. Expects class `SemanticMap`.
        """
        module_type = RobokudoModuleType.SemanticMap
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module.SemanticMap()

    def load_tree_components(self, ros_pkg_name: str, module_name: str):
        """
        Load tree components. If there's a main class, instantiate it here.
        """
        module_type = RobokudoModuleType.TreeComponents
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def load_types(self, ros_pkg_name: str, module_name: str):
        """
        Load a 'types' module, or a class if needed.
        """
        module_type = RobokudoModuleType.Types
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def load_utils(self, ros_pkg_name: str, module_name: str):
        """
        Load a 'utils' module, or a class if needed.
        """
        module_type = RobokudoModuleType.Utils
        loaded_module = self._load_module(ros_pkg_name, module_type, module_name)
        return loaded_module

    def get_file_paths(self, ros_pkg_name: str, module_type: RobokudoModuleType,
                       dir_name: str, file_extension: str = None) -> List[str]:
        """
        If you previously used this to read data files from the 'source' folder, you can
        either remove it or refactor to read from:
          1) get_package_share_directory('robokudo'), or
          2) standard Python package resources.

        If you truly need to load data from the installed package, see:
          - `ament_index_python` (to find share dir)
          - or `importlib.resources`

        For now, you might remove this method or keep it if you adapt the logic.
        """
        self.logger.warning("`get_file_paths()` no longer scans source directories. "
                            "Please store data files in share/robokudo and retrieve them via "
                            "`ament_index_python.packages.get_package_share_directory` or "
                            "`importlib.resources`.")
        return []
