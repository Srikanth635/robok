import copy
import json
from timeit import default_timer

import cv2
import py_trees
import robokudo.io.storage
import robokudo.utils.type_conversion
from robokudo.cas import CASViews
from pathlib import Path


class FileWriter(robokudo.annotators.core.BaseAnnotator):
    """
    This module provides methods to store sensor data into the local filesystem.
    This way you can work on recorded data without having to use bag files.
    It is intended to be used with robokudo.io.file_reader_interface
    """

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.target_dir = "/tmp/"
                self.filename_prefix = "rk_"  # make sure that this matches the FileReader filename_prefix

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="FileWriter", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super(FileWriter, self).__init__(name, descriptor)
        self.initialized = False

        self.rk_logger.debug("%s.__init__()" % self.__class__.__name__)
        self.rk_logger.debug(f"Writing files to {self.descriptor.parameters.target_dir}")
        self.target_dir_path = Path(self.descriptor.parameters.target_dir)

        if self.target_dir_path.exists() and self.target_dir_path.is_dir():
            self.initialized = True
        else:
            self.rk_logger.error(f"{self.descriptor.parameters.target_dir} is not existing or not a directory")

    def update(self):
        start_timer = default_timer()

        if not self.initialized:
            print(f'FileWriter has not been properly instantiated. Check error log for __init__ errors.')
            return py_trees.Status.FAILURE

        timestamp = self.get_cas().timestamp
        color = self.get_cas().get(CASViews.COLOR_IMAGE)
        depth = self.get_cas().get(CASViews.DEPTH_IMAGE)
        cam_info = self.get_cas().get(CASViews.CAM_INFO)

        fn_prefix = self.descriptor.parameters.filename_prefix

        cv2.imwrite(str(self.target_dir_path.joinpath(f"{fn_prefix}{str(timestamp)}_color.jpg")), color)
        cv2.imwrite(str(self.target_dir_path.joinpath(f"{fn_prefix}{str(timestamp)}_depth.png")), depth)

        cam_info_dict = robokudo.utils.type_conversion.ros_cam_info_to_dict(cam_info)
        with open(str(self.target_dir_path.joinpath(f"{fn_prefix}{str(timestamp)}_cam_info.json")), "w") as fp:
            json.dump(cam_info_dict, fp)

        end_timer = default_timer()
        self.feedback_message = f'Processing took {(end_timer - start_timer):.4f}s'
        return py_trees.Status.SUCCESS
