import re
import json

import cv2
import ament_index_python.packages
from typing import Optional

import robokudo.io.camera_interface
import robokudo.io.storage
import robokudo.utils.type_conversion
import robokudo.utils.o3d_helper
from pathlib import Path

from robokudo.cas import CASViews


class FileReaderInterface(robokudo.io.camera_interface.CameraInterface):
    """
    CameraInterface that can read stored data from your local filesystem.
    Data must be read from a directory that shall have the following files:
      - rk_TIMESTAMP_color_image.jpg
      - rk_TIMESTAMP_depth_image.png
      - rk_TIMESTAMP_cam_info.json
    Please note that rk_ is the default prefix, but could be changed.
    The data type (the part before the file extension) is derived from the CASViews.x that have been recorded.

    Data from the filesystem is read once during initialization.

    Please consider using the StorageReaderInterface, as we rather focus on developing that interface.
    This interface is mostly used for simple use cases in unit tests, small demos, etc.
    """

    class DictIteratorReader:
        def __init__(self, data=dict(), data_sequence=[]):
            self.index = None
            self.data = data
            self.data_sequence = data_sequence

            assert (len(data_sequence) == len(data))

            self.reset_cursor()

        def reset_cursor(self):
            if len(self.data_sequence) > 0:
                self.index = 0
            else:
                self.index = None

        def cursor_has_data(self):
            if self.index is None:
                return False

            return self.index < len(self.data_sequence)

        def get_next_data(self) -> Optional[dict]:
            if not self.cursor_has_data():
                return None

            data = self.data[self.data_sequence[self.index]]
            self.index += 1

            return data

    def __init__(self, camera_config):
        super().__init__(camera_config)
        self.initialized = False

        # Compute the targeted directory by considering the target_ros_package variable
        if camera_config.target_ros_package:
            #rospack = rospkg.RosPack()
            try:
                package_path = Path(ament_index_python.packages.get_package_share_directory(camera_config.target_ros_package))
            except ament_index_python.packages.PackageNotFoundError:
                raise Exception(
                    f"FileReaderInterface: ROS package with name '{camera_config.target_ros_package}' does not exist. "
                    f"Please adjust your camera config.")
            else:
                target_dir_path = package_path.joinpath(camera_config.target_dir)
                if not target_dir_path.exists() or not target_dir_path.is_dir():
                    raise Exception(f"{str(target_dir_path)} is not existing or not a directory.")

                self.target_dir = str(target_dir_path)
                self.target_dir_path = target_dir_path
        else:
            if not camera_config.target_dir:
                raise Exception(
                    f"FileReaderInterface: target_ros_package AND target_dir not properly set. Check CameraConfig")

            self.target_dir = camera_config.target_dir
            self.target_dir_path = Path(self.target_dir)

        if hasattr(camera_config, "filename_prefix"):
            self.filename_prefix = camera_config.filename_prefix
        else:
            self.filename_prefix = "rk_"  # make sure that this matches the FileReader filename_prefix

        self.loaded_paths = dict()
        self.loaded_data = dict()

        # Matching all files with the set prefix and the timestamp
        file_paths_found = [x for x in sorted(self.target_dir_path.glob(f"{self.filename_prefix}*"))]

        # Insert files into self.loaded_data and self.loaded_paths, hashed by the timestamp in the filename
        file_path: Path
        for file_path in file_paths_found:
            # Lookup the timestamp from the filename. Match also by the prefix, but ignore it by having a capture
            # group for the actual timestamp with '()'
            # Additionally, capture the 'type' of the data (e.g. color, depth, cam_info, etc.)
            regexp_result = re.search(rf"{self.filename_prefix}([0-9\.]+)_(.*)\.", file_path.name)
            if not regexp_result:
                continue
            matched_timestamp = regexp_result.groups()[0]
            matched_data_type = regexp_result.groups()[1]
            if matched_timestamp not in self.loaded_paths:
                self.loaded_paths[matched_timestamp] = dict()
                self.loaded_data[matched_timestamp] = dict()

            self.loaded_paths[matched_timestamp][matched_data_type] = file_path

            # Load the actual content
            # data is named by the CASViews during recording time. So mathc against these
            if matched_data_type == CASViews.COLOR_IMAGE:
                data = cv2.imread(str(file_path))
                if data is None:
                    raise Exception(f"OpenCV couldn't read {str(file_path)}")
                self.loaded_data[matched_timestamp][matched_data_type] =  data
            elif matched_data_type == CASViews.DEPTH_IMAGE:
                data = cv2.imread(str(file_path), cv2.IMREAD_ANYDEPTH)
                if data is None:
                    raise Exception(f"OpenCV couldn't read {str(file_path)}")
                self.loaded_data[matched_timestamp][matched_data_type] = data
            elif matched_data_type == CASViews.CAM_INFO:
                with open(str(file_path)) as fp:
                    cam_info_json = json.load(fp)
                    self.loaded_data[matched_timestamp][matched_data_type] = \
                        robokudo.utils.type_conversion.ros_cam_info_from_dict(cam_info_json)

        # Initialize the main datastructure that we use to access the data
        # iteratively and to be able to peek into it for checking if data is available
        self.data_reader = FileReaderInterface.DictIteratorReader(data=self.loaded_data,
                                                                  data_sequence=list(iter(self.loaded_data)))

        self.initialized = True

    def has_new_data(self):
        if not self.initialized:
            return False

        # Check if we have to reinitialize the cursor after we hit the end of the recorded data
        if self.camera_config.loop and not self.data_reader.cursor_has_data():
            self.data_reader.reset_cursor()

        return self.data_reader.cursor_has_data()


class RGBDFileReaderInterface(FileReaderInterface):
    def set_data(self, cas: robokudo.cas.CAS):
        data = self.data_reader.get_next_data()

        cas.set(CASViews.COLOR_IMAGE, data[CASViews.COLOR_IMAGE])
        cas.set(CASViews.DEPTH_IMAGE, data[CASViews.DEPTH_IMAGE])

        cam_info = data[CASViews.CAM_INFO]
        if self.camera_config.kinect_height_fix_mode:
            cam_info.height = 960  # Kinect hack ...
        cas.set(CASViews.CAM_INFO, cam_info)

        cas.set(CASViews.CAM_INTRINSIC,
                robokudo.utils.o3d_helper.o3d_cam_intrinsics_from_ros_cam_info(data[CASViews.CAM_INFO]))
        cas.set(CASViews.COLOR2DEPTH_RATIO, self.camera_config.color2depth_ratio)
