import robokudo.io.camera_interface
import robokudo.io.storage

import open3d as o3d

from robokudo.cas import CASViews


class FileReaderInterface(robokudo.io.camera_interface.CameraInterface):
    """
    CameraInterface that can read stored data from your local filesystem.
    Data must be read from a directory that shall have the following files:
      - color_x.jpg
      - depth_x.png
      - cam_info_x.json

    """

    def __init__(self, camera_config):
        super().__init__(camera_config)
        self.initialized = False

        camera_config.target_ros_package
        camera_config.target_dir

        self.initialized = True


    def has_new_data(self):
        if not self.initialized:
            return False

        # Check if we have to reinitialize the cursor after we hit the end of the recorded data
        if self.camera_config.loop and not self.reader.cursor_has_frames():
            self.reader.reset_cursor()

        return self.reader.cursor_has_frames()

    def set_data(self, cas: robokudo.cas.CAS):
        pass
