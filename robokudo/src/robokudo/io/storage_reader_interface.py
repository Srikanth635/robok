import robokudo.io.camera_interface
import robokudo.io.storage

import open3d as o3d

from robokudo.cas import CASViews


class StorageReaderInterface(robokudo.io.camera_interface.CameraInterface):
    def __init__(self, camera_config):
        super().__init__(camera_config)
        self.storage = robokudo.io.storage.Storage()
        self.reader = self.storage.Reader()

    def has_new_data(self):
        # Check if we have to reinitialize the cursor after we hit the end of the recorded data
        if self.camera_config.loop and not self.reader.cursor_has_frames():
            self.reader.reset_cursor()

        return self.reader.cursor_has_frames()

    def set_data(self, cas: robokudo.cas.CAS):

        cas_frame = self.reader.get_next_frame()
        # Restore the views from the individual documents
        cas_frame['views'] = {}
        self.storage.store_views_from_mongo_in_cas(cas_frame)

        # Bring flat CAS representation into the proper CAS class
        for view_name, view_content in cas_frame['views'].items():
            cas.set(view_name, view_content)

        # Compute the cam intrinsic from the cam info.
        # this is harder to serialize and put transparently into mongo as of today, so we'll do it here
        # Construct o3d camera intrinsics from cam info in CAS

        # TODO this can be unified with the cam intrinsic creation in the cam interface. Check
        #  ROSCamInterface.set_o3d_cam_intrinsics_from_ros_cam_info
        if "cam_info" in cas_frame['views']:
            cam_intrinsic = o3d.camera.PinholeCameraIntrinsic()
            cam_info = cas_frame['views']["cam_info"]
            width = cam_info.width
            height = 960  # we assume that the kinect right now only outputs 1280x... images with the 4:3 crop
            fx = cam_info.K[0]
            cx = cam_info.K[2]
            fy = cam_info.K[4]
            cy = cam_info.K[5]
            cam_intrinsic.set_intrinsics(width, height, fx, fy, cx, cy)
            cas.set(CASViews.CAM_INTRINSIC, cam_intrinsic)

        # self.lock.acquire()
        # cas.set(CASViews.COLOR_IMAGE, self.color)
        # cas.set(CASViews.DEPTH_IMAGE, self.depth)
        # cas.set(CASViews.CAM_INFO, self.cam_info)
        # cas.set(CASViews.CAM_INTRINSIC, self.cam_intrinsic)
        # cas.set(CASViews.COLOR2DEPTH_RATIO, self.color2depth_ratio)
        #
        # TODO this can be unified with the cam intrinsic creation in the cam interface
        # if self.lookup_viewpoint:
        #     st = robokudo.types.tf.StampedTransform()
        #     st.rotation = self.cam_quaternion
        #     st.translation = self.cam_translation
        #     st.frame = self.tf_from
        #     st.child_frame = self.tf_to
        #     st.timestamp = self.timestamp
        #     cas.set(CASViews.VIEWPOINT_CAM_TO_WORLD, st)
        #
        # self._has_new_data = False
        # self.lock.release()

        # color_image =
        # cursor = db.cas.find()
        # cursor.next()
        # cursor.alive
        # if not self.has_new_data():
        #     return

    # self._has_new_data = True
