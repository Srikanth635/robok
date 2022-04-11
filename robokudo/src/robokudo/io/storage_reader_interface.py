import robokudo.io.camera_interface
import robokudo.io.storage


class StorageReaderInterface(robokudo.io.camera_interface.CameraInterface):
    def __init__(self):
        super().__init__()
        self.storage = robokudo.io.storage.Storage()
        self.reader = self.storage.Reader()


    def has_new_data(self):
        # TODO implement loop
        return self.reader.cursor_has_frames()

    def set_data(self, cas: robokudo.cas.CAS):
        # TODO implement looping functionality

        cas_frame = self.reader.get_next_frame()
        # Restore the views from the individual documents
        cas_frame['views'] = {}
        self.storage.store_views_from_mongo_in_cas(cas_frame)

        # Bring flat CAS representation into the proper CAS class
        for view_name, view_content in cas_frame['views'].items():
            cas.set(view_name, view_content)



        # self.lock.acquire()
        # cas.set(CASViews.COLOR_IMAGE, self.color)
        # cas.set(CASViews.DEPTH_IMAGE, self.depth)
        # cas.set(CASViews.CAM_INFO, self.cam_info)
        # cas.set(CASViews.CAM_INTRINSIC, self.cam_intrinsic)
        # cas.set(CASViews.COLOR2DEPTH_RATIO, self.color2depth_ratio)
        #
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