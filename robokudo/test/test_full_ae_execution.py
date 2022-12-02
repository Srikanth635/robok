import py_trees
import pytest
import rospy

import robokudo.cas
import robokudo.types.annotation
import robokudo.types.scene
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.pipeline import Pipeline
import robokudo.garden
import robokudo.descriptors.camera_configs.config_mongodb_playback
import robokudo.descriptors.camera_configs.config_filereader_playback
import robokudo.io.storage_reader_interface
import robokudo.io.file_reader_interface
import robokudo.defs


@pytest.fixture(scope=u'module')
def module_setup(request):
    pass


@pytest.fixture()
def function_setup(request, module_setup):
    """
    :rtype: WorldObject
    """
    pass


class TestFullAEExecution(object):
    def test_run_simple_ae_successfully(self, function_setup):
        rospy.init_node(robokudo.defs.TEST_ROS_NODE_NAME)

        cr_fr_camera_config = robokudo.descriptors.camera_configs.config_filereader_playback.CameraConfig()
        cr_fr_camera_config.loop = False
        cr_fr_camera_config.target_ros_package = 'robokudo_test_data'
        cr_fr_camera_config.target_dir = 'data'
        cr_fr_camera_config.kinect_height_fix_mode = True
        cr_fr_camera_config.color2depth_ratio = (0.5, 0.5)

        cr_fr_config = CollectionReaderAnnotator.Descriptor(
            camera_config=cr_fr_camera_config,
            camera_interface=robokudo.io.file_reader_interface.FileReaderInterface(cr_fr_camera_config))

        seq = robokudo.pipeline.Pipeline("StoragePipeline")
        seq.add_children(
            [
                robokudo.annotators.outputs.ClearAnnotatorOutputs(),
                CollectionReaderAnnotator(descriptor=cr_fr_config),
                ImagePreprocessorAnnotator("ImagePreprocessor"),
            ])

        ae_root = robokudo.garden.grow_tree(seq, include_gui=False, run_once=True)
        robokudo.utils.tree.setup_with_descendants_rk(ae_root)
        rate = rospy.Rate(5)  # in hz
        i = 0
        max_iterations = 200  # give up if tree is stuck
        while not rospy.is_shutdown() and i < max_iterations:
            ae_root.tick()
            i = i + 1
            print(f"Tick {i}")

            assert (isinstance(ae_root.root, py_trees.decorators.OneShot))

            one_shot = ae_root.root
            # Is execution done? OneShot should either be FAILURE or SUCCESS. Otherwise the tree has to be ticked longer
            if one_shot.status == py_trees.Status.FAILURE:
                assert (False)

            if one_shot.status.SUCCESS:
                return
            try:
                rate.sleep()
            except rospy.ROSTimeMovedBackwardsException:
                # This might happen when bag files are looped with sim time.
                pass

        assert (False)  # Fail gracefully if we have been kicked out of the while loop
