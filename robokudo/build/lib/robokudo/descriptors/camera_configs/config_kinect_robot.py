from dataclasses import dataclass


@dataclass
class CameraConfig:
    # camera
    interface_type = "Kinect"
    depthOffset = 0
    filterBlurredImages = True
    # If the resolution of the depth image differs from the color image, we need to define the factor for (x, y).
    # Example: (0.5,0.5) for a 640x480 depth image compared to a 1280x960 rgb image Otherwise, just put (1,1) here
    color2depth_ratio = (0.5, 0.5)
    hi_res_mode = True # Setting this to true will apply some workarounds to match the depth data to RGB on the Kinect

    # camera topics
    # topic_depth = "/kinect_head/depth_registered/image_raw"
    topic_depth = "/kinect_head/depth_registered/image_raw/compressedDepth"
    topic_color = "/kinect_head/rgb/image_color/compressed"
    topic_cam_info = "/kinect_head/rgb/camera_info"
    # depth_hints = "raw"
    depth_hints = "compressedDepth"
    color_hints = "compressed"

    # tf
    tf_from = "/head_mount_kinect_rgb_optical_frame"
    tf_to = "/map"
    lookup_viewpoint = True
    only_stable_viewpoints = True
    max_viewpoint_distance = 0.01
    max_viewpoint_rotation = 1.0
    semantic_map = "semantic_map_iai_kitchen.yaml"
