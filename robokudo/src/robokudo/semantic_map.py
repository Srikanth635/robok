"""
Semantic map management for RoboKudo.

This module provides classes for managing semantic maps in RoboKudo. A semantic map
represents the environment as a collection of named regions with spatial properties.
The module supports:

* Storage and retrieval of semantic map entries
* Visualization of regions using ROS markers
* Region definitions with position, orientation and size
"""

from dataclasses import dataclass

import rospy
import visualization_msgs.msg

from robokudo.defs import Region3DWithName


class BaseSemanticMap:
    """
    Base class for managing semantic maps.

    This class provides functionality to store and visualize semantic map entries.
    Each entry represents a named region in the environment with spatial properties.
    The map can be visualized using ROS visualization markers.

    :ivar entries: Dictionary mapping region names to SemanticMapEntry objects
    :type entries: dict
    :ivar vis_publisher: ROS publisher for visualization markers
    :type vis_publisher: rospy.Publisher
    """

    def __init__(self):
        """
        Initialize an empty semantic map with visualization support.
        """
        self.entries = dict()
        self.vis_publisher = rospy.Publisher('visualization_marker_array', visualization_msgs.msg.MarkerArray,
                                             queue_size=10)

    def add_entry(self, entry):
        """
        Add a single semantic map entry.

        :param entry: The semantic map entry to add
        :type entry: SemanticMapEntry
        :raises Exception: If the entry has no name attribute
        """
        if not hasattr(entry, "name"):
            raise Exception("Can't read name from SemanticMapEntry")

        self.entries[entry.name] = entry

    def add_entries(self, entries: list):
        """
        Add multiple semantic map entries.

        :param entries: List of semantic map entries to add
        :type entries: list[SemanticMapEntry]
        """
        for entry in entries:
            self.add_entry(entry)

    def publish_visualization_markers(self):
        """
        Publish visualization markers for all map entries.

        Creates and publishes ROS visualization markers for each semantic map entry.
        Each entry is visualized as a cube with a text label showing its name.
        """
        import visualization_msgs.msg
        vis_marker = visualization_msgs.msg.MarkerArray()

        entry = None  # type: SemanticMapEntry
        for name, entry in self.entries.items():
            marker = visualization_msgs.msg.Marker()

            marker.header.frame_id = entry.frame_id
            marker.header.stamp = rospy.Time.now()
            marker.id = 0
            marker.type = marker.CUBE
            marker.action = marker.ADD

            marker.pose.position.x = entry.position_x
            marker.pose.position.y = entry.position_y
            marker.pose.position.z = entry.position_z
            marker.pose.orientation.x = entry.orientation_x
            marker.pose.orientation.y = entry.orientation_y
            marker.pose.orientation.z = entry.orientation_z
            marker.pose.orientation.w = entry.orientation_w

            marker.color.r = 0.0
            marker.color.g = 0.0
            marker.color.b = 0.7
            marker.color.a = 0.5
            marker.scale.x = entry.x_size
            marker.scale.y = entry.y_size
            marker.scale.z = entry.z_size
            marker.ns = f"SemanticMap-{name}"
            vis_marker.markers.append(marker)

            text_marker = visualization_msgs.msg.Marker()
            text_marker.header = marker.header
            text_marker.id = 1
            text_marker.text = name
            text_marker.type = text_marker.TEXT_VIEW_FACING
            text_marker.color.a = 1
            text_marker.pose = marker.pose
            text_marker.scale.z = 0.08
            text_marker.ns = f"SemanticMap-{name}"
            vis_marker.markers.append(text_marker)

        self.vis_publisher.publish(vis_marker)


@dataclass
class SemanticMapEntry(Region3DWithName):
    """
    A single entry in a semantic map.

    This class extends Region3DWithName to add semantic information to regions.
    Each entry has a reference frame ID and a semantic type.

    :ivar frame_id: The reference frame this region is defined in
    :type frame_id: str
    :ivar type: The semantic type of this region (e.g. "CounterTop")
    :type type: str
    :ivar plane_equation: Optional plane equation coefficients
    :type plane_equation: list[float], optional
    """
    frame_id: str = ""
    type: str = ""
    plane_equation = None
