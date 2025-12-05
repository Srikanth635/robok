from dataclasses import dataclass

#import rospy
import rclpy
import visualization_msgs.msg
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray, Marker


class BaseSemanticMap:
    def __init__(self):
        self.entries = dict()
        self.node = Node('base_semantic_map')
        self.vis_publisher = self.node.create_publisher(MarkerArray, 'visualization_marker_array', 10)

    def add_entry(self, entry):
        if not hasattr(entry, "name"):
            raise Exception("Can't read name from SemanticMapEntry")

        self.entries[entry.name] = entry

    def add_entries(self, entries: list):
        for entry in entries:
            self.add_entry(entry)

    def publish_visualization_markers(self):
        import visualization_msgs.msg
        vis_marker = visualization_msgs.msg.MarkerArray()

        entry = None  # type: SemanticMapEntry
        for name, entry in self.entries.items():
            marker = visualization_msgs.msg.Marker()

            marker.header.frame_id = entry.frame_id
            marker.header.stamp = self.node.get_clock().now().to_msg()
            marker.id = 0
            marker.type = Marker.CUBE
            marker.action = Marker.ADD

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
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.color.a = 1
            text_marker.pose = marker.pose
            text_marker.scale.z = 0.08
            text_marker.ns = f"SemanticMap-{name}"
            vis_marker.markers.append(text_marker)

        self.vis_publisher.publish(vis_marker)


@dataclass
class SemanticMapEntry:
    name: str = ""
    position_x: float = 0.0
    position_y: float = 0.0
    position_z: float = 0.0
    orientation_x: float = 0.0
    orientation_y: float = 0.0
    orientation_z: float = 0.0
    orientation_w: float = 0.0
    frame_id: str = ""
    type: str = ""
    x_size: float = 0.0
    y_size: float = 0.0
    z_size: float = 0.0
    plane_equation = None