from dataclasses import dataclass

import py_trees
import rospy
import visualization_msgs.msg

from robokudo.annotators.core import BaseAnnotator


class SemanticMap:
    def __init__(self):
        self.entries = dict()
        self.vis_publisher = rospy.Publisher('visualization_marker_array', visualization_msgs.msg.MarkerArray)

    def add_entry(self, entry):
        if not hasattr(entry, "name"):
            raise Exception("Can't read name from SemanticMapEntry")

        self.entries[entry.name] = entry

    def publish_visualization_markers(self):
        import visualization_msgs.msg
        vis_marker = visualization_msgs.msg.MarkerArray()

        entry = None  # type: SemanticMapEntry
        for name, entry in self.entries.items():
            m = visualization_msgs.msg.Marker()

            m.header.frame_id = entry.frame_id
            m.id = 0
            m.type = m.CUBE
            m.action = m.ADD

            m.pose.position.x = entry.position_x
            m.pose.position.y = entry.position_y
            m.pose.position.z = entry.position_z
            m.pose.orientation.x = entry.orientation_x
            m.pose.orientation.y = entry.orientation_y
            m.pose.orientation.z = entry.orientation_z
            m.pose.orientation.w = entry.orientation_w

            m.color.r = 0.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 0.5
            m.scale.x = entry.x_size
            m.scale.y = entry.y_size
            m.scale.z = entry.z_size
            m.ns = f"SemanticMap-{name}"
            vis_marker.markers.append(m)
        self.vis_publisher.publish(vis_marker)


@dataclass
class SemanticMapEntry:
    # stamped_pose: geometry_msgs.msg.PoseStamped = geometry_msgs.msg.PoseStamped()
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


class RegionFilter(BaseAnnotator):
    def __init__(self):
        super().__init__()
        entry = SemanticMapEntry(name="kitchen_island", frame_id="map", type="CounterTop",
                                 position_x=0.5, position_y=1.0, position_z=2.0,
                                 orientation_x=0, orientation_y=0, orientation_z=0, orientation_w=1,
                                 x_size=2, y_size=1.2, z_size=0.5)
        self.semantic_map = SemanticMap()
        self.semantic_map.add_entry(entry)

    def update(self):
        self.semantic_map.publish_visualization_markers()
        self.rk_logger.info(f"X={self.semantic_map.entries['kitchen_island'].position_x}")

        return py_trees.Status.SUCCESS
