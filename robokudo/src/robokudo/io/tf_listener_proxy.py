import rclpy


import sys
from tf2_ros import TransformListener, Buffer

# Module-level singleton-like variables
this = sys.modules[__name__]
this.tf_buffer = None
this.tf_listener = None

def instance(node):
    """
    A singleton-like TransformListener instance.

    In ROS 2, a single TransformListener is recommended per node to ensure proper
    handling of the tf_static topic. Use this instance to access the tf_buffer.

    Args:
        node: The ROS 2 node that will own the TransformListener.

    Returns:
        The tf_buffer associated with the TransformListener.
    """
    if this.tf_listener is None:
        print("Initializing TF Listener")
        this.tf_buffer = Buffer()
        this.tf_listener = TransformListener(this.tf_buffer, node)

    return this.tf_buffer


"""ROS1 TO ROS2 
In ROS2, a Buffer object is created first, and then the TransformListener is created with this Buffer as an argument. 
The Buffer object is used to store transformation data in ROS2.
"""