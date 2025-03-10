import rclpy
import sys
from tf2_ros import TransformListener, Buffer

this = sys.modules[__name__]
this.tf_buffer = None
this.tf_listener = None


def instance():
    """A singleton-like tf_listener instance;
    because of the latched tf_static topic it is recommended to have a single
    *TransformListener* in a single node.
    Otherwise the buffer might not get filled correctly.
    Use this class to lookup tf transforms in the annotators."""
    if  this.tf_listener is None:
        print("Initializing TF Listener")
        this.tf_buffer = Buffer()
        this.tf_listener = TransformListener(this.tf_buffer)

    return this.tf_buffer

"""ROS1 TO ROS2 
In ROS2, a Buffer object is created first, and then the TransformListener is created with this Buffer as an argument. 
The Buffer object is used to store transformation data in ROS2.
"""