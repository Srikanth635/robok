import tf
import sys

this = sys.modules[__name__]
this.tf_listener = None


def instance():
    """A singleton-like tf_listener  instance;
    because of the latched tf_static topic it is recommended to have a single
    *TransformListener* in a single node.
    Otherwise the buffer might not get filled correctly.
    Use this class to lookup tf transforms in the annotators."""
    if this.tf_listener is None:
        print("Initializing TF Listener")
        this.tf_listener = tf.TransformListener()

    return this.tf_listener
