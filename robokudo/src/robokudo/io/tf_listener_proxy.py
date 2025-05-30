"""
Transform listener proxy for RoboKudo.

This module provides a singleton proxy for ROS transform listeners. It ensures
that only one transform listener instance is created per node, which is important
because:

* The tf_static topic is latched and requires a single listener
* Multiple listeners in one node can cause buffer synchronization issues
* Transform lookups are more efficient with a shared listener

The module maintains a single global instance that can be accessed by all
components needing transform information.
"""
import tf
import sys

this = sys.modules[__name__]
this.tf_listener = None


def instance():
    """
    Get or create the singleton transform listener instance.

    This function ensures that only one TransformListener exists in the
    application. On first call, it creates a new listener. Subsequent
    calls return the existing instance.

    :return: The singleton transform listener instance
    :rtype: tf.TransformListener
    """
    if this.tf_listener is None:
        print("Initializing TF Listener")
        this.tf_listener = tf.TransformListener()

    return this.tf_listener
