# RoboKudo
RoboKudo is a perception framework targeted for robot manipulation tasks.
It extends RoboSherlock and its key ideas by a flexible flow control based on behavior trees.
It is a multi-expert approach to analyze unstructured sensor data and annotates particular regions of the data given the expertise of specific computer vision algorithms.

In RoboKudo, perception tasks are formulated as pipelines, which are specialized variants of Sequences in behavior trees which allow for typical execution scenarios of perception approaches including access to a common analysis data structure (CAS) and attached visualizations for debugging.
This concept allows us to combine the strength of behavior trees for flow control with an integration and automatic selection for computer vision algorithms.

RoboKudo is a knowledge-based perception approach, which allows to be parameterized specifically for the perception tasks that a robot might encounter.
The key idea is, that perception tasks can be formulated as a query for certain information and then the required computer vision algorithms are inferred and a suitable sequence of executing them is generated. This will also respect the dependencies that the computer vision algorithms might have. For example, the generation of point clouds from the sensor before executing any RGBD algorithm.

RoboKudo is built upon the py_trees(https://py-trees.readthedocs.io/en/devel/) library, which features a direct integration with ROS and also offers visualization methods to inspect the current state of the behavior tree.
This allows for easy introspection of the process execution during runtime and also analysis on how the tree changed at a given point in time.
Support to easily integrate new computer vision methods one of our main goals, as there is typically not a single computer vision algorithm that can handle all perception tasks well.
For 2D image processing we directly support OpenCV while for 3D data processing most of the algorithms are working on the data structures of the Open3D(http://www.open3d.org/) library.
It is also possible to integrate computer vision approaches from external processes, like for example Docker Containers or ROS nodes. To support this work, Annotators in RoboKudo can communicate with ROS nodes via ROS actions.


## Annotators

In the annotators folder you can find the core annotators for typical computer vision problems.
All of them work with a common data structure, called CAS, which holds the sensor data and any annotations that the annotators generated on the data.
The collection reader for example reads in percepts from a given sensor or and stores them in the CAS, while the Imagepreprocessor reads sensor data from the CAS, generates a PointCloud from it and stores it to the CAS. 

## CAS


# Setup development
```
mkdir -p ~/robokudo_ws/src
cd robokudo_ws/
catkin build
```
We typically recommend to use PyCharm for development.
See here how to set it up: http://giskard.de/wiki:tutorials:pycharm
