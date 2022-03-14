#!/usr/bin/env python
import os
import sys

import cv2
import numpy as np
import py_trees
# import py_trees.console as console
import time
import robokudo.cas
import robokudo.annotators.core
import robokudo.tree_components
import robokudo.tree_components.better_parallel
import robokudo.pipeline
import robokudo.garden
import robokudo.gui
import robokudo.annotators.outputs
import robokudo.annotators.core
import robokudo.annotators.query
import robokudo.io.collection_reader
from matplotlib import pyplot as plt
from timeit import default_timer as timer

import rospkg

import rospy


##############################################################################
# Main
##############################################################################


def main():
    py_trees.logging.level = py_trees.logging.Level.DEBUG
    rospy.init_node('RoboKudo')

    # Define the AE that should be loaded
    analysis_engine_name = 'mydemo'
    # TODO Check that variable name contains only alphanumeric chars, underscores and hyphens
    # TODO make this a parameter

    # Try to load AE from robokudo itself
    # TODO allow AE definition in other ros packages
    rospack = rospkg.RosPack()
    rk_path = rospack.get_path('robokudo')
    file_path_to_ae = f"{rk_path}/src/robokudo/descriptors/analysis_engines/{analysis_engine_name}.py"

    if not os.path.isfile(file_path_to_ae):
        print(f"Couldn't find AE with name '{analysis_engine_name}'")
        sys.exit(1)

    from importlib.util import spec_from_loader, module_from_spec
    from importlib.machinery import SourceFileLoader
    spec = spec_from_loader("robokudo.LoadedAnalysisEngine",
                            SourceFileLoader("robokudo.LoadedAnalysisEngine",
                                             file_path_to_ae))
    mod = module_from_spec(spec)
    spec.loader.exec_module(mod)
    loaded_ae = mod.AnalysisEngine()
    root = robokudo.garden.grow_tree(loaded_ae.implementation())

    # mimic the setup_with_descendants available in newer versions
    for child in root.root.children:
        for node in child.iterate():
            node.setup(0)
        root.root.setup(0)

    blackboard = py_trees.blackboard.Blackboard()
    blackboard.set("CAS", None)


    rate = rospy.Rate(5)  # in hz
    # for i in range(1, 5000):
    i = 0
    while not rospy.is_shutdown():
        try:
            print("\n--------- Tick {0} ---------\n".format(i))
            assert (isinstance(root, py_trees.BehaviourTree))
            start = timer()
            root.tick()
            end = timer()
            print("Execution took %f seconds \n" % (end - start))
            print("\n")
            # py_trees.display.print_ascii_tree(root.root, show_status=True)

            if root.root.children[0].status == py_trees.Status.FAILURE:
                rospy.signal_shutdown("GUI exit called.")

            i = i + 1

        except KeyboardInterrupt:
            break

        try:
            rate.sleep()
        except rospy.ROSTimeMovedBackwardsException:
            # This might happen when bag files are looped with sim time.
            pass

    print("\n")


if __name__ == '__main__':
    main()
