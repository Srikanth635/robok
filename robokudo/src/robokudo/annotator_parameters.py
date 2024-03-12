class AnnotatorPredefinedParameters:
    """
    Definition of the predefined 'global' configuration parameters used in the annotators.
    """
    # If the depth image and derived data from it, e.g. point cloud, should be used.
    # Set to 'False', if no depth image will be available.
    global_with_depth = True

    # If the annotators should create a visual representation for their results.
    # Set to 'False' to save computation time.
    global_with_visualisation = True
