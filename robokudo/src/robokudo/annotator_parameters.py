class AnnotatorPredefinedParameters:
    """
    Definition of the predefined 'global' configuration parameters used in the annotators.
    """
    # If the depth image and derived data from it, e.g. point cloud, should be used.
    # Set to 'False', if no depth image will be available.
    WITH_DEPTH = True

    # If the annotators should create a visual representation for their results.
    # Set to 'False' to save computation time.
    WITH_VISUALIZATION = True
