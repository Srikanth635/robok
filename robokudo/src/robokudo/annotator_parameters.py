class AnnotatorPredefinedParameters:
    """
    Definition of the predefined 'global' configuration parameters used in the annotators.
    These parameters are typically rather generic and not specific to a certain vision method.
    If you need to define parameters for an individual Annotator, use their Annotator.Parameters class instead.
    """

    # If the depth image and derived data from it, e.g. point cloud, should be used.
    # Set to 'False', if no depth image will be available.
    global_with_depth = True

    # If the annotators should create a visual representation for their results.
    # Set to 'False' to save computation time.
    global_with_visualization = True
