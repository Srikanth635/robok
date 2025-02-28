import py_trees

import robokudo


class LambdaFunctionAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Executes any given function."""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.func = None
                self.func_args = None
                self.func_kwargs = None

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="LambdaFunctionAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        func = self.descriptor.parameters.func

        if func:
            func_args = self.descriptor.parameters.func_args or []
            func_kwargs = self.descriptor.parameters.func_kwargs or {}

            func(self, *func_args, **func_kwargs)

        return py_trees.Status.SUCCESS


class FilterAnnotator(robokudo.annotators.core.BaseAnnotator):
    """Apply a condition function on the current annotations to filter them."""

    class Descriptor(robokudo.annotators.core.BaseAnnotator.Descriptor):
        class Parameters:
            def __init__(self):
                self.func = None
                self.func_args = None
                self.func_kwargs = None

        parameters = Parameters()  # overwrite the parameters explicitly to enable auto-completion

    def __init__(self, name="LambdaFunctionAnnotator", descriptor=Descriptor()):
        """
        Default construction. Minimal one-time init!
        """
        super().__init__(name, descriptor)
        self.logger.debug("%s.__init__()" % self.__class__.__name__)

    def update(self):
        func = self.descriptor.parameters.func

        if func:
            func_args = self.descriptor.parameters.func_args or []
            func_kwargs = self.descriptor.parameters.func_kwargs or {}

            annotations = self.get_cas().annotations
            annotations = [annotation for annotation in annotations
                           if func(annotation, *func_args, **func_kwargs)]
            self.get_cas().annotations = annotations

        return py_trees.Status.SUCCESS
