#!/usr/bin/env python
import py_trees
import time

from inspect import currentframe, getframeinfo

frameinfo = getframeinfo(currentframe())

def get_linenumber():
    cf = currentframe()
    return cf.f_back.f_lineno

def get_line_context(self):
    f = getframeinfo(currentframe())
    return "%s.%s:%s" % (self.__class__.__name__,f.function,f.lineno)

import py_trees.console as console

class Annotator(py_trees.behaviour.Behaviour):
    def __init__(self, name="Annotator"):
        """
        Default construction. Minimal one-time init!
        """
        super(Annotator, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))
        # self.logger.debug("%s" % (get_line_context(self)))

    def setup(self, timeout):
        """
        Delayed initialisation. For example ROS pub/sub, drivers,
        """
        self.logger.debug("%s.setup()" % (self.__class__.__name__))

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % (self.__class__.__name__))

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))


class CollectionReader(Annotator):
    def __init__(self, name="CollectionReader"):
        """
        Default construction. Minimal one-time init!
        """
        super(CollectionReader, self).__init__(name)
        self.logger.debug("%s.__init__()" % (self.__class__.__name__))
        # self.logger.debug("%s" % (get_line_context(self)))

    def initialise(self):
        """
        Called when first tick is received and anytime status is not running after.
        """
        self.logger.debug("%s.initialise()" % (self.__class__.__name__))
        self.counter = 0

    def update(self):
        """
        Called every time the behavior is ticked.
        """
        self.counter += 1
        new_status = py_trees.common.Status.SUCCESS if self.counter == 3 else py_trees.common.Status.RUNNING
        if new_status == py_trees.common.Status.SUCCESS:
            self.feedback_message = "counting...{0} - phew, thats enough for today".format(self.counter)
        else:
            self.feedback_message = "still counting"
        self.logger.debug("%s.update()[%s->%s][%s]" % (self.__class__.__name__, self.status, new_status, self.feedback_message))
        return new_status

    def terminate(self, new_status):
        """
        Called whenever behavior switches to !RUNNING state.
        new_status can be SUCCESS, FAILURE or INVALID
        """
        self.logger.debug("%s.terminate()[%s->%s]" % (self.__class__.__name__, self.status, new_status))

def create_root():
    root = py_trees.composites.Sequence("Sequence")
    root.add_child(CollectionReader("CollectionReader"))
    root.add_child(Annotator("ImagePreprocessor"))
    root.add_child(Annotator("PointCloudFilter"))
    root.add_child(Annotator("CaffeAnnotator"))

    return root


##############################################################################
# Main
##############################################################################

def main():
    py_trees.logging.level = py_trees.logging.Level.DEBUG

    root = create_root()
    root.setup(0)

    for i in range(1, 6):
        try:
            print("\n--------- Tick {0} ---------\n".format(i))
            root.tick_once()
            print("\n")
            # print(py_trees.display.ascii_tree(root, ))
            py_trees.display.print_ascii_tree(root, show_status=True)

            # print(py_trees.display.unicode_tree(root=root, show_status=True))
            time.sleep(1.0)
        except KeyboardInterrupt:
            break
    print("\n")


if __name__ == '__main__':
    main()