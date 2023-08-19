#!/usr/bin/env python
#
# License: BSD
#   https://raw.githubusercontent.com/stonier/py_trees/devel/LICENSE
#
##############################################################################
# Documentation
##############################################################################

"""
ORIGINAL BY PY_TREES. ADAPTED FOR ROBOKUDO.

Behaviour trees are significantly easier to design, monitor and debug
with visualisations. Py Trees does provide minimal assistance to render
trees to various simple output formats. Currently this includes dot graphs,
strings or stdout.
"""

##############################################################################
# Imports
##############################################################################
import concurrent.futures
import csv
import threading

import py_trees
import pydot

from py_trees import behaviour
from py_trees import common
from py_trees import composites
from py_trees import console
from py_trees import decorators
from py_trees import utilities

import robokudo.pipeline
import robokudo.annotators.core


##############################################################################
# Methods
##############################################################################

def generate_pydot_graph(root, visibility_level, collapse_decorators=False):
    """
    Generate the pydot graph - this is usually the first step in
    rendering the tree to file. See also :py:func:`render_dot_tree`.

    Args:
        root (:class:`~py_trees.behaviour.Behaviour`): the root of a tree, or subtree
        visibility_level (:class`~py_trees.common.VisibilityLevel`): collapse subtrees at or under this level
        collapse_decorators (:obj:`bool`): only show the decorator (not the child)

    Returns:
        pydot.Dot: graph and dict with timing information
    """

    def get_node_attributes_legacy(node, visibility_level):
        blackbox_font_colours = {common.BlackBoxLevel.DETAIL: "dodgerblue",
                                 common.BlackBoxLevel.COMPONENT: "lawngreen",
                                 common.BlackBoxLevel.BIG_PICTURE: "white"
                                 }
        if isinstance(node, composites.Chooser):
            attributes = ('doubleoctagon', 'cyan', 'black')  # octagon
        elif isinstance(node, composites.Selector):
            attributes = ('octagon', 'cyan', 'black')  # octagon
        elif isinstance(node, composites.Sequence):
            attributes = ('box', 'orange', 'black')
        elif isinstance(node, composites.Parallel):
            attributes = ('parallelogram', 'gold', 'black')
        elif isinstance(node, decorators.Decorator):
            attributes = ('ellipse', 'ghostwhite', 'black')
        else:
            attributes = ('ellipse', 'gray', 'black')
        if node.blackbox_level != common.BlackBoxLevel.NOT_A_BLACKBOX:
            attributes = (attributes[0], 'gray20', blackbox_font_colours[node.blackbox_level])
        return attributes

    def get_node_attributes(node, visibility_level):
        blackbox_font_colours = {common.BlackBoxLevel.DETAIL: "dodgerblue",
                                 common.BlackBoxLevel.COMPONENT: "lawngreen",
                                 common.BlackBoxLevel.BIG_PICTURE: "white"
                                 }
        shape = ''
        if isinstance(node, composites.Chooser):
            shape = 'doubleoctagon'
        elif isinstance(node, composites.Selector):
            shape = 'octagon'
        elif isinstance(node, robokudo.pipeline.Pipeline):
            shape = 'box3d'
        elif isinstance(node, composites.Sequence):
            shape = 'box'
        elif isinstance(node, composites.Parallel):
            shape = 'parallelogram'
        elif isinstance(node, decorators.Decorator):
            shape = 'ellipse'
        else:
            shape = 'ellipse'

        if node.status == py_trees.Status.SUCCESS:
            attributes = (shape, 'lightgreen', 'black')
        elif node.status == py_trees.Status.FAILURE:
            attributes = (shape, 'red', 'black')
        elif node.status == py_trees.Status.RUNNING:
            attributes = (shape, 'lightblue', 'black')
        elif node.status == py_trees.Status.INVALID:
            attributes = (shape, 'yellow', 'black')
        else:
            attributes = ('ellipse', 'gray', 'black')

        if node.blackbox_level != common.BlackBoxLevel.NOT_A_BLACKBOX:
            attributes = (attributes[0], 'gray20', blackbox_font_colours[node.blackbox_level])
        return attributes

    fontsize = 11
    graph = pydot.Dot(graph_type='digraph')
    graph.set_name(root.name.lower().replace(" ", "_"))
    # fonts: helvetica, times-bold, arial (times-roman is the default, but this helps some viewers, like kgraphviewer)
    graph.set_graph_defaults(fontname='times-roman')
    graph.set_node_defaults(fontname='times-roman')
    graph.set_edge_defaults(fontname='times-roman')
    (node_shape, node_colour, node_font_colour) = get_node_attributes(root, visibility_level)
    node_root = pydot.Node(root.name, shape=node_shape, style="filled", fillcolor=node_colour, fontsize=fontsize,
                           fontcolor=node_font_colour)
    graph.add_node(node_root)
    names = [root.name]
    timing_info = {root.name: 0}

    def add_edges(root, root_dot_name, visibility_level, collapse_decorators, timing_info_dict={}):
        if isinstance(root, decorators.Decorator) and collapse_decorators:
            return
        if visibility_level < root.blackbox_level:
            for c in root.children:
                (node_shape, node_colour, node_font_colour) = get_node_attributes(c, visibility_level)
                proposed_dot_name = c.name
                while proposed_dot_name in names:
                    proposed_dot_name = proposed_dot_name + "*"
                timing_info_dict[proposed_dot_name] = 0
                if isinstance(c, robokudo.annotators.core.BaseAnnotator):
                    # Check for the compute or update method timing
                    if hasattr(c, '__times'):
                        time_dict = c.__times
                    else:
                        time_dict = {}

                    if 'compute' in time_dict:
                        # proposed_dot_name += f"\n({time_dict['compute']:.2}s)"
                        timing_info_dict[proposed_dot_name] = time_dict['compute']
                    elif 'update' in time_dict:
                        timing_info_dict[proposed_dot_name] = time_dict['update']
                        # proposed_dot_name += f"\n({time_dict['update']:.2}s)"

                names.append(proposed_dot_name)
                node = pydot.Node(proposed_dot_name, shape=node_shape, style="filled", fillcolor=node_colour,
                                  fontsize=fontsize, fontcolor=node_font_colour)
                graph.add_node(node)
                edge = pydot.Edge(root_dot_name, proposed_dot_name)
                graph.add_edge(edge)
                if c.children != []:
                    add_edges(c, proposed_dot_name, visibility_level, collapse_decorators, timing_info_dict)

        return timing_info_dict

    timing_info_dict = {**timing_info, **add_edges(root, root.name, visibility_level, collapse_decorators, timing_info)}
    return (graph, timing_info_dict)


def stringify_dot_tree(root):
    """
    Generate dot tree graphs and return a string representation
    of the dot graph.

    Args:
        root (:class:`~py_trees.behaviour.Behaviour`): the root of a tree, or subtree

    Returns:
        :obj:`str`: dot graph as a string
    """
    graph = generate_pydot_graph(root, visibility_level=common.VisibilityLevel.DETAIL)
    return graph.to_string()


def render_dot_tree(root,
                    visibility_level=common.VisibilityLevel.DETAIL,
                    collapse_decorators=False,
                    name=None,
                    threadpool_executor: concurrent.futures.ThreadPoolExecutor = None,
                    path_prefix = None):
    """
    Render the dot tree to .dot, .svg, .png. files in the current
    working directory. These will be named with the root behaviour name.

    Args:
        root (:class:`~py_trees.behaviour.Behaviour`): the root of a tree, or subtree
        visibility_level (:class`~py_trees.common.VisibilityLevel`): collapse subtrees at or under this level
        collapse_decorators (:obj:`bool`): only show the decorator (not the child)
        name (:obj:`str`): name to use for the created files (defaults to the root behaviour name)
        threadpool_executor: You can pass a ThreadPoolExecutor for file writing
        path_prefix: Pass a string that shall be put before the filename

    Example:

        Render a simple tree to dot/svg/png file:

        .. graphviz:: dot/sequence.dot

        .. code-block:: python

            root = py_trees.composites.Sequence("Sequence")
            for job in ["Action 1", "Action 2", "Action 3"]:
                success_after_two = py_trees.behaviours.Count(name=job,
                                                              fail_until=0,
                                                              running_until=1,
                                                              success_until=10)
                root.add_child(success_after_two)
            py_trees.display.render_dot_tree(root)

    .. tip::

        A good practice is to provide a command line argument for optional rendering of a program so users
        can quickly visualise what tree the program will execute.
    """
    graph, timing_info_dict = generate_pydot_graph(root, visibility_level, collapse_decorators)
    filename_wo_extension = root.name.lower().replace(" ", "_") if name is None else name
    print("Writing %s.dot/svg/png" % filename_wo_extension)
    if path_prefix:
        filename_wo_extension = f"{path_prefix}{filename_wo_extension}"

    if threadpool_executor:
        threadpool_executor.submit(graph.write_png, filename_wo_extension + '.png')
        threadpool_executor.submit(graph.write, filename_wo_extension + '.dot')
        threadpool_executor.submit(write_timing_info_to_csv, filename_wo_extension, timing_info_dict)
    else:
        graph.write_png(filename_wo_extension + '.png')
        graph.write(filename_wo_extension + '.dot')
        write_timing_info_to_csv(filename_wo_extension, timing_info_dict)
    # graph.write_svg(filename_wo_extension + '.svg')


def write_timing_info_to_csv(filename_wo_extension, timing_info_dict):
    # Open the CSV file with write permission
    with open(f"{filename_wo_extension}.csv", "w", newline="") as csvfile:
        # Create a CSV writer using the field/column names
        writer = csv.writer(csvfile)
        writer.writerow(["AnnotatorName", "Runtime"])
        for key, value in timing_info_dict.items():
            writer.writerow([str(key).replace('\n','').replace('\r',''), value])
