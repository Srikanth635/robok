import typing

import py_trees
import rclpy

import robokudo
import robokudo.garden


def run_tree_once(tree: py_trees.behaviour.Behaviour, node: rclpy.node.Node, include_gui: bool = False,
                  max_iterations: int = 500, tick_rate: int = 5) -> py_trees.common.Status:
    ae_root = robokudo.garden.grow_tree(tree, node, include_gui=include_gui, run_once=True)
    robokudo.utils.tree.setup_with_descendants_rk(ae_root)

    tick_count = 0
    final_status = None

    def tick_tree():
        nonlocal tick_count, final_status
        ae_root.tick()
        tick_count += 1

        # We need to lookup the existence of the OneShot Decorator
        # It will take care that we have a central point to check the overall execution status
        assert (isinstance(ae_root.root, py_trees.decorators.OneShot))

        one_shot = ae_root.root
        if one_shot.status in [py_trees.common.Status.SUCCESS,
                               py_trees.common.Status.FAILURE] or tick_count >= max_iterations:
            node.destroy_node()
            rclpy.shutdown()
            final_status = one_shot.status

    node.create_timer(1.0 / tick_rate, tick_tree)

    while final_status is None and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    return final_status

# def run_tree_once_old(tree: py_trees.Behaviour, include_gui: bool = False,
#                       max_iterations: int = 500,
#                       tick_rate: int = 5) -> typing.Optional[py_trees.common.Status]:
#     ae_root = robokudo.garden.grow_tree(tree, include_gui=include_gui, run_once=True)
#     robokudo.utils.tree.setup_with_descendants_rk(ae_root)
#     rate = rospy.Rate(tick_rate)  # in hz
#     i = 0
#     while not rospy.is_shutdown() and i < max_iterations:
#         ae_root.tick()
#         i = i + 1
#         # print(f"Tick {i}")
#
#         # We need to lookup the existence of the OneShot Decorator
#         # It will take care that we have a central point to check the overall execution status
#         assert (isinstance(ae_root.root, py_trees.decorators.OneShot))
#
#         one_shot = ae_root.root
#         # Is execution done? OneShot should either be FAILURE or SUCCESS. Otherwise the tree has to be ticked longer
#         if one_shot.status in [py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE]:
#             return one_shot.status
#
#         try:
#             rate.sleep()
#         except rospy.ROSTimeMovedBackwardsException:
#             # This might happen when bag files are looped with sim time.
#             pass
#
#     return None
#
