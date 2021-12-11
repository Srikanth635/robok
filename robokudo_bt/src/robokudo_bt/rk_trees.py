import rospy
#
# if __name__ == u'__main__':
#     rospy.init_node(u'giskard')
#     check_dependencies()
#     tree = grow_tree()
#     tree_tick_rate = 1. / rospy.get_param(rospy.get_name() +u'/' +u'/'.join(identifier.tree_tick_rate[1:]))
#
#     sleeper = rospy.Rate(tree_tick_rate)
#     logging.loginfo(u'giskard is ready')
#     while not rospy.is_shutdown():
#         try:
#             tree.tick()
#             sleeper.sleep()
#         except KeyboardInterrupt:
#             break
#     logging.loginfo(u'\n')