class BBIdentifier(object):
    # An instance of the ActionServer class connecting the Action Server handling with the Blackboard
    QUERY_SERVER = "query_server"

    # This field must contain an instance of the Result message the action server can send back.
    # Per default, this should be a robokudo_msgs.msg.QueryResult()
    QUERY_ANSWER = "query_answer"
    QUERY_FEEDBACK = "query_feedback"
    QUERY_PREEMPT_REQUESTED = "query_preempt_requested"
    QUERY_PREEMPT_ACK = "query_preempt_ack"
    BLACKBOARD_EXCEPTION_NAME = "exception"
