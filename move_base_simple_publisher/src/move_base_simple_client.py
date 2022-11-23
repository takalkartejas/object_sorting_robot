#! /usr/bin/env python3
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult

def callback(feedback):
    print('Feedback received: ')
    print(feedback)

rospy.init_node('move_base_simple_client')

client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
client.wait_for_server()

goal = MoveBaseActionGoal()

goal.header.frame_id = 'map'
goal.goal.target_pose.pose.position.x = -7.5
goal.goal.target_pose.pose.position.x = 3.0
goal.goal.target_pose.pose.position.x = 0.0
goal.goal.target_pose.pose.position.x = 0.75

client.send_goal(goal, feedback_cb = callback)

#rospy.sleep(5)
#client.cancel_goal()

#client.wait_for_result()
state_result = client.get_state()
while state_result < 2:
    rospy.loginfo("Doing other stuff while the action server does its thing...")
    state_result = client.get_state()
    rospy.sleep(1)

#print('[Result] State: %d' %state_result)


