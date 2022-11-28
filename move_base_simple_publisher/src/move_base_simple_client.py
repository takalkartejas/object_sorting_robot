#! /usr/bin/env python3
#use rostopic list | grep -o -P '^.*(?=/feedback)' to list action servers
import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult
def callback(feedback):
    print('Feedback received: ')
    print(feedback)

rospy.init_node('move_base_simple_client')

client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
client.wait_for_server()

# use MoveBaseGoal instead of MoveBaseActionGoal
Goal = MoveBaseGoal()
Goal.target_pose.header.frame_id = 'map'
Goal.target_pose.pose.position.x = 1
Goal.target_pose.pose.position.y = 18.7
Goal.target_pose.pose.orientation.z = 0.7071
Goal.target_pose.pose.orientation.w = -0.7071

client.send_goal(Goal, feedback_cb = callback)

#rospy.sleep(5)
#client.cancel_goal()

#client.wait_for_result()
state_result = client.get_state()
while state_result < 2:
    rospy.loginfo("Doing other stuff while the action server does its thing...")
    state_result = client.get_state()
    rospy.sleep(1)

#print('[Result] State: %d' %state_result)


