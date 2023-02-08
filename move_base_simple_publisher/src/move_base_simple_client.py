#! /usr/bin/env python3
#use rostopic list | grep -o -P '^.*(?=/feedback)' to list action servers
import rospy
import actionlib
import math
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult
def callback(feedback):
    print('Feedback received: ')
    print(feedback)

rospy.init_node('move_base_simple_client')

client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
client.wait_for_server()

# use MoveBaseGoal instead of MoveBaseActionGoal
Goal = MoveBaseGoal()
gazebo_x = -2.8
gazebo_y = 4

x = 1.86715
y = -2.0

# x = gazebo_x +3
# y = gazebo_y -5
angle = 90

angle = angle*math.pi/180 
# w = 1
# z = 0
w = math.cos(0.5*angle)
z = math.sin(0.5*angle)
Goal.target_pose.header.frame_id = 'map'
Goal.target_pose.pose.position.x = x
Goal.target_pose.pose.position.y = y
Goal.target_pose.pose.orientation.z = z
Goal.target_pose.pose.orientation.w = w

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


