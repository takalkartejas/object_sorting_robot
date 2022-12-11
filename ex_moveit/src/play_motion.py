#!/usr/bin/env python
import rospy
import actionlib
from play_motion_msgs.msg import PlayMotionAction, PlayMotionGoal


rospy.init_node('play_motion_client')
play_axcli = actionlib.SimpleActionClient('/play_motion', PlayMotionAction)
play_axcli.wait_for_server()
play_goal = PlayMotionGoal()
play_goal.motion_name = 'home'
play_axcli.send_goal(play_goal)
play_axcli.wait_for_result()
rospy.spin()