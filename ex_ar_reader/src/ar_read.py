#! /usr/bin/env python3

import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers

def callback(msg):
    marker_id = msg.markers.id
    x = msg.markers.pose.pose.position.x
    y = msg.markers.pose.pose.position.y
    z = msg.markers.pose.pose.position.z
    print('id='+ marker_id + ' x=' + x + ' y=' + y + ' z=' + z)

rospy.init_node('ar_read')
rospy.Subscriber('ar_pose_marker', AlvarMarkers, callback)
rospy.spin()

