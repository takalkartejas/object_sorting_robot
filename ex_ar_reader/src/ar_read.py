#! /usr/bin/env python

import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers

def callback(msg):
    # header1 = msg.markers[0]
    # print(header1)
    marker_id = msg.markers[0].id
    x = msg.markers[0].pose.pose.position.x
    y = msg.markers[0].pose.pose.position.y
    z = msg.markers[0].pose.pose.position.z
    print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z=' + str(z))

rospy.init_node('ar_read')
rospy.Subscriber('/ar_pose_marker', AlvarMarkers, callback)
rospy.spin()