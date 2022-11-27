#! /usr/bin/env python
import numpy
import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers

def callback(msg):
    #this method will print all the markers that are visible to robot
    print('\n') # to seperate distinct readings
    for i in range(numpy.size(msg.markers)):
        marker_id = msg.markers[i].id
        x = msg.markers[i].pose.pose.position.x
        y = msg.markers[i].pose.pose.position.y
        z = msg.markers[i].pose.pose.position.z
        print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z=' + str(z))


    # marker_id = msg.markers[0].id
    # x = msg.markers[0].pose.pose.position.x
    # y = msg.markers[0].pose.pose.position.y
    # z = msg.markers[0].pose.pose.position.z
    # print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z=' + str(z))

rospy.init_node('ar_read')
rospy.Subscriber('/ar_pose_marker', AlvarMarkers, callback)
rospy.spin()