#! /usr/bin/env python
'''add imports here'''
import numpy
import rospy
import math
from ar_track_alvar_msgs.msg import AlvarMarkers


'''initialize global variables here'''
#initialize euler angles
ex = 0
ey = 0
ez = 0

'''callback for /ar_pose_marker topic'''
def callback(msg):
    global ex, ey, ez
    #this method will print all the markers that are visible to robot
    print('\n') # to seperate distinct readings
    for i in range(numpy.size(msg.markers)):
        marker_id = msg.markers[i].id
        x = msg.markers[i].pose.pose.position.x
        y = msg.markers[i].pose.pose.position.y
        z = msg.markers[i].pose.pose.position.z
        qx = msg.markers[i].pose.pose.orientation.x             
        qy = msg.markers[i].pose.pose.orientation.y
        qz = msg.markers[i].pose.pose.orientation.z
        qw = msg.markers[i].pose.pose.orientation.w
        #print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z='  
        #+ str(z) + ' qx=' + str(qx)+ ' qy=' + str(qy)+ ' qz=' + str(qz) + ' qw=' 
        #+ str(qw))
        #Euler angles
        ex = math.atan((2*(qw*qx+qy*qz))/(1-2*(qx**2+qy**2)))
        ey = math.asin(2*(qw*qy-qz*qx))
        ez = math.atan((2*(qw*qz+qy*qx))/(1-2*(qz**2+qy**2)))

        ex = math.degrees(ex)
        ey = math.degrees(ey)
        ez = math.degrees(ez)
        print('id='+ str(marker_id) +' ex=' + str(ex) + ' ey=' + str(ey) + ' ez=' + str(ez))

'''This function will use euler angles to find the orientaion of the marker'''
def get_angle():

if __name__ == '__main__':
    rospy.init_node('euler_ar_read')
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, callback)
    rospy.spin()
    angle = get_angle()