#! /usr/bin/env python
'''add imports here'''
import numpy
import rospy
import math
from ar_track_alvar_msgs.msg import AlvarMarkers
from ex_ar_reader.msg import euler_angles
from time import sleep
euler = euler_angles()

'''initialize global variables here'''
#initialize euler angles
ex = 0
ey = 0
ez = 0
itr = 0
msg = 0
'''callback for /ar_pose_marker topic'''
def callback(msg1):
    global ex, ey, ez, itr, msg
    msg = msg1 
    #this method will print all the markers that are visible to robot
    #print('\n') # to seperate distinct readings

if __name__ == '__main__':
    rospy.init_node('euler_ar_read')
    pub = rospy.Publisher('marker_euler_angles', euler_angles)
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, callback)
    
    while True:
        # The values of marker are updated by callback, so the no. of markers may get mismatched in middle of for loop causing issue
        #so we use a buffer variable
        msg1 = msg
        
        if msg1 != 0:
            for i in range(numpy.size(msg1.markers)):
                marker_id = msg1.markers[i].id
                x = msg1.markers[i].pose.pose.position.x
                y = msg1.markers[i].pose.pose.position.y
                z = msg1.markers[i].pose.pose.position.z
                qx = msg1.markers[i].pose.pose.orientation.x             
                qy = msg1.markers[i].pose.pose.orientation.y
                qz = msg1.markers[i].pose.pose.orientation.z
                qw = msg1.markers[i].pose.pose.orientation.w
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
                itr = i
                print('id='+ str(marker_id) + ' itr=' + str(itr) + ' ex=' + str(ex) + ' ey=' + str(ey) + ' ez=' + str(ez))
                
                euler.ex = ex
                euler.ey = ey
                euler.ez = ez
                euler.itr = itr
                pub.publish(euler)    
                sleep(0.5)
    rospy.spin()
