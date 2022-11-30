#! /usr/bin/env python3
'''add imports here'''
import numpy
import rospy
import math
from ex_ar_reader.msg import euler_angles


'''initialize global variables here'''
#initialize euler angles
ex = 0
ey = 0
ez = 0

'''callback for /ar_pose_marker topic'''
def callback(msg):
    global ex, ey, ez
    ex = msg.ex
    ey = msg.ey
    ez = msg.ez
    print (ex)
    
if __name__ == '__main__':
    rospy.init_node('marker_angle')
    #pub = rospy.Publisher('marker_euler_angles', euler_angles)
    rospy.Subscriber('marker_euler_angles', euler_angles, callback)
    rospy.spin()
