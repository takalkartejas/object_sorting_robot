#!/usr/bin/env python3
import rospy                                     
from geometry_msgs.msg import PoseStamped # messege type for the position of tiago robot  
rospy.init_node('move_base_simple_publisher')      
pub = rospy.Publisher('/move_base_simple/goal', PoseStamped) 

                                        

rate = rospy.Rate(60)                   
pose = PoseStamped()
'''messege type is :- 
geometry_msgs/Pose pose
  geometry_msgs/Point position
    float64 x
    float64 y
    float64 z
  geometry_msgs/Quaternion orientation
    float64 x
    float64 y
    float64 z
    float64 w
'''
pose.pose.position.x = 0
pose.pose.position.z = 0
pose.pose.orientation.z = 0
pose.pose.orientation.w = 0          
#publish only one time              
pub.publish(pose)                                       
        
