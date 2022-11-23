#!/usr/bin/env python3
import rospy                                     
from geometry_msgs.msg import PoseStamped # messege type for the position of tiago robot  
rospy.init_node('move_base_simple_publisher')      
pub = rospy.Publisher('/move_base_simple/goal', PoseStamped) 
#rospy.Subscriber('/move_base_simple/goal', PoseStamped, subscriberCallback)
                                        


rate = rospy.Rate(0.5)                   
Pose = PoseStamped()
'''messege type is :- 
gstd_msgs/Header header
  uint32 seq
  time stamp
  string frame_id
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
Pose.header.frame_id = 'map'
Pose.pose.position.x = -7.0
Pose.pose.position.y = 2.0
Pose.pose.orientation.z = 0.0
Pose.pose.orientation.w = 0.75          
#publish only one time   
counter = 0   
while not rospy.is_shutdown():          # Create a loop that will go until someone stops the programm
    if counter == 0:
        pub.publish(Pose)
        counter += 1                              
    rate.sleep() 
       
                                     
        
