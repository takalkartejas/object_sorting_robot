#!/usr/bin/env python
import math
from time import sleep
import numpy as np
import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers
from geometry_msgs.msg import PoseWithCovarianceStamped 
from geometry_msgs.msg import Twist
import actionlib
import math
from std_msgs.msg import Float32
import tf
import tf2_ros
from tf2_ros import TransformStamped
import tf2_geometry_msgs
from sensor_msgs.msg import LaserScan

'''initialize all golbal variables here'''
#  marker should contain all data of ar_marker_pose topic
marker = 0
# to publish to cmd_vel
vel = Twist()

#all data from amcl_pose topic
robot_pose = 0

# angle from marker_angle
angle = 2000

ResetTSC = False

global scan
scan = LaserScan()



def marker_angle_callback(angle1):
    global angle
    angle = angle1.data
    
    
def actioncallback(values):
    global ResetTSC
    robot_moving_counter = 0
    ResetTSC = True

#callback function for amcl_pose topic
def amcl_pose_callback(Pose):
    global robot_pose
    robot_pose = Pose
    
#callback function for ar_pose_marker topic
def ar_pose_marker_callback(msg):
    global marker 
    marker = msg


class ex_pick_place():
    
    def __init__(self):
        global marker
        self.id_ = 0
        self.marker_id = 0


        self.obj_pose = 0
        self.robot_robot = PoseWithCovarianceStamped().pose # for transforming robot frame into map frame to get robot location
        class pose():
            x = 0
            y = 0
            z = 0
            qx = 0
            qy = 0
            qz = 0
            qw = 0
        
        # a_b = position of a wrt b
        self.marker_map = pose()
        self.marker_base = pose()
        self.robot_map = pose()
        self.robot_marker = pose()

    def update_marker_map_values(self):
        global marker, robot_pose
        
        if marker != 0:
            
            for i in range(np.size(marker.markers)):
            # The position of id_ may shift so always verify if the pos matches with required id and 
            # then save all data of ar_marker_pose topic in the variables
                
                if marker.markers[i].id == self.id_:
                    self.marker_id = marker.markers[i].id
                    self.marker_map.x = marker.markers[i].pose.pose.position.x
                    self.marker_map.y = marker.markers[i].pose.pose.position.y
                    self.marker_map.z = marker.markers[i].pose.pose.position.z
                    self.marker_map.qx = marker.markers[i].pose.pose.orientation.x             
                    self.marker_map.qy = marker.markers[i].pose.pose.orientation.y
                    self.marker_map.qz = marker.markers[i].pose.pose.orientation.z
                    self.marker_map.qw = marker.markers[i].pose.pose.orientation.w  
                    self.obj_pose = marker.markers[i].pose # this variable is passed to update_marker_base_values
                    # print('ob-Pose= ' + str(self.obj_pose))
                sleep(0.1)
         

    def update_marker_base_values(self):
        self.update_marker_map_values()
        if self.obj_pose == 0:
            sleep(0.1)
            print('unable to get obj_pose')
            self.update_marker_base_values()
            
            
        else:
            # The following lines transform the pose to base footprint frame.
            listener = tf.TransformListener()
            try:
                listener.waitForTransform('/base_footprint', '/map', rospy.Time(0), rospy.Duration(5))
                (trans, rot) = listener.lookupTransform('/base_footprint', '/map', rospy.Time(0))
            except Exception as e:
                rospy.logerr('#'*20+"\n\n"+str(e))
            t = TransformStamped()
            t.transform.translation.x = trans[0]
            t.transform.translation.y = trans[1]
            t.transform.translation.z = trans[2]
            t.transform.rotation.x = rot[0]
            t.transform.rotation.y = rot[1]
            t.transform.rotation.z = rot[2]
            t.transform.rotation.w = rot[3]
            obj_pose=tf2_geometry_msgs.do_transform_pose(self.obj_pose,t)
            obj_pose.header.frame_id = 'base_footprint'
            #print('\n obj_pose= ' + str(obj_pose))

            self.marker_base.x = obj_pose.pose.position.x
            self.marker_base.y = obj_pose.pose.position.y
            self.marker_base.z = obj_pose.pose.position.z
            self.marker_base.qx = obj_pose.pose.orientation.x           
            self.marker_base.qy = obj_pose.pose.orientation.y
            self.marker_base.qz = obj_pose.pose.orientation.z
            self.marker_base.qw = obj_pose.pose.orientation.w
            print('\n marker_base_x= ' + str(self.marker_base.x) + ' marker_base_y= ' + str(self.marker_base.y))



if __name__ == '__main__':
    

    '''rospy related content'''
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, ar_pose_marker_callback)
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , amcl_pose_callback)
    rospy.Subscriber('/marker_angle', Float32 , marker_angle_callback)
    rospy.Subscriber('/scan', LaserScan , scan_callback)
    pub = rospy.Publisher('servoing_cmd_vel', Twist)
    rospy.init_node('go_to_aruco')
    client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)

    align = AligningWithMarker()
    align.state_machine()
    
    rospy.spin()