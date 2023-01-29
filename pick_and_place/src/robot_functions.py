#!/usr/bin/env python
import math
from time import sleep
import numpy as np
import rospy
import actionlib

'''************ messages *********** '''

#subscribers
from ar_track_alvar_msgs.msg import AlvarMarkers         #ar_pose_marker
from geometry_msgs.msg import PoseWithCovarianceStamped  #amcl_pose
from std_msgs.msg import Float32                         #marker angle
from sensor_msgs.msg import LaserScan                    #scan

#action clients
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult

#publishers
from geometry_msgs.msg import Twist #servoing_cmd_vel
#head_controller/point_head_action/goal
from control_msgs.msg import PointHeadAction, PointHeadActionGoal, PointHeadActionFeedback, PointHeadActionResult, PointHeadGoal

#for states and events
from enum import Enum 

#transormation
import tf
import tf2_ros
from tf2_ros import TransformStamped
import tf2_geometry_msgs

'''initialize all golbal variables here'''
#  marker should contain all data of ar_marker_pose topic
marker = 0
# to publish to cmd_vel
vel = Twist()

#all data from amcl_pose topic
robot_pose = PoseWithCovarianceStamped()

# angle from marker_angle
angle = 2000

#A flag to start and stop updating marker_pose values continously by the callback
auto_marker_pose_update = False




global scan
scan = LaserScan()

class CommunicationChannels():

    def __init__(self):
        global marker

    def InitAllSubcribers(self):
        global cb
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , cb.amcl_pose_callback)
        rospy.Subscriber('/marker_angle', Float32 , cb.marker_angle_callback)
        rospy.Subscriber('/scan', LaserScan , cb.scan_callback)

    def InitAllActionClients(self):
        self.move_base_action_client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)

    def InitAllPublishers(self):
        self.pub = rospy.Publisher('servoing_cmd_vel', Twist)
        self.pub_point_head = rospy.Publisher('head_controller/point_head_action/goal', PointHeadActionGoal)



'''................................. this class handles all laser related functions ............................'''
class LaserModel(object):

    def __init__(self, scan_data, angle_min, angle_max, range_min, range_max):

        # here the basic settings of your laser are defined
        self.angle_min = angle_min
        self.angle_max = angle_max
        self.range_min = range_min
        self.range_max = range_max
        self.angle_inc = 0

        # some more member variables that we use during execution
        self.scan_data = scan_data
    '''
    Setter and getter methods for some member variables
    '''

    def set_angle_inc(self, angle_inc):
        self.angle_inc = angle_inc

    def get_angle_inc(self):
        return self.angle_inc

    def get_scan_length(self):
        return len(self.scan_data)

    '''
    TODO: calculate the angle increment
    '''

    def calc_angle_inc(self):
        angle_inc = (self.angle_max-self.angle_min)/ self.get_scan_length()
        return angle_inc

    '''
    TODO: port your code from previous exercise
    '''
    def calc_closest_point(self):
        mask_scan_data = np.ma.masked_equal(self.scan_data, 0.0, copy=False)
        minVal = mask_scan_data.min()
        return(minVal)

    def calc_index_of_closest_point(self):
        index1 = 0
        mask_scan_data = np.ma.masked_equal(self.scan_data, 0.0, copy=False)
        minVal = mask_scan_data.min()
        for i in range (0, self.get_scan_length()-1):
            if self.scan_data[i] == minVal:
                index1 = i


        return(index1)
    def get_index_of_angle(self, angle):
        pos = 0
        actual_angle = 0
        if self.angle_inc:
            while actual_angle + self.angle_min < angle:
                pos = pos + 1
                actual_angle = pos * self.angle_inc
            return pos
        
    def check_obstacle(self):
        # get positions of -30 anf 30
        min_angle = -30*math.pi/180
        max_angle = 30*math.pi/180
        obstacle = False
        pos_max = 0
        pos_min = 0
        pos_min = self.get_index_of_angle(min_angle)
        pos_max = self.get_index_of_angle(max_angle)
        # print('\n pos min= ' + str(pos_min) + ' pos max=' + str(pos_max))

        if self.scan_data and pos_max:
            for i in range(pos_min, pos_max):
                # print('\n value' + str(i) + '=' + str(self.scan_data[i]))
                if self.scan_data[i] < 0.7:
                    obstacle = True
            return obstacle
 
    # def check_obstacle(self):
    #     #-45 position
        


''' ....................................this class handles all robot movement related functions.......................'''
        
class RobotMovement(object):
    def __init__(self):
        global vel
        global comm

    def check_obstacle(self):
        global scan
        laser = LaserModel(scan.ranges, scan.angle_min, scan.angle_max, scan.range_min, scan.range_max )
        laser.set_angle_inc(scan.angle_increment)
        self.obstacle = laser.check_obstacle()

    def robot_forward(self):
        self.check_obstacle()
        if self.obstacle == False:
            vel.linear.x = 0.2
            vel.angular.z =0
            print('moving forward')
            comm.pub.publish(vel)
        else:
            self.robot_stop()
            print('obstacle')
        return self.obstacle

    def robot_stop(self):
        vel.linear.x = 0
        vel.angular.z =0
        print('stopping')
        comm.pub.publish(vel)

    def robot_turn_left(self, z):
        vel.angular.z = z
        vel.linear.x = 0
        # print('turning left')
        comm.pub.publish(vel)

    def robot_turn_left_fast(self):
        vel.angular.z = 0.8
        vel.linear.x = 0
        print('turning left fast')
        comm.pub.publish(vel)

    def robot_turn_right(self):
        vel.angular.z = -0.2
        vel.linear.x =0
        print('turning right')
        comm.pub.publish(vel)
    
    def robot_turn_right_fast(self):
        vel.angular.z = -0.6
        vel.linear.x =0
        print('turning right fast')
        comm.pub.publish(vel)       




'''................................. callback related functions....................................'''

class CallBack():
    def __init__(self):
        global marker

    def marker_angle_callback(self, angle1):
        global angle
        angle = angle1.data
        
        
    def actioncallback(self, values):
        global ResetTSC
        robot_moving_counter = 0
        ResetTSC = True

    #callback function for amcl_pose topic
    def amcl_pose_callback(self, Pose):
        global robot_pose
        robot_pose = Pose
        
    #callback function for ar_pose_marker topic
    def ar_pose_marker_callback(self, msg):
        global marker, look, auto_marker_pose_update
        marker = msg
        if auto_marker_pose_update == True:
            robot.update_all_markers()
        
    def scan_callback(self, msg):
        global scan
        scan = msg





'''................................. robot related functions....................................'''

class RobotFunctions():
    def __init__(self):
        global marker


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

        '''self.update_all_markers self.print_markers'''
        #use this array to store all positions of markers
        self.markers_pose = [None]*20
        #this needs to be done so that every element of array has a seperate address
        # if other object of pose() is passed to an element its adress gets passed ..
        # causing same adresses and same vales of different elements
        for i in range(0,20):
            self.markers_pose[i] = pose()

        '''update robot map values'''
        # for transforming robot frame into map frame to get robot location
        self.robot_robot = PoseWithCovarianceStamped().pose 


    ''' _____________ update related functions _________________'''

    def update_all_markers(self):
        global marker
        marker1 = marker  
        if marker1 != 0:
            for i in range(np.size(marker.markers)):    
                    id = marker1.markers[i].id 
                    self.markers_pose[id].x = marker1.markers[i].pose.pose.position.x
                    self.markers_pose[id].y = marker1.markers[i].pose.pose.position.y
                    self.markers_pose[id].z = marker1.markers[i].pose.pose.position.z
                    self.markers_pose[id].qx = marker1.markers[i].pose.pose.orientation.x             
                    self.markers_pose[id].qy = marker1.markers[i].pose.pose.orientation.y
                    self.markers_pose[id].qz = marker1.markers[i].pose.pose.orientation.z
                    self.markers_pose[id].qw = marker1.markers[i].pose.pose.orientation.w               

    def update_marker_map_values(self):
        global marker, robot_pose
        # The values of marker are updated by callback, so the no. of markers may get mismatched in middle of for loop causing issue
        #so we use a buffer variable
        marker1 = marker
        if marker1 != 0:
            
            for i in range(np.size(marker.markers)):
            # The position of id_ may shift so always verify if the pos matches with required id and 
            # then save all data of ar_marker_pose topic in the variables
                
                if marker1.markers[i].id == self.id_:
                    self.marker_id = marker1.markers[i].id
                    self.marker_map.x = marker1.markers[i].pose.pose.position.x
                    self.marker_map.y = marker1.markers[i].pose.pose.position.y
                    self.marker_map.z = marker1.markers[i].pose.pose.position.z
                    self.marker_map.qx = marker1.markers[i].pose.pose.orientation.x             
                    self.marker_map.qy = marker1.markers[i].pose.pose.orientation.y
                    self.marker_map.qz = marker1.markers[i].pose.pose.orientation.z
                    self.marker_map.qw = marker1.markers[i].pose.pose.orientation.w  
                    self.obj_pose = marker1.markers[i].pose # this variable is passed to update_marker_base_values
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

    def fast_update_robot_map_values(self):
        global robot_pose
        self.robot_map.x = robot_pose.pose.pose.position.x
        self.robot_map.y = robot_pose.pose.pose.position.y
        self.robot_map.z = robot_pose.pose.pose.position.z
        self.robot_map.qz = robot_pose.pose.pose.orientation.z
        self.robot_map.qw = robot_pose.pose.pose.orientation.w

    def update_robot_map_values(self):
        self.robot_robot.pose.position.x = 0
        self.robot_robot.pose.position.y = 0
        self.robot_robot.pose.position.z = 0
        self.robot_robot.pose.orientation.x = 0
        self.robot_robot.pose.orientation.y = 0
        self.robot_robot.pose.orientation.z = 0 
        self.robot_robot.pose.orientation.w = 1           

        listener = tf.TransformListener()
        try:
            listener.waitForTransform('/map', '/base_footprint', rospy.Time(0), rospy.Duration(5))
            (trans, rot) = listener.lookupTransform('/map', '/base_footprint', rospy.Time(0))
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
        intermidiate_robot =tf2_geometry_msgs.do_transform_pose(self.robot_robot,t)
        intermidiate_robot.header.frame_id = 'map' 

        self.robot_map.x = intermidiate_robot.pose.position.x
        self.robot_map.y = intermidiate_robot.pose.position.y
        self.robot_map.z =intermidiate_robot.pose.position.z
        self.robot_map.qz = intermidiate_robot.pose.orientation.z
        self.robot_map.qw = intermidiate_robot.pose.orientation.w
        # print ('x= ' + str(self.robot_map.x) + 'y= ' + str(self.robot_map.y) + 'qz=' + str(self.robot_map.qz) + 'qw=' + str(self.robot_map.qw) )


    ''' _____________ non update related functions _________________'''


    def calculate_robot_angle(self):
        self.fast_update_robot_map_values()
        #euler angle formula for ez
        self.robot_map_angle = math.atan((2*(self.robot_map.qw*self.robot_map.qz+self.robot_map.qy*self.robot_map.qx))/(1-2*(self.robot_map.qz**2+self.robot_map.qy**2)))
        self.robot_map_angle = math.degrees(self.robot_map_angle)
        # we get angles from -90 to +90
        # we need to check in which quadrant the angle lies to give it a value between 0 to 360
        # 1st quadrant = 0 to 90 ; qz = 0 to qz = 0.7071068 ; actual range = 0 to 90
        if 0.0 < self.robot_map_angle < 90.0 and 0.0 < self.robot_map.qz < 0.7071068:
            self.robot_map_angle = self.robot_map_angle

        # 2nd quadrant = -90 to 0 ; qz = 0.7071068 to 1 ; actual range = 90 to 180
        elif -90.0 < self.robot_map_angle < 0.0 and 0.7071068 < self.robot_map.qz < 1.0:
            self.robot_map_angle = (90.0 + self.robot_map_angle) + 90.0 

        # 3rd quadrant = 0 to 90 ; qz = else ; actual range = 180 to 270
        elif 0.0 < self.robot_map_angle < 90.0:
            self.robot_map_angle = self.robot_map_angle + 180.0

        # 4th quadrant = else ; actual range = 270 to 360
        else: 
            self.robot_map_angle = (90.0 + self.robot_map_angle) + 270.0
                    
    def move_base_client(self,goal_x,goal_y,goal_qz,goal_qw):
        global comm
        Goal = MoveBaseGoal()
        Goal.target_pose.header.frame_id = 'map'
        Goal.target_pose.pose.position.x = goal_x
        Goal.target_pose.pose.position.y = goal_y
        Goal.target_pose.pose.orientation.z = goal_qz
        Goal.target_pose.pose.orientation.w = goal_qw
        comm.move_base_action_client.send_goal(Goal, feedback_cb = actioncallback)       
        comm.move_base_action_client.wait_for_server()
        state_result = comm.move_base_action_client.get_state()

    def look_towards(self,x,y,z):
        global comm, goal_point_head
        goal_point_head.goal.target.point.x = x
        goal_point_head.goal.target.point.y = y 
        goal_point_head.goal.target.point.z = z
        goal_point_head.goal.pointing_frame  = 'xtion_rgb_optical_frame'
        goal_point_head.goal.target.header.frame_id = 'base_footprint'
        comm.pub_point_head.publish(goal_point_head) 
        rospy.sleep(0.1)
        comm.pub_point_head.publish(goal_point_head)

    def print_marker(self, id):
        # id=2000 indicates print them all
        if id == 2000:
            
            for i in range(np.size(self.markers_pose)):
                if self.markers_pose[i].x != 0:
                    marker_id = i
                    x = self.markers_pose[i].x
                    y = self.markers_pose[i].y
                    z = self.markers_pose[i].z
                    qx = self.markers_pose[i].qx
                    qy = self.markers_pose[i].qy
                    qz = self.markers_pose[i].qz
                    qw = self.markers_pose[i].qw
                    print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z='  
                    + str(z) + ' qx=' + str(qx)+ ' qy=' + str(qy)+ ' qz=' + str(qz) + ' qw=' 
                    + str(qw))
        else:
            for i in range(np.size(self.markers_pose)):
                if id  == i:
                    if self.markers_pose[i].x != 0:
                        marker_id = i
                        x = self.markers_pose[i].x
                        y = self.markers_pose[i].y
                        z = self.markers_pose[i].z
                        qx = self.markers_pose[i].qx
                        qy = self.markers_pose[i].qy
                        qz = self.markers_pose[i].qz
                        qw = self.markers_pose[i].qw
                        print('id='+ str(marker_id) +' x=' + str(x) + ' y=' + str(y) + ' z='  
                        + str(z) + ' qx=' + str(qx)+ ' qy=' + str(qy)+ ' qz=' + str(qz) + ' qw=' 
                        + str(qw))
                    else:
                        print('None')
   




if __name__ == '__main__':
    
    #objects of all classes are global for everyone to access
    cb = CallBack() 
    robot = RobotFunctions()
    comm = CommunicationChannels()
    '''rospy related content'''
    comm.InitAllSubcribers()
    comm.InitAllPublishers()
    comm.InitAllActionClients()
    rospy.init_node('robot_functions')
    
    goal_point_head = PointHeadActionGoal()
    
    robot.look_towards(1.0, 0.0 , 0.8 )
    rospy.spin()