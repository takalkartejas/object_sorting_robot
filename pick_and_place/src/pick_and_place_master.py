#!/usr/bin/env python

'''
Things to note:- 
1. master refers to pick_and_place_master.py in the comments
2. comments are made above or inline of the relavant code


'''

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
from pick_and_place.msg import PickPlaceAction, PickPlaceGoal, PickPlaceFeedback, PickPlaceActionGoal, PickPlaceResult
from control_msgs.msg import PointHeadAction, PointHeadActionGoal, PointHeadActionFeedback, PointHeadActionResult, PointHeadGoal

#publishers
from geometry_msgs.msg import Twist #servoing_cmd_vel

#to enumarate states and events in FSM
from enum import Enum 

#transormation
import tf
from tf2_ros import TransformStamped
import tf2_geometry_msgs

#for converting from map to base_footprint
from geometry_msgs.msg import PoseStamped

'''initialize all golbal variables here'''
#  marker should contain all data of ar_marker_pose topic
marker = 0
# to publish to cmd_vel
vel = Twist()

#all data from amcl_pose topic
robot_pose = PoseWithCovarianceStamped()

#A flag to start and stop updating marker_pose values continously by the callback
auto_marker_pose_update = False




global scan
scan = LaserScan()


''' ............................functions related to all communication protocols.......................'''
class CommunicationChannels():

    def __init__(self):
        global marker

    def InitAllSubcribers(self):
        global cb
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , cb.amcl_pose_callback)
        rospy.Subscriber('/scan', LaserScan , cb.scan_callback)
        rospy.Subscriber('/move_base/result', MoveBaseActionResult , cb.move_base_cb) #used to know when the robot is moving and when it is successfully reached

    def InitAllActionClients(self):
        self.move_base_action_client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        self.drive_to_table_action_client = actionlib.SimpleActionClient('/driveToTableServer', PickPlaceAction)
        self.drive_to_bin_action_client = actionlib.SimpleActionClient('/driveToBinServer', PickPlaceAction)
        self.grasp_action_client = actionlib.SimpleActionClient('/grasp_server', PickPlaceAction)
        self.drop_action_client = actionlib.SimpleActionClient('/drop_server', PickPlaceAction)

    def InitAllPublishers(self):
        self.pub = rospy.Publisher('servoing_cmd_vel', Twist, queue_size=5)
        self.pub_point_head = rospy.Publisher('head_controller/point_head_action/goal', PointHeadActionGoal, queue_size=5)



'''................................. callback related functions....................................'''
class CallBack():

    def __init__(self):
        global marker

        # the result comes from /move_base/result topic
        self.move_base_result = 0
        
    def move_base_action_callback(self, values):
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
        #if auto update flag is true then this callback will automatically ...
        #update the positions of markers in the robot.markers_pose variable
        if auto_marker_pose_update == True:
            robot.update_all_markers()
        
    def scan_callback(self, msg):
        global scan
        scan = msg

    # callback for move_base/result
    def move_base_cb(self, msg):
        self.move_base_result = msg.status.status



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

    def robot_forward(self, x):
        #check obstacle within the range of plus minus 30 degrees and 0.7m
        self.check_obstacle()
        if self.obstacle == False:
            vel.linear.x = x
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

    def robot_turn_right(self, z):
        vel.angular.z = -z
        vel.linear.x =0
        print('turning right')
        comm.pub.publish(vel)



'''................................. this class handles all robot related functions ............................'''
# None of these functions are states themselves, these funtions are called by the states to achieve the desired task
class RobotFunctions():

    def __init__(self):

        #define a datatype to store the postion and orientation 
        class pose():
                x = 0
                y = 0
                z = 0
                qx = 0
                qy = 0
                qz = 0
                qw = 0

        # a_b = position of 'a' wrt 'b'
        self.robot_map = pose()

        #use this array to store all positions of markers
        self.markers_pose = [None]*20

        # this needs to be done so that every element of array has a seperate address
        # if other object of class pose() is passed to an element its adress gets passed ..
        # causing same adresses and same values of different elements
        for i in range(0,20):
            self.markers_pose[i] = pose()

        # for transforming robot frame into map frame to get robot location
        self.robot_robot = PoseWithCovarianceStamped().pose  # used by update_robot_map_values_slow()

    ''' _____________ update related functions _________________'''

    def update_all_markers(self):
        #markers_pose contains position data of all markers, data is arranged in the array as per the id numbers
        global marker

        # the callback function may update the global variable marker while the for loop is running causing issues
        # to avoid this create a local variable of marker first 
        local_marker = marker  
        if local_marker != 0:
            for i in range(np.size(local_marker.markers)):    
                    id = local_marker.markers[i].id 
                    self.markers_pose[id].x = local_marker.markers[i].pose.pose.position.x
                    self.markers_pose[id].y = local_marker.markers[i].pose.pose.position.y
                    self.markers_pose[id].z = local_marker.markers[i].pose.pose.position.z
                    self.markers_pose[id].qx = local_marker.markers[i].pose.pose.orientation.x             
                    self.markers_pose[id].qy = local_marker.markers[i].pose.pose.orientation.y
                    self.markers_pose[id].qz = local_marker.markers[i].pose.pose.orientation.z
                    self.markers_pose[id].qw = local_marker.markers[i].pose.pose.orientation.w              
         
    # this function takes marker_pose in map frame as an input arg and returns the pose in base_footprint     
    def update_marker_base_value(self, marker_pos):
    
        obj_pose = PoseStamped()
        obj_pose.pose.position.x    = marker_pos.x 
        obj_pose.pose.position.y    = marker_pos.y 
        obj_pose.pose.position.z    = marker_pos.z 
        obj_pose.pose.orientation.x = marker_pos.qx 
        obj_pose.pose.orientation.y = marker_pos.qy 
        obj_pose.pose.orientation.z = marker_pos.qz
        obj_pose.pose.orientation.w = marker_pos.qw

        if obj_pose.pose.position.x == 0:
            sleep(0.1)
            print('unable to get obj_pose')
            return(marker_pos)

        else:
            # The following lines transform the pose to base footprint frame.
            listener = tf.TransformListener()
            try:
                listener.waitForTransform('/base_footprint', '/map', rospy.Time(0), rospy.Duration(10))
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
            obj_pose=tf2_geometry_msgs.do_transform_pose(obj_pose,t)
            obj_pose.header.frame_id = 'base_footprint'
            #print('\n obj_pose= ' + str(obj_pose))

            marker_pos.x = obj_pose.pose.position.x
            marker_pos.y = obj_pose.pose.position.y
            marker_pos.z = obj_pose.pose.position.z
            marker_pos.qx = obj_pose.pose.orientation.x           
            marker_pos.qy = obj_pose.pose.orientation.y
            marker_pos.qz = obj_pose.pose.orientation.z
            marker_pos.qw = obj_pose.pose.orientation.w

            return(marker_pos)

    #this funtion uses amcl_pose to get the robot position            
    def update_robot_map_values(self):
        global robot_pose
        self.robot_map.x = robot_pose.pose.pose.position.x
        self.robot_map.y = robot_pose.pose.pose.position.y
        self.robot_map.z = robot_pose.pose.pose.position.z
        self.robot_map.qz = robot_pose.pose.pose.orientation.z
        self.robot_map.qw = robot_pose.pose.pose.orientation.w


    ''' _____________ non update related functions _________________'''


    def calculate_robot_angle(self):

        #this function will update the self.robot_map variable
        self.update_robot_map_values_slow() 

        #euler angle formula for ez
        self.robot_map_angle = math.atan((2*(self.robot_map.qw*self.robot_map.qz+self.robot_map.qy*self.robot_map.qx))/(1-2*(self.robot_map.qz**2+self.robot_map.qy**2)))
        self.robot_map_angle = math.degrees(self.robot_map_angle)

        # we get angles from -90 to +90 after converting to degrees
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
                   
    # this funtion takes the target pose of as arguments and calls the move_base_action_servet to move to goal                
    def move_base_client(self,goal_x,goal_y,goal_qz,goal_qw):
        global comm
        Goal = MoveBaseGoal()
        Goal.target_pose.header.frame_id = 'map'
        Goal.target_pose.pose.position.x = goal_x
        Goal.target_pose.pose.position.y = goal_y
        Goal.target_pose.pose.orientation.z = goal_qz
        Goal.target_pose.pose.orientation.w = goal_qw
        comm.move_base_action_client.send_goal(Goal, feedback_cb = cb.move_base_action_callback)       
        comm.move_base_action_client.wait_for_server()
        
        self.state_result = comm.move_base_action_client.get_result()

    # this funtion takes the co-ordinates of the target point and look towards it
    # the time argument is passes to control the speed of head movement to avoid sudden movements
    def look_towards(self,x,y,z,time):
        global comm
        goal_point_head = PointHeadActionGoal()
        goal_point_head.goal.target.point.x = x
        goal_point_head.goal.target.point.y = y 
        goal_point_head.goal.target.point.z = z
        goal_point_head.goal.pointing_frame  = 'xtion_rgb_optical_frame'
        goal_point_head.goal.target.header.frame_id = 'base_footprint'
        goal_point_head.goal.min_duration=rospy.Duration(time)
        comm.pub_point_head.publish(goal_point_head) 

    # this funtion is used to print data of the marker whose id is passed
    # if data is not found it prints none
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


    #this function checks if a marker is visble to the robot
    # the markers 7 and 8 are checked by default no need to pass them as target_id
    def check_id_detection(self, target_id):
        global marker, id
        marker1 = marker  
        self.id7_detected = False  
        self.id8_detected = False
        self.target_id_detected = False       
        if marker1 != 0:
            for i in range(np.size(marker1.markers)):    
                    id = marker1.markers[i].id 
                    if id == 7:
                        self.id7_detected = True
                    elif id == 8:
                        self.id8_detected = True
                    elif id == target_id:
                        self.target_id_detected = True

    def hard_code_marker_positions(self):

        '''angles are not hard coded into marker_pose variable because we are not going to use quaternion angles'''
        #right marker of pick table
        self.markers_pose[7].x = 2.1922
        self.markers_pose[7].y = -0.7927
        self.markers_pose[7].z = 0.6708

        #left marker of pick table
        self.markers_pose[8].x = 1.542
        self.markers_pose[8].y = -0.8337
        self.markers_pose[8].z = 0.691

        self.table_angle = 90

        #pringles drop location
        self.markers_pose[5].x = 3.269
        self.markers_pose[5].y = -1.04
        self.markers_pose[5].z = 0.4723
        self.pringle_bin_angle = 40*math.pi/180

        #cans drop location
        self.markers_pose[6].x = -0.168354132679
        self.markers_pose[6].y = -2.77865477915
        self.markers_pose[6].z = 0.322488924302
        self.can_bin_angle = 215*math.pi/180

    def hard_code_marker_positions_simulation(self):
        '''angles are not hard coded into marker_pose variable because we are not going to use quaternion angles'''
        #right marker of pick table
        self.markers_pose[7].x = 0.1923
        self.markers_pose[7].y = 1.207
        self.markers_pose[7].z = 0.6708

        #left marker of pick table
        self.markers_pose[8].x = -0.458
        self.markers_pose[8].y = 1.166
        self.markers_pose[8].z = 0.691

        self.table_angle = 90*math.pi/180

        #pringles drop location
        self.markers_pose[5].x = 1.26
        self.markers_pose[5].y = 1.0
        self.markers_pose[5].z = 0.4723
        self.pringle_bin_angle = 30*math.pi/180

        #cans drop location
        self.markers_pose[6].x = -2.168
        self.markers_pose[6].y = -1.78
        self.markers_pose[6].z = 0.775
        self.can_bin_angle = 225*math.pi/180

    # calulate the postion of the robot to stand at the given distance infront of table
    def calculate_table_target_pos(self, dist):
        
        self.update_all_markers()
        # x at the center of the table
        table_target_x = (self.markers_pose[7].x + self.markers_pose[8].x)/2

        # y 0.7 meter ahead of the table 
        table_target_y = ((self.markers_pose[7].y + self.markers_pose[8].y)/2) - dist
        print('\nx= ' + str(table_target_x) + ' y= ' + str(table_target_y))
        return table_target_x, table_target_y

'''................................. state machine ....................................'''


class StateMachine():
    def __init__(self):
        
        global pap

        self.State = self.state.sInit
        self.Event = self.event.eNone
        self.previous_state = self.state.sInit

        #flags to ensure that the assignment or trasition occurs only ones per loop
        '''self.assign_function_to_state self.state_transition '''
        self.assign = True
        self.transit = True     
        
        # TCS used in FSM
        '''state_machine'''
        self.TimeSliceCounter = 0





    # This function calls the respective function of a state
    # for eg. if sInit state is active it calles init() function
    # every function returns an event 
    # self.assign flag is set to false which will prevent it from calling multiple functions in a single loop
    def assign_function_to_state(self,function, state):
        if self.State == state and self.assign == True:        
            self.Event = function()
            self.assign =False


    # next state will be selected by using previous state and event
    def state_transition(self,PrevState, event, NextState):
        if self.State == PrevState and self.Event == event and self.transit == True:
            self.State = NextState
            self.transit = False
            # it is important to know previous state in a situation where a ...
            # single state can be called by different states
            if PrevState != NextState:
                self.previous_state = PrevState   

    class event(Enum):
        eNone = 0
        eTargetReached = 1
        eTurn360 = 2
        eMoving = 3
        eLookDown = 4
        eDriveToTable = 5
        eDriveToBin = 6
        eFailed = 7

    class state(Enum):
        sInit = 0
        sDriveToTable = 1
        sTaskCompleted = 2
        sLook78 = 3
        sDecideMarker = 4
        sDriveToBin = 5
        sRemap = 6
        sGrasp = 7
        sDrop = 8

    def state_machine(self): 
        global look
        while not rospy.is_shutdown():
            self.TimeSliceCounter += 1

            #connect funtions and states here
            
            #the assign flag will be set to false once any one assign statement has been executed ...
            # to avoid repition of assignment in one loop
            self.assign = True
            self.transit = True
        
            '''assign_function_to_state(funtion, state)'''
            self.assign_function_to_state(pap.init, self.state.sInit)
            self.assign_function_to_state(pap.drive_to_table, self.state.sDriveToTable)
            self.assign_function_to_state(pap.task_completed, self.state.sTaskCompleted)
            # self.assign_function_to_state(pap.look_7_8, self.state.sLook78)
            self.assign_function_to_state(pap.remap, self.state.sRemap)
            self.assign_function_to_state(pap.drive_to_bin, self.state.sDriveToBin)
            self.assign_function_to_state(pap.decide_marker, self.state.sDecideMarker)
            self.assign_function_to_state(pap.grasp, self.state.sGrasp)
            self.assign_function_to_state(pap.drop, self.state.sDrop)
            #print current state and event
            print('\n MASTER: state= ' + str(self.State) + ' event= ' + str(self.Event))
          
            #define state transitions here
            '''state_transition(self,PrevState, event, NextState):'''
            #sinit
            self.state_transition(self.state.sInit, self.event.eNone, self.state.sInit)
            self.state_transition(self.state.sInit, self.event.eTargetReached, self.state.sRemap)

            #sDriveToTable
            self.state_transition(self.state.sDriveToTable, self.event.eNone, self.state.sDriveToTable)
            self.state_transition(self.state.sDriveToTable, self.event.eTargetReached, self.state.sDecideMarker)
            self.state_transition(self.state.sDriveToTable, self.event.eFailed, self.state.sRemap)

            # #sLook78
            # self.state_transition(self.state.sLook78, self.event.eNone, self.state.sLook78)
            # self.state_transition(self.state.sLook78, self.event.eMoving, self.state.sLook78)
            # self.state_transition(self.state.sLook78, self.event.eTargetReached, self.state.sDecideMarker )

            #sDecideMarker
            self.state_transition(self.state.sDecideMarker , self.event.eNone, self.state.sDecideMarker )
            self.state_transition(self.state.sDecideMarker , self.event.eFailed, self.state.sRemap)
            self.state_transition(self.state.sDecideMarker , self.event.eTargetReached, self.state.sGrasp) 


            #sGrasp
            self.state_transition(self.state.sGrasp , self.event.eTargetReached, self.state.sRemap) 
            self.state_transition(self.state.sGrasp , self.event.eFailed, self.state.sRemap)
         

            #sRemap          
            self.state_transition(self.state.sRemap, self.event.eNone, self.state.sRemap)
            self.state_transition(self.state.sRemap, self.event.eDriveToTable, self.state.sDriveToTable)
            self.state_transition(self.state.sRemap, self.event.eDriveToBin, self.state.sDriveToBin)

            #sDriveToBin
            self.state_transition(self.state.sDriveToBin, self.event.eNone, self.state.sDriveToBin)
            self.state_transition(self.state.sDriveToBin, self.event.eTargetReached, self.state.sDrop)

            #sDrop
            self.state_transition(self.state.sDrop , self.event.eTargetReached, self.state.sRemap) 
            self.state_transition(self.state.sDrop , self.event.eFailed, self.state.sRemap)
            sleep(1)



class PickAndPlace():
    def __init__(self):
        global vel
        global comm  
        global robot

        self.look_x =1.0
        self.look_y =0.0
        self.look_z =1.0 

        self.bin_goal = PickPlaceGoal()
        self.bin_goal.target_id = 5     
    
    def init(self):
        robot.hard_code_marker_positions()
        cb.move_base_result = 0
        rospy.sleep(4)
        return sm.event.eTargetReached
        
    def drive_to_table(self):
        goal =PickPlaceGoal()
        goal.target_id = 7
        comm.drive_to_table_action_client.send_goal(goal)
        comm.drive_to_table_action_client.wait_for_result()
        self.table_result = comm.drive_to_table_action_client.get_result()
        if self.table_result.final_state == 'failed':
            return sm.event.eFailed
        else:
            return sm.event.eTargetReached
    
    # def look_7_8(self):
    #     global auto_marker_pose_update
    #     auto_marker_pose_update = True
    #     robot.check_id_detection(9)
    #     robot.look_towards(self.look_x, self.look_y, self.look_z) 
    #     if robot.id7_detected == True and robot.id8_detected == True:
    #         auto_marker_pose_update = False   
    #         return sm.event.eTargetReached
        
    #     elif self.look_z < 0.2:
    #         self.look_x = 1.0
    #         self.look_y = 0.0
    #         self.look_z = 0.8
    #         return sm.event.eError

    #     elif robot.id7_detected == False  and robot.id8_detected == False:
    #         self.look_z -= 0.05
    #         return sm.event.eMoving
        
    #     elif robot.id8_detected == True:
    #         self.look_y -=0.05
    #         return sm.event.eMoving

    #     elif robot.id7_detected == True:
    #         self.look_y +=0.05
    #         return sm.event.eMoving

        
    def drive_to_bin(self):
        print('here')
        comm.drive_to_bin_action_client.send_goal_and_wait(self.bin_goal)
        return sm.event.eTargetReached
    
    def remap(self):
        robot.update_robot_map_values()
            
        x,y = robot.calculate_table_target_pos(1.3)
        angle = 0
        qw = math.cos(0.5*angle)
        qz = math.sin(0.5*angle)
        
        #move to home position
        print('turning 0 degrees')
        robot.move_base_client(x,y,qz,qw)       
        
        while cb.move_base_result  != 3:
            sleep(0.5)
        cb.move_base_result = 0
        angle = 90
        qw = math.cos(0.5*angle)
        qz = math.sin(0.5*angle)

        #move to home position
        print('turning 90 degrees')
        robot.move_base_client(x,y,qz,qw)  
        while cb.move_base_result  != 3:
            sleep(0.5)
        cb.move_base_result = 0

        angle = 180
        qw = math.cos(0.5*angle)
        qz = math.sin(0.5*angle)

        #move to home position
        print('turning 180 degrees')
        robot.move_base_client(x,y,qz,qw)  
        while cb.move_base_result  != 3:
            sleep(0.5)
        cb.move_base_result = 0
    
        angle = 270
        qw = math.cos(0.5*angle)
        qz = math.sin(0.5*angle)

        #move to home position
        print('turning 270 degrees')
        robot.move_base_client(x,y,qz,qw) 
        while cb.move_base_result  != 3:
            sleep(0.5)
        cb.move_base_result = 0


        if sm.previous_state == sm.state.sDrop:
            if sm.Event == sm.event.eTargetReached:
                return sm.event.eDriveToTable
            else:
                if self.bin_goal == 6:
                    angle = 0
                    qw = math.cos(0.5*angle)
                    qz = math.sin(0.5*angle)
                    x = 0.119
                    y = -2.024
                    #move to home position
                    print('going to marker 6 prepose')
                    robot.move_base_client(x,y,qz,qw) 
                    while cb.move_base_result  != 3:
                        sleep(0.5)
                    cb.move_base_result = 0
                return sm.event.eDriveToBin

        elif sm.previous_state == sm.state.sGrasp:
            print('grasped')
            if sm.Event == sm.event.eFailed:
                return sm.event.eDriveToTable
            else:
                if self.bin_goal == 6:
                    angle = 0
                    qw = math.cos(0.5*angle)
                    qz = math.sin(0.5*angle)
                    x = 0.119
                    y = -2.024
                    #move to home position
                    print('going to marker 6 prepose')
                    robot.move_base_client(x,y,qz,qw) 
                    while cb.move_base_result  != 3:
                        sleep(0.5)
                    cb.move_base_result = 0
                return sm.event.eDriveToBin
            
        elif sm.previous_state == sm.state.sDriveToBin or sm.previous_state == sm.state.sInit or sm.previous_state == sm.state.sDecideMarker:
            return sm.event.eDriveToTable

        elif sm.previous_state == sm.state.sDriveToTable:
            if sm.Event == sm.event.eFailed:
                return sm.event.eDriveToTable
            else:
                if self.bin_goal == 6:
                    angle = 0
                    qw = math.cos(0.5*angle)
                    qz = math.sin(0.5*angle)
                    x = 0.119
                    y = -2.024
                    #move to home position
                    print('going to marker 6 prepose')
                    robot.move_base_client(x,y,qz,qw) 
                    while cb.move_base_result  != 3:
                        sleep(0.5)
                    cb.move_base_result = 0
                return sm.event.eDriveToBin 


    def decide_marker(self):
        current_id = 1
        min_diag = 100
        self.selected_id = 0
        while current_id <= 4:
            robot.update_all_markers()
            robot.check_id_detection(current_id)
            if robot.target_id_detected:
                marker_base  = robot.update_marker_base_value(robot.markers_pose[current_id])
                x = marker_base.x
                y = marker_base.y
                diag = math.sqrt(x**2 + 7*y**2) 
                print('\n id= ' + str(current_id) + ' x= ' + str(x) + ' y= ' + str(y) + ' diag= ' + str(diag))
                if diag < min_diag:
                    min_diag =  diag
                    self.selected_id = current_id
                    self.bin_goal.target_id = 5
            current_id += 1
        current_id = 9
        while current_id <= 12:
            robot.update_all_markers()
            robot.check_id_detection(current_id)
            if robot.target_id_detected:
                marker_base  = robot.update_marker_base_value(robot.markers_pose[current_id])
                x = marker_base.x
                y = marker_base.y
                diag = math.sqrt(x**2 + 7*y**2)
                print('\n id= ' + str(current_id) + ' x= ' + str(x) + ' y= ' + str(y) + ' diag= ' + str(diag))
                if diag < min_diag:
                    min_diag =  diag
                    self.selected_id = current_id
                    self.bin_goal.target_id = 6
            current_id += 1

        print('\n selected ' + str(self.selected_id))
        if self.selected_id == 0:
            return sm.event.eFailed
        else:
            return sm.event.eTargetReached

    def grasp(self):
        goal = PickPlaceGoal()
        goal.target_id = self.selected_id
        comm.grasp_action_client.send_goal_and_wait(goal)
        comm.grasp_action_client.wait_for_result()
        self.grasp_result = comm.grasp_action_client.get_result()
        if self.grasp_result.final_state == 'failed':
            return sm.event.eFailed
        else:
            return sm.event.eTargetReached

    def drop(self):
        goal = PickPlaceGoal()
        comm.drop_action_client.send_goal(self.bin_goal)
        comm.drop_action_client.wait_for_result()
        self.drop_result = comm.drop_action_client.get_result()
        if self.drop_result.final_state == 'failed':
            return sm.event.eFailed
        else:
            return sm.event.eTargetReached        

    def task_completed(self):
        return sm.event.eTargetReached



if __name__ == '__main__':
    
    #objects of all classes are global for everyone to access
    cb = CallBack() 
    sm = StateMachine()  
    robot = RobotFunctions()
    comm = CommunicationChannels()
    pap = PickAndPlace()
    '''rospy related content'''
    comm.InitAllSubcribers()
    comm.InitAllPublishers()
    comm.InitAllActionClients()
    rospy.init_node('pick_and_place')
    
    # goal_point_head = PointHeadActionGoal()
    
    sm.state_machine()
    rospy.spin()