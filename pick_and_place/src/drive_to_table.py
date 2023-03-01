#!/usr/bin/env python

'''
Things to note:- 
1. master refers to pick_and_place_master.py in the comments
2. comments are made before or inline of the relavant code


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
from control_msgs.msg import PointHeadAction, PointHeadActionGoal, PointHeadActionFeedback, PointHeadActionResult, PointHeadGoal

#action servers
from pick_and_place.msg import PickPlaceAction, PickPlaceGoal, PickPlaceFeedback, PickPlaceActionGoal, PickPlaceResult

#publishers
from geometry_msgs.msg import Twist #servoing_cmd_vel


#to enumarate states and events in FSM
from enum import Enum 

#transormation
import tf
from tf2_ros import TransformStamped
import tf2_geometry_msgs


'''********** golbal variables *********'''

#  marker should contain all data of ar_marker_pose topic
marker = 0
# to publish to cmd_vel
vel = Twist()

#robot_pose stores data from amcl_pose topic
robot_pose = PoseWithCovarianceStamped()

#A flag to start or stop updating marker_pose values automatically using the callback
auto_marker_pose_update = False

global scan
scan = LaserScan()



''' ............................funtions related to all communication protocols.......................'''
class CommunicationChannels():

    def __init__(self):
        global marker

    def InitAllSubcribers(self):
        global cb
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , cb.amcl_pose_callback)
        rospy.Subscriber('/marker_angle', Float32 , cb.marker_angle_callback)
        rospy.Subscriber('/scan', LaserScan , cb.scan_callback)
        rospy.Subscriber('/move_base/result', MoveBaseActionResult , cb.move_base_cb)

    def InitAllActionClients(self):
        self.move_base_action_client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)

    def InitAllPublishers(self):
        self.pub = rospy.Publisher('servoing_cmd_vel', Twist, queue_size=5)
        self.pub_point_head = rospy.Publisher('head_controller/point_head_action/goal', PointHeadActionGoal, queue_size=5)
   
    def InitAllActionServers(self):
        global cb
        self.table_action_server = actionlib.SimpleActionServer("/driveToTableServer", PickPlaceAction, cb.drive_cb, auto_start = False)
        self.action_server_name = "/driveToTableServer"
        self.table_action_server.start()
        self.table_feedback = PickPlaceFeedback()
        self.table_result = PickPlaceResult()
        print('started driveToTableServer')




''' ......................................robot movement related functions..........................'''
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
    



'''................................. callback related functions........................................'''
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
        global marker, auto_marker_pose_update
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

    # /driveToTableServer callback, this callback will recieve data from client i.e. pick_and_place_master
    def drive_cb(self, msg):
        # the expected input is either 7 or 8, as in table marker ids
        if 6 < msg.target_id < 9:

            # the while loop inside the state machine runs when the flag is true ..
            # the loop will stop otherwise
            sm.state_machine_run = True

            #call the state machine
            sm.state_machine()

            # after the test machine completes its execution the result will be a string either 'failed' or 'success'
            # the set_succeeded function alows us to send this reult back to the client
            comm.table_action_server.set_succeeded(comm.table_result)
        
        # master will always send 7 number while calling action server so else condition will not arise
        # else condition is used for human errors when the action server is directly called trough terminal
        else:
            print('id out of range')
            comm.table_feedback.current_state = 'id out of range'
            comm.table_action_server.set_aborted(comm.table_feedback)            
        



'''................................. this class handles robot related functions ............................'''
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

    def update_robot_map_values_slow(self):
        # it is necessary to get accurate angle repeatedly,...
        #  this funtion is not using amcl_pose it is using transformation for that....
        #  Amcl pose updates for 10 degree angle rotation which is useless for aligning.
        # the processing takes time hence the funtion is slow

        #take a 0,0,0, co-ordinate in base_footprint and transform to map frame to get robot position
        self.robot_robot.pose.position.x = 0
        self.robot_robot.pose.position.y = 0
        self.robot_robot.pose.position.z = 0
        self.robot_robot.pose.orientation.x = 0
        self.robot_robot.pose.orientation.y = 0
        self.robot_robot.pose.orientation.z = 0 
        self.robot_robot.pose.orientation.w = 1           

        listener = tf.TransformListener()
        try:
            listener.waitForTransform('/map', '/base_footprint', rospy.Time(0), rospy.Duration(10))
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

    def turn_to_target(self, target_angle):

        #this function gets the current angle of the robot in map frame and stores in robot_map_angle
        robot.calculate_robot_angle()


        print('\n target= ' + str(target_angle) + ' angle = ' +  str(robot.robot_map_angle))
        #lower limit and upper limit
        # the robot will stop turning when it reaches the target angle +- limits
        ll = 3
        ul = 3
        # the following set of lines handles the sudden transition from 360 to 0,...
        #  the upper limit becomes x + 360 and lower limit x + 360 -15
        # the current angle is also x + 360 within 0 to 15
        if target_angle < ll:
            target_angle = target_angle + 360
            if robot.robot_map_angle <ll:
                current_angle = robot.robot_map_angle + 360
            else: 
                current_angle = robot.robot_map_angle
        else:
            current_angle = robot.robot_map_angle

        #implement pid type control(just proportional)
        error = abs(robot.robot_map_angle - current_angle)
        m = 0.3
        c = 0.2
        turning_speed = m* error +c

        # truncate the speeds above 1 to 1
        if turning_speed > 1:
            turning_speed = 1

        # check angle before turning
        if target_angle > current_angle:
            move.robot_turn_left(turning_speed)
            rospy.sleep(0.1)
            move.robot_turn_left(turning_speed)
            rospy.sleep(0.1)
                                          
        else:
            move.robot_turn_right(turning_speed) 
            rospy.sleep(0.1)   
            move.robot_turn_right(turning_speed) 
            rospy.sleep(0.1)

        rospy.sleep(0.1)

        if target_angle - ll < current_angle < target_angle + ul:
            return True
        else:
            return False




'''................................. this class handles all lidar data related functions ............................'''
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
                if self.scan_data[i] < 0.5:
                    obstacle = True
            return obstacle
 
    # def check_obstacle(self):
    #     #-45 position
        



'''............................................ state machine ...................................................'''
class StateMachine():
    def __init__(self):
        
        global drive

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

        self.state_machine_run = True


    def assign_function_to_state(self,function, state):
        if self.State == state and self.assign == True:        
            self.Event = function()
            self.assign =False

    def state_transition(self,PrevState, event, NextState):
        if self.State == PrevState and self.Event == event and self.transit == True:
            self.State = NextState
            self.transit = False

            #it is important to know previous state when a state can be called by different states
            if PrevState != NextState:
                self.previous_state = PrevState            

    class event(Enum):
        eNone = 0
        eTargetReached = 1
        eTurn360 = 2
        eMoving = 3
        eLook78 = 4
        eError = 5
        

    class state(Enum):
        sInit = 0
        sGoToHome = 1
        sTurnTo90 = 2
        sTaskCompleted = 3
        sLook78 = 4
        sTurnToTarget = 5
        sMoveToTarget = 6
        sTurnToTableCenter = 7
        sLookError = 8

    def state_machine(self): 
        
        while self.state_machine_run:
            self.TimeSliceCounter += 1

            #connect funtions and states here
            
            #the assign flag will be set to false once any one assign statement has been executed ...
            # to avoid repition of assignment in one loop
            self.assign = True
            self.transit = True
        
            '''assign_function_to_state(funtion, state)'''
            self.assign_function_to_state(drive.sInit, self.state.sInit)
            self.assign_function_to_state(drive.go_to_home, self.state.sGoToHome)
            self.assign_function_to_state(drive.task_completed, self.state.sTaskCompleted)
            self.assign_function_to_state(drive.turn_to_90, self.state.sTurnTo90)
            self.assign_function_to_state(drive.look_7_8, self.state.sLook78)
            # self.assign_function_to_state(drive.turn_to_target_pose, self.state.sTurnToTarget)
            # self.assign_function_to_state(drive.move_to_target, self.state.sMoveToTarget)
            # self.assign_function_to_state(drive.turn_to_table_center, self.state.sTurnToTableCenter)
            self.assign_function_to_state(drive.Look_error, self.state.sLookError)
            #print current state and event
            print('\n table: state= ' + str(self.State) + ' event= ' + str(self.Event))
          
            #define state transitions here
            '''state_transition(self,PrevState, event, NextState):'''
            #sinit
            self.state_transition(self.state.sInit, self.event.eNone, self.state.sInit)
            self.state_transition(self.state.sInit, self.event.eTargetReached, self.state.sGoToHome)

            #sGoToHome
            self.state_transition(self.state.sGoToHome, self.event.eNone, self.state.sGoToHome)
            self.state_transition(self.state.sGoToHome, self.event.eMoving, self.state.sGoToHome)
            self.state_transition(self.state.sGoToHome, self.event.eTargetReached, self.state.sTurnTo90)

            #sTurnTo90
            self.state_transition(self.state.sTurnTo90, self.event.eMoving, self.state.sTurnTo90)
            self.state_transition(self.state.sTurnTo90, self.event.eLook78, self.state.sLook78)
            self.state_transition(self.state.sTurnTo90, self.event.eTargetReached, self.state.sTaskCompleted)

            #sLook78
            self.state_transition(self.state.sLook78, self.event.eMoving, self.state.sLook78)
            self.state_transition(self.state.sLook78, self.event.eTargetReached, self.state.sTaskCompleted)
            self.state_transition(self.state.sLook78, self.event.eError, self.state.sLookError)

            # #sTurnToTarget

            # self.state_transition(self.state.sTurnToTarget, self.event.eMoving, self.state.sTurnToTarget)
            # self.state_transition(self.state.sTurnToTarget, self.event.eTargetReached, self.state.sMoveToTarget)

            # #sMoveToTarget
            # self.state_transition(self.state.sMoveToTarget, self.event.eMoving, self.state.sLook78)
            # self.state_transition(self.state.sMoveToTarget, self.event.eError, self.state.sLookError)
            # self.state_transition(self.state.sMoveToTarget, self.event.eTargetReached, self.state.sTurnToTableCenter)

            # #sTurnToTableCenter
            # self.state_transition(self.state.sTurnToTableCenter, self.event.eMoving, self.state.sTurnToTableCenter)
            # self.state_transition(self.state.sTurnToTableCenter, self.event.eTargetReached, self.state.sTaskCompleted)

            #sTaskCompleted
            self.state_transition(self.state.sTaskCompleted, self.event.eTargetReached, self.state.sTaskCompleted)

            #sLookError
            self.state_transition(self.state.sLookError, self.event.eTargetReached, self.state.sLookError)


            sleep(0.1)



'''............................................ Drive to target ...................................................'''
# these funtions are assigned to the states in FSM, the naming of the states and the corresponding funtions are same
class DriveToTarget():
    def __init__(self):
        global vel
        global comm  
        global robot

        self.look_x =1.0
        self.look_y =0.0
        self.look_z =0.8
        
    
    def sInit(self):
        # robot.look_towards(self.look_x,self.look_y,self.look_z, 2)
        robot.hard_code_marker_positions()
        cb.move_base_result = 0
        self.local_move_base_result = 0
        self.look_concern = 0
        return sm.event.eTargetReached
    
    def go_to_home(self):
        
        if self.local_move_base_result== 0:
            #home position value
            angle = math.pi/2
            x, y = robot.calculate_table_target_pos(0.7)
            x = x + 0.05
            qw = math.cos(0.5*angle)
            qz = math.sin(0.5*angle)

            #move to home position
            robot.move_base_client(x,y,qz,qw)
            self.local_move_base_result = cb.move_base_result
            return sm.event.eNone
        
        elif self.local_move_base_result == 3:
            cb.move_base_result = 0
            self.local_move_base_result = cb.move_base_result
            return sm.event.eTargetReached

        elif self.local_move_base_result  == 2:
            self.local_move_base_result = cb.move_base_result
            return sm.event.eMoving

        else:
            print('move base failed')
            self.local_move_base_result  = 0
            
            return sm.event.eNone

    def turn_to_90(self):

        self.target_angle = 87
        success = robot.turn_to_target(self.target_angle) 
        if success == True:
            if sm.previous_state == sm.state.sMoveToTarget:
                return sm.event.eTargetReached
            else:
                return sm.event.eLook78
        else:
            return sm.event.eMoving
        

    def look_7_8(self):
        robot.look_towards(self.look_x,self.look_y,self.look_z, 0.5)
        rospy.sleep(0.5)
        robot.update_all_markers()
        robot.check_id_detection(9)
        if robot.id7_detected == True and robot.id8_detected == True:
            return sm.event.eTargetReached
        
        else: 
            robot.look_towards(self.look_x, self.look_y, self.look_z, 0.4) 
            if self.look_z < 0.1:
                self.look_x = 1.0
                self.look_y = 0.0
                self.look_z = 0.9
                robot.look_towards(self.look_x, self.look_y, self.look_z, 1) 
                self.look_concern += 1

                if self.look_concern > 1:
                    return sm.event.eError
                else: 
                    return sm.event.eMoving

            elif robot.id7_detected == False  and robot.id8_detected == False:
                self.look_z -= 0.05
                return sm.event.eMoving
            
            elif robot.id8_detected == True:
                self.look_y -=0.05
                return sm.event.eMoving

            elif robot.id7_detected == True:
                self.look_y +=0.05
                return sm.event.eMoving
        
           

    # def turn_to_target_pose(self):

    #     if sm.Event == sm.event.eTargetReached:
    #         self.targetx, self.targety = robot.calculate_table_target_pos(0.7)
    #         self.target_angle = robot.calulate_angle_of_point(self.targetx, self.targety)

    #     # assign the target_angle in the function calling this function
    #     success = robot.turn_to_target(self.target_angle)
    #     if success == True:
    #         return sm.event.eTargetReached
    #     else:
    #         return sm.event.eMoving
    
    # def move_to_target(self):
    #     robot.update_robot_map_values()

    #     #upper and lower limits
    #     ul = 0.15
    #     ll = 0.15
        
    #     #extreme limits
    #     xl = 0.3
    #     yl = 0.2

    #     if self.targetx + ul >  robot.robot_map.x > self.targetx - ll and self.targety + ul >  robot.robot_map.y > self.targety - ll:
    #         return sm.event.eTargetReached
       
    #     elif self.targetx + xl < robot.robot_map.x or self.targetx - xl > robot.robot_map.x or self.targety + yl < robot.robot_map.y:
    #         return sm.event.eError
        
    #     else:
    #         move.robot_forward(0.2)
    #         return sm.event.eMoving


    # def turn_to_table_center(self):
    #     if sm.Event == sm.event.eTargetReached:
    #         self.targetx, self.targety = robot.calculate_table_target_pos(0.0)
    #         self.target_angle = robot.calulate_angle_of_point(self.targetx, self.targety)

    #     # assign the target_angle in the function calling this function
    #     success = robot.turn_to_target(self.target_angle)
    #     if success == True:
    #         return sm.event.eTargetReached
    #     else:
    #         return sm.event.eMoving       


    def task_completed(self):
        sm.state_machine_run = False
        sm.State = sm.state.sInit
        sm.Event = sm.event.eNone
        sm.previous_state = sm.state.sInit   
        comm.table_result.final_state = 'success'
        return sm.event.eNone

    def Look_error(self):
        sm.state_machine_run = False
        sm.State = sm.state.sInit
        sm.Event = sm.event.eNone
        sm.previous_state = sm.state.sInit  
        comm.table_result.final_state = 'failed'      
        return sm.event.eNone

if __name__ == '__main__':
    
    #objects of all classes are made global 
    cb = CallBack() 
    sm = StateMachine()  
    robot = RobotFunctions()
    comm = CommunicationChannels()
    drive = DriveToTarget()
    move = RobotMovement()

    '''rospy related content'''

    rospy.init_node('drive_to_table')  
    comm.InitAllSubcribers()
    comm.InitAllPublishers()
    comm.InitAllActionClients()
    comm.InitAllActionServers()

    # note that the action server is also initialized in the rospy related content ...
    # the server will handle the further process

    rospy.spin()