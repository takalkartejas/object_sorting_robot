#!/usr/bin/env python
import math
from time import sleep
import numpy as np
import rospy
from ar_track_alvar_msgs.msg import AlvarMarkers
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PoseWithCovarianceStamped  #messege for cmd_vel topic
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult
import actionlib
import math
from std_msgs.msg import Float32
from enum import Enum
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

''' this class handels all laser related functions'''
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
        


''' this class handles all robot movement related functions'''
        
class RobotMovement(object):
    def __init__(self):
        global vel
        global pub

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
            pub.publish(vel)
        else:
            self.robot_stop()
            print('obstacle')
        return self.obstacle

    def robot_stop(self):
        vel.linear.x = 0
        vel.angular.z =0
        print('stopping')
        pub.publish(vel)

    def robot_turn_left(self):
        vel.angular.z = 0.2
        vel.linear.x = 0
        print('turning left')
        pub.publish(vel)

    def robot_turn_left_fast(self):
        vel.angular.z = 0.8
        vel.linear.x = 0
        print('turning left fast')
        pub.publish(vel)

    def robot_turn_right(self):
        vel.angular.z = -0.2
        vel.linear.x =0
        print('turning right')
        pub.publish(vel)
    
    def robot_turn_right_fast(self):
        vel.angular.z = -0.6
        vel.linear.x =0
        print('turning right fast')
        pub.publish(vel)       

'''calback functions'''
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
    
def scan_callback(msg):
    global scan
    scan = msg


class AligningWithMarker():

    '''robot related functions'''
    # This function will update the global values of the decided markers
    # it is called in a callback function and not the superloop 
    def __init__(self):
        global marker
        self.id_ = 0
        #flags
        self.start_incr_robot_moving_counter = False
        self.align_using_movebase = True
        self.face_towards_marker2 = False
        #counters
        self.faced_marker_period = 3
        self.one_meter_period = 5
        self.robot_moving_period = 5
        self.TimeSliceCounter = 0
        #for state machine
        self.State = self.state.sInit
        self.Event = self.event.eNone
        #marker
        self.marker_id = 0

        #To know what state has called face_towards_marker
        self.face_towards_marker_no = 0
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
            

    def init(self):
        global marker
        if marker:   
            if np.size(marker.markers) > 0 : 
                return self.event.eMarkerDetected
            else:     
                return self.event.eMarkerNotDetected
        else:
            return self.event.eMarkerNotDetected    
                    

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

    #user will decide which marker to follow amongst all identified markers
    def decide_marker(self):
        global marker
        marker_id = []
        # if muliple markers are present then ask which marker to follow
        if marker:
            if np.size(marker.markers) > 1:
                print('following markers are identified')
                #i in range of no. of markers
                for i in range(np.size(marker.markers)): 
                    marker_id += [marker.markers[i].id]
                    print('id:' + str(marker_id[i]) )
                print('enter which marker id to follow (int):')
                self.id_ = int(input())
                print('following marker id:- ' + str(self.id_))
                return self.event.eFollowingMarker
                
            # if only 1 marker follow it
            elif np.size(marker.markers) == 1:
                self.id_ = marker.markers[0].id
                print('following marker id:- ' + str(self.id_))
                return self.event.eFollowingMarker
            else:
                return self.event.eMarkerNotDetected
        else:
            return self.event.eMarkerNotDetected

    # this function will make the robot face the marker
    def face_towards_marker(self):
        global marker
        # we need base value of y
        self.update_marker_base_values()    
            
        if np.size(marker.markers) == 0 :
            print('marker_not_deteceted')
        #object of the class Robot movement
        move = RobotMovement()

        

        if self.TimeSliceCounter % self.faced_marker_period == 0:
            # this conditions are to understand which state is callling this state
            if self.face_towards_marker_no == 1:
                return self.event.eFacedTowardsMaker1
            if self.face_towards_marker_no == 2:
                return self.event.eFacedTowardsMaker2
            if self.face_towards_marker_no == 3:
                return self.event.eFacedTowardsMaker3                    
            else:
                return self.event.eFacedTowardsMaker4
        #face towards the aruco marker
        elif self.marker_base.y > 0.3:
            move.robot_turn_left_fast()
            return self.event.eMoving
        elif self.marker_base.y > 0.05:
            move.robot_turn_left()
            return self.event.eMoving
        elif self.marker_base.y < -0.3:
            move.robot_turn_right_fast()
            return self.event.eMoving
        elif self.marker_base.y < -0.05:
            move.robot_turn_right()
            return self.event.eMoving

        else:
            move.robot_stop()
            return self.event.eStopped
        

    def move_robot_to_1m(self):
        self.update_marker_base_values()
        # this linear eqn. is dervied using regression by manully find the values 
        #actual_x = 0.8122*x + 0.006213 
        actual_x = self.marker_base.x
        target_x = 1
        move = RobotMovement()

        if self.TimeSliceCounter % self.one_meter_period == 0:
            return self.event.eReached1m
            
        elif actual_x > target_x:
            obstacle = move.robot_forward()
            return self.event.eMoving
        else:
            obstacle = move.robot_stop()
            return self.event.eStopped


    def align_robot_movbase(self):
        
        global ResetTSC, angle
        # reset timer if feedback is recieved from the actionserver
        if ResetTSC == True:
            self.TimeSliceCounter = 0
            ResetTSC = False      

        #if it is first time 
        if self.Event == self.event.eAlignUsingMoveBase or self.Event == self.event.eFacedTowardsMaker1:
            if angle == 2000:
                return self.event.eAlignUsingMoveBase
            else:    
                target_x, target_y, z, w = self.calculate_target()
                self.move_base_client(target_x, target_y, z,w)
                return self.event.eMoving
        elif self.TimeSliceCounter < self.robot_moving_period:
            return self.event.eMoving
        else:
            return self.event.eTargetReached
        
                    
    def move_base_client(self,goal_x,goal_y,goal_qz,goal_qw):
        global client
        Goal = MoveBaseGoal()
        Goal.target_pose.header.frame_id = 'map'
        Goal.target_pose.pose.position.x = goal_x
        Goal.target_pose.pose.position.y = goal_y
        Goal.target_pose.pose.orientation.z = goal_qz
        Goal.target_pose.pose.orientation.w = goal_qw
        client.send_goal(Goal, feedback_cb = actioncallback)       
        client.wait_for_server()
        state_result = client.get_state()


    def calculate_target(self):
        self.update_robot_map_values()
        self.update_marker_map_values()
        global angle
        #marker_x = 0.8122*x + 0.006213
        marker_angle = angle
        # find the angle with respect to x axis of map and marker center
        print('angle1=' + str(marker_angle))
        if marker_angle < 0:
            marker_angle = 90.0 + marker_angle
        elif marker_angle > 0:
            marker_angle = 90 - marker_angle
        
        #this marker shows angles only between 0 to 180 even if it is fliped other way, this is to compensate
        if self.robot_map.x + self.robot_map.y > self.marker_map.x + self.marker_map.y:
            marker_angle = marker_angle + 180
            print('marker_angle=' + str(marker_angle))

        print('angle2=' + str(marker_angle))
        marker_angle = math.pi*marker_angle/ 180
        
        target_x_wrt_marker = -1.5
        target_y_wrt_marker = 0
       
        
        target_wrt_marker = [target_x_wrt_marker, target_y_wrt_marker]
        
        # convert the reference frame to map using rotation and translation
        cos_theta = math.cos(marker_angle)
        sin_theta = math.sin(marker_angle)
        rot = [[cos_theta, -sin_theta],[sin_theta, cos_theta]]
        target = np.dot(rot,target_wrt_marker) + [self.marker_map.x, self.marker_map.y]
        target_x = target[0]
        target_y =target[1]

        w = math.cos(0.5*marker_angle)
        z = math.sin(0.5*marker_angle)
        print('target=' + str(target))
        #print('\n marker_angle ='+ str(angle))
        #print('target=' + str(target))        
        return target_x, target_y, z, w


    def calculate_robot_angle(self):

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


    def calculate_robot_wrt_marker(self):
        self.update_robot_map_values()
        self.update_marker_map_values()
        global angle
        #marker_x = 0.8122*x + 0.006213
        marker_angle = angle
        # find the angle with respect to x axis of map and marker center
        
        if marker_angle < 0:
            marker_angle = 90.0 + marker_angle
        elif marker_angle > 0:
            marker_angle = 90 - marker_angle
        
        #this marker shows angles only between 0 to 180 even if it is fliped other way, this is to compensate
        if self.robot_map.x + self.robot_map.y > self.marker_map.x + self.marker_map.y:
            marker_angle = marker_angle + 180

        self.calculate_robot_angle()
        self.marker_robot_angle = marker_angle  - self.robot_map_angle 
        print('\n marker_robot_angle1=' + str(self.marker_robot_angle))

        if self.marker_robot_angle > 90 or self.marker_robot_angle < -90:
            self.marker_robot_angle = 360 + self.marker_robot_angle
        
        print('\n marker_robot_angle2=' + str(self.marker_robot_angle))
       

    def robot_reached(self):
        return self.event.eTargetReached


    def align_robot_CMDvel(self):
        global angle
        if angle != 2000:
            self.calculate_robot_wrt_marker()
            
            

            if self.marker_robot_angle > 10:
                self.target_angle = self.robot_map_angle - 90
                if self.target_angle < 0:
                    self.target_angle = self.target_angle + 360
                return self.event.eTurnRight

            elif self.marker_robot_angle < -10:
                self.target_angle = self.robot_map_angle + 90
                if self.target_angle > 360:
                    self.target_angle = self.target_angle - 360
                return self.event.eTurnLeft

            else: 
                return self.event.eTargetReached
        else:
            return self.event.eAngleNotFound


    def turn_right_90(self):
        move = RobotMovement()
        self.update_robot_map_values()
        self.calculate_robot_angle()
        print( '\n target = ' + str(self.target_angle) + ' angle= ' + str(self.robot_map_angle))
        # if self.robot_map.qw < 0:
        #     self.robot_map_angle = 120 - self.robot_map_angle + 240
        if self.robot_map_angle > self.target_angle + 15 or self.robot_map_angle < self.target_angle - 15:
            move.robot_turn_right_fast()
            return self.event.eMoving
        elif self.robot_map_angle > self.target_angle + 3 or self.robot_map_angle < self.target_angle - 3:
            move.robot_turn_right()
            return self.event.eMoving
        else:
            move.robot_stop()
            return self.event.eTargetReached


    def turn_left_90(self):
        move = RobotMovement()
        self.update_robot_map_values()
        self.calculate_robot_angle()
        
        print( '\n target = ' + str(self.target_angle) + ' angle= ' + str(self.robot_map_angle) + ' qz =' + str(self.robot_map.qz))

        if self.robot_map_angle > self.target_angle + 15 or self.robot_map_angle < self.target_angle - 15:
            move.robot_turn_left_fast()
            return self.event.eMoving
        elif self.robot_map_angle > self.target_angle + 3 or self.robot_map_angle < self.target_angle - 3:
            move.robot_turn_left()
            return self.event.eMoving
        else:
            move.robot_stop()
            return self.event.eTargetReached


    def move_to_centeraxis(self):
        self.calculate_robot_wrt_marker()
        move = RobotMovement()
        obstacle = move.robot_forward()
        sleep(3)
        obstacle = move.robot_forward()
        sleep(3)
        obstacle  = move.robot_stop()
        return self.event.eStopped

    class event(Enum):
        eNone = 0
        eMarkerNotDetected = 1
        eMarkerDetected = 2
        eFollowingMarker = 3
        eStopped = 4
        eMoving = 5
        eTargetReached = 6
        eFacedTowardsMaker1 = 7
        eFacedTowardsMaker2 = 8
        eFacedTowardsMaker3 = 9
        eFacedTowardsMaker4 = 10
        eAlignUsingMoveBase = 11
        eAlignUsingCMDvel = 12
        eReached1m = 13
        eAngleNotFound = 14
        eTurnRight = 15
        eTurnLeft = 16

    class state(Enum):
        sInit = 0
        sDecide_marker = 1
        sRun_update_global_values = 2
        sface_towards_marker = 3
        sMove_robot_to_1m =4
        sGet_angle = 5
        sMove_robot_movebase = 6
        sAlign_robot_movebase = 7
        sRobot_reached = 8
        sAlign_robot_CMDvel = 9
        sTurn_right_90 = 10
        sTurn_left_90 = 11
        sMove_to_centeraxis = 12

    def state_machine(self):
        while(True):
            self.TimeSliceCounter += 1
            
            if self.State == self.state.sInit:        
                self.Event = self.init()
            elif self.State == self.state.sDecide_marker:
                self.Event = self.decide_marker()
            elif self.State == self.state.sface_towards_marker:
                self. Event = self.face_towards_marker()
            elif self.State == self.state.sMove_robot_to_1m:
                self.Event = self.move_robot_to_1m()
            elif self.State == self.state.sAlign_robot_movebase:
                self.Event = self.align_robot_movbase()   
            elif self.State == self.state.sAlign_robot_CMDvel:
                self.Event = self.align_robot_CMDvel()                 
            elif self.State == self.state.sRobot_reached:
                self.Event = self.robot_reached() 
            elif self.State == self.state.sTurn_left_90:
                self.Event = self.turn_left_90() 
            elif self.State == self.state.sTurn_right_90:
                self.Event = self.turn_right_90()      
            elif self.State == self.state.sMove_to_centeraxis:
                self.Event = self.move_to_centeraxis()                         
            # else:
            #     State = init()

            print('\n state= ' + str(self.State) + ' event= ' + str(self.Event))
            #state transitions
            if self.State == self.state.sInit and self.Event == self.event.eMarkerNotDetected:
                self.State = self.state.sInit
            elif self.State == self.state.sInit and self.Event == self.event.eMarkerDetected:
                self.State = self.state.sDecide_marker 
                self.face_towards_marker_no = 1 
                self.TimeSliceCounter = 0
                

            elif self.State == self.state.sDecide_marker and self.Event == self.event.eMarkerNotDetected:
                self.State = self.state.sInit       
            elif self.State == self.state.sDecide_marker and self.Event == self.event.eFollowingMarker:
                self.State = self.state.sface_towards_marker    
                self.TimeSliceCounter = 0
            

            elif self.State == self.state.sface_towards_marker and self.Event == self.event.eMoving:
                self.State = self.state.sface_towards_marker
                self.TimeSliceCounter = 0
            elif self.State == self.state.sface_towards_marker and self.Event == self.event.eFacedTowardsMaker1:
                self.State = self.state.sAlign_robot_movebase
                self.TimeSliceCounter = 0
            elif self.State == self.state.sface_towards_marker and self.Event == self.event.eFacedTowardsMaker2:
                self.State = self.state.sAlign_robot_CMDvel
                self.TimeSliceCounter = 0
            elif self.State == self.state.sface_towards_marker and self.Event == self.event.eFacedTowardsMaker3:
                self.State = self.state.sRobot_reached
                self.TimeSliceCounter = 0

            elif self.State == self.state.sAlign_robot_movebase and self.Event == self.event.eAlignUsingMoveBase:
                self.State = self.state.sAlign_robot_movebase
                self.TimeSliceCounter = 0            
            elif self.State == self.state.sAlign_robot_movebase and self.Event == self.event.eMoving:
                self.State = self.state.sAlign_robot_movebase
            elif self.State == self.state.sAlign_robot_movebase and self.Event == self.event.eTargetReached:
                self.State = self.state.sface_towards_marker
                self.face_towards_marker_no = 2
                self.TimeSliceCounter = 0            


            elif self.State == self.state.sAlign_robot_CMDvel and self.Event == self.event.eTurnRight:
                self.State = self.state.sTurn_right_90
            elif self.State == self.state.sAlign_robot_CMDvel and self.Event == self.event.eTurnLeft:
                self.State = self.state.sTurn_left_90
            elif self.State == self.state.sAlign_robot_CMDvel and self.Event == self.event.eTargetReached:
                self.State = self.state.sMove_robot_to_1m
                self.TimeSliceCounter = 0                               


            elif self.State == self.state.sTurn_right_90 and self.Event == self.event.eMoving:
                self.State = self.state.sTurn_right_90
            elif self.State == self.state.sTurn_right_90 and self.Event == self.event.eTargetReached:
                self.State = self.state.sMove_to_centeraxis                


            elif self.State == self.state.sTurn_left_90 and self.Event == self.event.eMoving:
                self.State = self.state.sTurn_left_90
            elif self.State == self.state.sTurn_left_90 and self.Event == self.event.eTargetReached:
                self.State = self.state.sMove_to_centeraxis


            elif self.State == self.state.sMove_to_centeraxis and self.Event == self.event.eStopped:
                self.State = self.state.sface_towards_marker
                self.face_towards_marker_no = 2
                self.TimeSliceCounter = 0            

            

            elif self.State == self.state.sMove_robot_to_1m and self.Event == self.event.eMoving:
                self.State = self.state.sMove_robot_to_1m
                self.TimeSliceCounter = 0
            elif self.State == self.state.sMove_robot_to_1m and self.Event == self.event.eReached1m:
                self.State = self.state.sface_towards_marker
                self.face_towards_marker_no = 3
                self.TimeSliceCounter = 0
            sleep(1)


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