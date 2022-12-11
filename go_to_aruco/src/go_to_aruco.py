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

'''initialize all golbal variables here'''
# msg1 should contain all data of ar_marker_pose topic
msg1 = 0
# to publish to cmd_vel
vel = Twist()
# all data of ar_marker_pose topic
x = 0
y = 0
z = 0
qx = 0
qy = 0
qz = 0
qw = 0
marker_id = 0

# the decided id
id_ = 0

#all data from amcl_pose topic
rob_x = 0
rob_y = 0
rob_z = 0
rob_qz = 0
rob_qw = 0
goal_y = 0
goal_x = 0

# angle from marker_angle
angle = 2000

TimeSliceCounter = 0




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

''' this class handles all robot movement related functions'''
class RobotMovement(object):
    def __init__(self):
        global vel
        global pub

    def robot_forward(self):
        vel.linear.x = 0.1
        vel.angular.z =0
        pub.publish(vel)

    def robot_stop(self):
        vel.linear.x = 0
        vel.angular.z =0
        print('stopping')
        pub.publish(vel)

    def robot_turn_left(self):
        vel.angular.z = 0.1
        vel.linear.x = 0
        print('turning left')
        pub.publish(vel)

    def robot_turn_right(self):
        vel.angular.z = -0.1
        vel.linear.x =0
        print('turning right')
        pub.publish(vel)


'''calback functions'''
def marker_angle_callback(angle1):
    global angle
    angle = angle1.data

    
def actioncallback(values):
    global robot_moving_counter
    robot_moving_counter = 0
    
#callback function for amcl_pose topic
def amcl_pose_callback(Pose):
    global rob_x, rob_y, rob_z, rob_qz, rob_qw
    rob_x = Pose.pose.pose.position.x
    rob_y = Pose.pose.pose.position.y
    rob_z = Pose.pose.pose.position.z
    rob_qz = Pose.pose.pose.orientation.z
    rob_qw = Pose.pose.pose.orientation.w


#callback function for ar_pose_marker topic
def ar_pose_marker_callback(msg):
    global msg1 
    msg1 = msg
    
    if run_decide_marker == False:
        update_global_values()






'''robot related functions'''
# This function will update the global values of the decided markers
# it is called in a callback function and not the superloop 

def init():
    global msg1, event
    if msg1:   
        if np.size(msg1.markers) > 0 : 
            return event.eMarkerDetected
        else:     
            return event.eMarkerNotDetected
    else:
        return event.eMarkerNotDetected    
                   
def update_global_values():
    global x, y, z, qx, qy, qz, qw, marker_id, id_, msg1 

    for i in range(np.size(msg1.markers)):
    # The position of id_ may shift so always verify if the pos matches with required id and 
    # then save the data in the variables
        if msg1.markers[i].id == id_:
            marker_id = msg1.markers[i].id
            x = msg1.markers[i].pose.pose.position.x
            y = msg1.markers[i].pose.pose.position.y
            z = msg1.markers[i].pose.pose.position.z
            qx = msg1.markers[i].pose.pose.orientation.x             
            qy = msg1.markers[i].pose.pose.orientation.y
            qz = msg1.markers[i].pose.pose.orientation.z
            qw = msg1.markers[i].pose.pose.orientation.w  


#user will decide which marker to follow amongst all identified markers
def decide_marker():
    global marker_decided
    global msg1
    global id_
    marker_id = []
    global event
    # if muliple markers are present then ask which marker to follow
    if msg1:
        if np.size(msg1.markers) > 1:
            print('following markers are identified')
            #i in range of no. of markers
            for i in range(np.size(msg1.markers)): 
                marker_id += [msg1.markers[i].id]
                print('id:' + str(marker_id[i]) )
            print('enter which marker id to follow (int):')
            id_ = int(input())
            print('following marker id:- ' + str(id_))
            return event.eFollowingMarker
            
        # if only 1 marker follow it
        elif np.size(msg1.markers) == 1:
            id_ = msg1.markers[0].id
            print('following marker id:- ' + str(id_))
            return event.eFollowingMarker
        else:
            return event.eMarkerNotDetected
    else:
        return event.eMarkerNotDetected

# this function will make the robot face the marker
def face_towards_marker():
    global y, faced_marker_period, face_towards_marker2, msg1, TimeSliceCounter, event

        #object of the class Robot movement
    if np.size(msg1.markers) > 0 :
        move = RobotMovement()
        #face towards the aruco marker
        if TimeSliceCounter % faced_marker_period == 0:
            if face_towards_marker2:
                return event.eFacedTowardaMaker2
            else:
                return event.eFacedTowardaMaker1
        
        elif y > 0.05:
            move.robot_turn_left()
            return event.eMoving
        elif y < -0.05:
            move.robot_turn_right()
            return event.eMoving

        else:
            move.robot_stop()
            return event.eStopped
    else:
         return event.eMarkerNotDetected

def move_robot_to_1m():
    global one_meter_period, run_move_robot_1m, x, run_align_robot, run_face_the_marker, event, TimeSliceCounter 
    # this linear eqn. is dervied using regression by manully find the values 
    #actual_x = 0.8122*x + 0.006213 
    actual_x = x
    target_x = 1
    move = RobotMovement()

    if TimeSliceCounter % one_meter_period == 0:
        return event.eReached1m
        
    elif actual_x > target_x:
        move.robot_forward()
        return event.eMoving
    else:
        move.robot_stop()
        return event.eStopped


        
        
  
# this function will move the robot initially approximately 1m from the marker
def move_robot_movebase():
    
    global rob_qw, rob_qz, rob_x, rob_y, x, moved_to_1m, goal_x, goal_y
    # here the robot is already facing the marker
    # give it the position 1 m away in the direction it is looking at
    
    move_dist = x - 1.5 # 1.5m away from the robot
    
    angle = 2*math.acos(rob_qw)
    goal_x = math.cos(angle)*move_dist + rob_x
    goal_y = math.sin(angle)*move_dist + rob_y
    print('goalx=' + str(goal_x), 'goaly=' + str(goal_y))
    move_base_client(goal_x, goal_y, rob_qz, rob_qw)
   
    

      
def align_robot():
    global angle, x, rob_x, rob_y, rob_qw, rob_qz, align_using_movebase
    global start_incr_robot_moving_counter,robot_moving_counter,run_align_robot
    marker_angle = math.pi*angle/ 180
    marker_x = 0.8122*x + 0.006213
    move = RobotMovement()
    print(angle)
    if angle == 2000.0:
        print('error finding angle')
    elif marker_angle == 0:
        print('already aligned')
        run_align_robot = False
    else:
        cos_marker = math.cos(marker_angle)
        sin_marker = math.sin(marker_angle)
        ref_x = marker_x - 1.2*cos_marker
        ref_y = 1.2*sin_marker
        ref = [ref_x, ref_y]
        
        rob_angle = 2*math.acos(rob_qw)
        
        cos_theta = math.cos(rob_angle)
        sin_theta = math.sin(rob_angle)
        rot = [[cos_theta, -sin_theta],[sin_theta, cos_theta]]
        target = np.dot(rot,ref) + [rob_x, rob_y]
        target_y =target[1]
        target_x = target[0]
        w = math.cos(-0.5*marker_angle)
        z = math.sin(-0.5*marker_angle)
        print('target=' + str(target))
        #print('\n marker_angle ='+ str(angle))
        #print('target=' + str(target))
        if align_using_movebase == True:
            move_base_client(target_x, target_y, z,w)
            align_using_movebase = False
            run_align_robot = False
            start_incr_robot_moving_counter = True
                  

                
   

def move_base_client(goal_x,goal_y,goal_qz,goal_qw):
    
    Goal = MoveBaseGoal()
    Goal.target_pose.header.frame_id = 'map'
    Goal.target_pose.pose.position.x = goal_x
    Goal.target_pose.pose.position.y = goal_y
    Goal.target_pose.pose.orientation.z = goal_qz
    Goal.target_pose.pose.orientation.w = goal_qw
    client.send_goal(Goal, feedback_cb = actioncallback)       

class event(Enum):
    eNone = 0
    eMarkerNotDetected = 1
    eMarkerDetected = 2
    eFollowingMarker = 3
    eStopped = 4
    eMoving = 5
    eTargetReached = 6
    eFacedTowardaMaker1 = 7
    eFacedTowardaMaker2 = 8
    eReached1m = 9

class state(Enum):
    sInit = 0
    sDecide_marker = 1
    sRun_update_global_values = 2
    sface_towards_marker = 3
    sMove_robot_to_1m =4
    sGet_angle = 5
    sMove_robot_movebase = 6

State = state.sInit

def state_machine():
    global TimeSliceCounter
    TimeSliceCounter += 1
    global face_towards_marker2
    global state, State
   
    
    if State == state.sInit:        
        Event = init()
    elif State == state.sDecide_marker:
        Event = decide_marker()
    elif State == state.sface_towards_marker:
        Event = face_towards_marker()
    elif State == state.sMove_robot_to_1m:
        Event = move_robot_to_1m()
    # elif State == state.sMove_robot_movebase:
    #     State = move_robot_movebase()    
    # else:
    #     State = init()
    if not event:
        Event = event.eNone
        
    print('\n state= ' + str(State) + ' event= ' + str(Event))
    global event
    #state transitions
    if State == state.sInit and Event == event.eMarkerNotDetected:
        State = state.sInit
    elif State == state.sInit and Event == event.eMarkerDetected:
        State = state.sDecide_marker  
        TimeSliceCounter = 0

    elif State == state.sDecide_marker and Event == event.eMarkerNotDetected:
        State = state.sInit       
    elif State == state.sDecide_marker and Event == event.eFollowingMarker:
        State = state.sface_towards_marker      
        TimeSliceCounter = 0
    
    elif State == state.sface_towards_marker and Event == event.eMoving:
        State = state.sface_towards_marker
        TimeSliceCounter = 0
    elif State == state.sface_towards_marker and Event == event.eFacedTowardaMaker1:
        State = state.sMove_robot_to_1m
        TimeSliceCounter = 0

    elif State == state.sface_towards_marker and Event == event.eFacedTowardaMaker2:
        State = state.sMove_robot_movebase
        TimeSliceCounter = 0

    elif State == state.sMove_robot_to_1m and Event == event.eMoving:
        State = state.sMove_robot_to_1m
        TimeSliceCounter = 0
    elif State == state.sMove_robot_to_1m and Event == event.eReached1m:
        State = state.sface_towards_marker
        face_towards_marker2 = True
        TimeSliceCounter = 0

'''flags and counters'''
#flags
run_decide_marker = True
run_face_the_marker = False 
run_move_robot_movebase = True
run_move_robot_1m = False
start_incr_robot_moving_counter = False
run_align_robot = False
align_using_movebase = True
face_towards_marker2 = False
#counters
faced_marker_period = 5
robot_moving_period = 5
one_meter_period = 5

if __name__ == '__main__':
    

    '''rospy related content'''
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, ar_pose_marker_callback)
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , amcl_pose_callback)
    rospy.Subscriber('/marker_angle', Float32 , marker_angle_callback)
    pub = rospy.Publisher('servoing_cmd_vel', Twist)
    rospy.init_node('go_to_aruco')
    #client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
    #client.wait_for_server()
    #state_result = client.get_state()


    while(True):
        #print('hello')
        state_machine()
        #print('state result=' + str(state_result))
        #print('angle=' + str(angle))
        #is there any data in messege?
        # if msg1:
            
        #     print(robot_moving_counter)
        #     # are any markers detected?
        #     if np.size(msg1.markers) > 0 :
                
                
        #         #decide which marker to follow
        #         if run_decide_marker == True:
        #             decide_marker()
        #             run_decide_marker = False
        #             run_face_the_marker = True
               
        #        # rotate robot to face towards marker
        #         elif run_face_the_marker == True: 
        #             face_the_marker()
        #             robot_moving_counter = 0
        #             start_incr_robot_moving_counter = False


        #         elif run_move_robot_movebase == True:
        #             if x > 1.5:  
        #                 print('im here')
        #                 move_robot_movebase()
        #                 run_move_robot_movebase =False
        #                 start_incr_robot_moving_counter = True
        #             else:
        #                 print('im there')
        #                 run_move_robot_movebase =False
        #                 run_move_robot_1m = True
                    

        #         #check if robot has stoped and then start turning
        #         elif robot_moving_counter > 10:
        #             print('robot moving counter exceeded, turning')
        #             run_face_the_marker = True
        #             run_move_robot_1m = True

        #         elif run_move_robot_1m == True:
        #             move_robot_1m()

        #         # elif run_align_robot == True:
        #         #     align_robot()
                    
        #         else:
        #             print('procastinating \n')             

        #     else:
        #         print('markers not detected \n')
            
        # else:
        #     print('markers not detected \n')
        # if start_incr_robot_moving_counter == True:
        #     robot_moving_counter += 1  
        sleep(1)

 
    rospy.spin()