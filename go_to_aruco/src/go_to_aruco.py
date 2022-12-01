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
    angle = angle1

    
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
            
        
        # if only 1 marker follow it
        else:
            id_ = msg1.markers[0].id
            print('following marker id:- ' + str(id_))
            

# this function will make the robot face the marker
def face_the_marker():
    global y, faced_marker_counter, run_face_the_marker, run_move_robot_movebase
    
        #object of the class Robot movement
    move = RobotMovement()
    #face towards the aruco marker
    if y > 0.05:
        move.robot_turn_left()

    elif y < -0.05:
        move.robot_turn_right()

    else:
        move.robot_stop()
        faced_marker_counter += 1

    if faced_marker_counter % 10 == 0:
        print('face_marker_counter exceeded')
        faced_marker_counter = 1
        run_face_the_marker = False
            

# this function will move the robot initially approximately 1m from the marker
def move_robot_movebase():
    
    global rob_qw, rob_qz, rob_x, rob_y, x, moved_to_1m, goal_x, goal_y
    # here the robot is already facing the marker
    # give it the position 1 m away in the direction it is looking at
    
    move_dist = x - 1.5 # 1m away from the robot
    
    angle = 2*math.acos(rob_qw)
    goal_x = math.cos(angle)*move_dist + rob_x
    goal_y = math.sin(angle)*move_dist + rob_y
    print('goalx=' + str(rob_x), 'goaly=' + str(rob_y))
    Goal = MoveBaseGoal()
    Goal.target_pose.header.frame_id = 'map'
    Goal.target_pose.pose.position.x = goal_x
    Goal.target_pose.pose.position.y = goal_y
    Goal.target_pose.pose.orientation.z = rob_qz
    Goal.target_pose.pose.orientation.w = rob_qw
    client.send_goal(Goal, feedback_cb = actioncallback)
   
    

def move_robot_1m():
    global one_meter_counter, run_move_robot_1m, x
    # this linear eqn. is dervied using regression by manully find the values 
    actual_x = 0.8122*x + 0.006213 
    target_x = 1
    move = RobotMovement()

    if actual_x > target_x:
        move.robot_forward()
        print('moving forward')
    else:
        move.robot_stop()

    if one_meter_counter % 10 == 0:
        print('one_meter_counter exceeded')
        one_meter_counter = 1
        run_move_robot_1m = False
        
def align_robot():
    global angle, x

    


'''flags and counters'''
#flags
run_decide_marker = True
run_face_the_marker = False 
run_move_robot_movebase = True
run_move_robot_1m = False
start_incr_robot_moving_counter = False

#counters
faced_marker_counter = 1
robot_moving_counter = 1
one_meter_counter = 1

if __name__ == '__main__':
    

    '''rospy related content'''
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, ar_pose_marker_callback)
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped , amcl_pose_callback)
    rospy.Subscriber('/marker_angle', Float32 , marker_angle_callback)
    pub = rospy.Publisher('servoing_cmd_vel', Twist)
    rospy.init_node('go_to_aruco')
    client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
    client.wait_for_server()
    state_result = client.get_state()


    while(True):
        #print('state result=' + str(state_result))
        #print('angle=' + str(angle))
        #is there any data in messege?
        if msg1:
            print(robot_moving_counter)
            # are any markers detected?
            if np.size(msg1.markers) > 0 :
                
                
                
                #decide which marker to follow
                if run_decide_marker == True:
                    decide_marker()
                    run_decide_marker = False
                    run_face_the_marker = True
               
               # rotate robot to face towards marker
                elif run_face_the_marker == True: 
                    face_the_marker()
                    robot_moving_counter = 0
                    start_incr_robot_moving_counter = False


                elif run_move_robot_movebase == True and x > 1.5:
                    print ('\n im here')
                    move_robot_movebase()
                    run_move_robot_movebase =False
                    start_incr_robot_moving_counter = True
                    

                #check if robot has stoped and then start turning
                elif robot_moving_counter > 10:
                    print('robot moving counter exceeded, turning')
                    run_face_the_marker = True
                    run_move_robot_1m = True
                    
                else:
                    print('procastinating \n')

                if run_move_robot_1m == True and run_face_the_marker == False:
                    move_robot_1m()
                if start_incr_robot_moving_counter == True:
                    robot_moving_counter += 1               

            else:
                print('markers not detected \n')
            
        else:
            print('markers not detected \n')
        sleep(1)

 
    rospy.spin()