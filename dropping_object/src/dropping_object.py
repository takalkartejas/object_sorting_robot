#!/usr/bin/env python

'''
Things to note:- 
1. master refers to pick_and_place_master.py in the comments
2. comments are made above or inline of the relavant code

'''

import rospy
import actionlib
import numpy as np
from time import sleep
import actionlib


#move_it related Functions
from moveit_commander import RobotCommander, PlanningSceneInterface

#to enumarate states and events in FSM
from enum import Enum

'''********** messages *********'''

#subscribers
from ar_track_alvar_msgs.msg import AlvarMarkers #ar_pose_marker
from actionlib_msgs.msg import GoalStatusArray #move_group/status
from geometry_msgs.msg import PoseWithCovarianceStamped  #messege for cmd_vel topic

#publishers
from geometry_msgs.msg import PoseStamped, Point32
from std_msgs.msg import String

#action server
from pick_and_place.msg import PickPlaceAction, PickPlaceGoal, PickPlaceResult, PickPlaceFeedback #use of same grasp_server

#action_clients
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal, MoveBaseActionFeedback, MoveBaseActionGoal, MoveBaseActionResult
from moveit_msgs.msg import MoveItErrorCodes
from control_msgs.msg import PointHeadActionGoal
from play_motion_msgs.msg import PlayMotionAction, PlayMotionGoal

# transformation messages
import tf
from tf2_ros import TransformStamped
from tf.transformations import euler_from_quaternion, quaternion_from_euler
import tf2_geometry_msgs

#for converting from map to base_footprint
from geometry_msgs.msg import PoseStamped


'''**************** global variables ***************'''
feedback_flag = False
marker = AlvarMarkers()


''' ............................funtions related to all communication protocols.......................'''

class CommunicationChannels():


    def __init__(self):
        global marker

    def InitAllSubcribers(self):
        global cb
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)
        rospy.Subscriber('/move_group/status', GoalStatusArray, cb.moveit_callback)  #used to know the status of moveit 

    def InitAllActionServers(self):
        global cb
        self.drop_action_server = actionlib.SimpleActionServer("/drop_server", PickPlaceAction, cb.drop_action_callback, auto_start = False)
        self.action_server_name = "drop_server"
        self.drop_action_server.start()
        self.drop_feedback = PickPlaceFeedback()
        self.drop_result = PickPlaceResult()
        print('started droppingserver')

    def InitAllPublishers(self):
        self.pub_point_head = rospy.Publisher('head_controller/point_head_action/goal', PointHeadActionGoal, queue_size=10)


'''................................... callback related functions.......................................'''

class callback():

    def __init__(self):
        self.id = 2000   #Random ID
    
    def ar_pose_marker_callback(self, msg):
        global marker 
        marker = msg

    def feedback_callback(self, feedback):
        global feedback_flag
        print(feedback)
        feedback_flag = True

    def drop_action_callback(self, msg):
        global pross, comm
        self.target_id = msg.target_id
        if self.target_id == 5 or self.target_id == 6 :
            sm.State = sm.state.sInit
            self.Event = sm.event.eNone
            sm.state_machine_run = True
            sm.state_machine()
            comm.drop_action_server.set_succeeded(comm.drop_result)    
         
        else:
            print('id out of range')
            comm.drop_feedback.current_state = 'id out of range'
            comm.drop_action_server.set_aborted(True)

    #callback function for moveit status
    def moveit_callback(self,msg):
        if np.size(msg.status_list) !=0:
            last_value =  np.size(msg.status_list) -1
            self.moveit_status = msg.status_list[last_value].status
        

        
'''................................. robot related funcions ....................................'''


#This class consists of all common Robot related functions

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

    def transform_to_base_footprint(self, obj_pose):
        # The following lines transform the pose to base footprint frame.
        listener = tf.TransformListener()
        try:
            listener.waitForTransform('/base_footprint', '/map', rospy.Time(0), rospy.Duration(2))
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
        obj_pose.header.frame_id = "/base_footprint"
        return obj_pose
        #print('\n obj_pose= ' + str(obj_pose))

    def marker_map_values(self):
        global marker
        local_marker = marker
        if local_marker != 0:
            for i in range(np.size(local_marker.markers)):
            # The position of id_ may shift so always verify if the pos matches with required id and 
            # then save all data of ar_marker_pose topic in the variables

                if local_marker.markers[i].header.frame_id == "/map":
                    print('\n converting to base footprint')
                    local_marker.markers[i].pose = self.transform_to_base_footprint(local_marker.markers[i].pose)   

                    self.x = local_marker.markers[i].pose.pose.position.x
                    self.y = local_marker.markers[i].pose.pose.position.y
                    self.z = local_marker.markers[i].pose.pose.position.z

                    print(self.x, self.y, self.z)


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

    def check_id_detection(self, target_id):
        global marker, id
        marker1 = marker  
        self.target_id_detected = False       
        if marker1 != 0:
            for i in range(np.size(marker.markers)):    
                    id = marker1.markers[i].id 
                    if id == target_id:
                        self.target_id_detected = True
    

         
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
        rospy.sleep(0.2)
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

''' ......................................Functions related to Dropping.............................'''

class DropObject():

    def __init__(self):
        global marker
        self.robot = RobotCommander()
        self.arm = self.robot.get_group('arm_torso')
        self.gripper = self.robot.get_group('gripper')
        
    #Initializes the state machine by setting the default position of the robot head
    def init(self):                     
        global marker, robot, cb
        self.look_z = 0.8
        self.look_x = 1
        self.look_y = 0
        self.scene = PlanningSceneInterface()
        self.scene.remove_world_object()

        robot.look_towards(self.look_x, self.look_y, self.look_z, 1)
        print('success')
       
        return sm.event.eMap

    #Function for creating the Octomap by moving the head in left and right directions
    def OctoMap(self):
        global robot
        self.success = False
        self.scene = PlanningSceneInterface()
        self.scene.remove_world_object()
        for i in range(0,10):
            self.scene.remove_attached_object()
            rospy.sleep(0.1)

        robot.look_towards(1, -1, 0.3, 3)
        rospy.sleep(3)
        robot.look_towards(1, -1, 0.9, 3)
        rospy.sleep(3)
        robot.look_towards(1, 0, 0.9, 3)
        rospy.sleep(3)
        robot.look_towards(1, 1, 0.9, 3)
        rospy.sleep(3)
        robot.look_towards(1, 1, 0.3, 3)
        rospy.sleep(3)
        robot.look_towards(1, 0, 0.3, 3)
        rospy.sleep(3)
        self.success = True

        return sm.event.eTargetReached

    #Function for moving the robot head for viewing the target marker
    def LookTarget(self):
        global robot, marker
        
        robot.print_marker(cb.target_id)

        robot.check_id_detection(cb.target_id)
        
        print(robot.target_id_detected)
        if robot.target_id_detected == True:
            robot.update_all_markers()
            return sm.event.eMove
        else:
            self.look_z -= 0.05

        robot.look_towards(1, 0, self.look_z, 0.5)

        if self.look_z < 0.1:
            return sm.event.eFailed
        else:
            return sm.event.eNone  

    #Function for setting the pose of the arm

    def move_to(self):
        
        self.status = None
    
        print (robot.markers_pose[cb.target_id].x, robot.markers_pose[cb.target_id].y, robot.markers_pose[cb.target_id].z)
        x = robot.markers_pose[cb.target_id].x - 0.1
        y = robot.markers_pose[cb.target_id].y
        z = robot.markers_pose[cb.target_id].z + 0.3
        

        roll = 1.57
        pitch = 0
        yaw = 0
        self.arm.set_start_state_to_current_state()
        target = PoseStamped()
        target.header.frame_id = '/map'
        target.header.stamp = rospy.Time.now()
        target.pose.position.x = x 
        target.pose.position.y = y
        target.pose.position.z = z
        qut = quaternion_from_euler(roll, pitch ,yaw)


        target.pose.orientation.x = qut[0]
        target.pose.orientation.y = qut[1]
        target.pose.orientation.z = qut[2]
        target.pose.orientation.w = qut[3]

        self.arm.set_pose_target(target)
        self.arm.go(wait=True)
        rospy.sleep(2)
        if cb.moveit_status == 4:
            return sm.event.eFailed
        else:
            return sm.event.eDrop

    #Function for opening the gripper

    def Open_Gripper(self):
        self.Open = False
        play_axcli = actionlib.SimpleActionClient('/play_motion', PlayMotionAction)
        play_axcli.wait_for_server()
        play_goal = PlayMotionGoal()
        play_goal.motion_name = 'open_gripper'
        play_axcli.send_goal(play_goal)
        play_axcli.wait_for_result()

        print('Object Dropped')
        self.Open = True
        rospy.sleep(0.3)

        if self.Open == False:
            return sm.event.eNone
        else:
            return sm.event.eOpen
    
    #Function for returning the arm to Home Position
    def Home_Position(self):
        print('Moving to Home Position')
        play_axcli = actionlib.SimpleActionClient('/play_motion', PlayMotionAction)
        play_axcli.wait_for_server()
        play_goal = PlayMotionGoal()
        play_goal.motion_name = 'home'
        play_axcli.send_goal(play_goal)
        play_axcli.wait_for_result()

        robot.look_towards(1, 0, 1.2, 0.5)

        return sm.event.eTargetReached

    # return the result as 'success' to master if the robot drops the object successfully in the bin
    # reset all the states to default
    def task_completed(self):
        sm.state_machine_run = False
        sm.State = sm.state.sInit
        sm.Event = sm.event.eNone
        comm.drop_result.final_state = 'success'    
        sm.state_machine_run = False   
        return sm.event.eNone

    #return failed result to the master
    
    def task_failed(self):
        sm.state_machine_run = False
        sm.State = sm.state.sInit
        sm.Event = sm.event.eNone
        comm.drop_result.final_state = 'failed'    
        sm.state_machine_run = False   
        return sm.event.eNone        


'''......................................... state machine .............................................'''

class StateMachine():
    def __init__(self):

        self.State = self.state.sInit
        self.Event = self.event.eNone

        #flags to ensure that the assignment or trasition occurs only ones per loop
        '''self.assign_function_to_state self.state_transition '''
        self.assign = True
        self.transit = True     
        
        # TCS used in FSM
        '''state_machine'''
        self.TimeSliceCounter = 0

        self.state_machine_run = False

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

    class event(Enum):
        eNone = 0
        eMap = 1
        eTargetReached = 2
        eMove = 3
        eDrop = 4
        eOpen = 5
        eFailed = 6

    class state(Enum):
        sInit = 0
        sOctoMap = 1
        sLookTarget = 2
        smove_to = 3
        sOpen_Gripper = 4
        sHome_Position = 5
        sTaskCompleted = 6
        sTaskFailed = 7



    def state_machine(self): 
        
        while self.state_machine_run:

            self.TimeSliceCounter += 1
            #connect funtions and states here
                
            #the assign flag will be set to false once any one assign statement has been executed ...
            # to avoid repition of assignment in one loop
             # Same for transit flag - to avoid multiple transitions
            self.assign = True
            self.transit = True
            
            '''assign_function_to_state(funtion, state)'''
            self.assign_function_to_state(do.init, self.state.sInit)
            self.assign_function_to_state(do.OctoMap, self.state.sOctoMap)
            self.assign_function_to_state(do.LookTarget, self.state.sLookTarget)
            self.assign_function_to_state(do.move_to, self.state.smove_to)
            self.assign_function_to_state(do.Open_Gripper, self.state.sOpen_Gripper)
            self.assign_function_to_state(do.Home_Position, self.state.sHome_Position)
            self.assign_function_to_state(do.task_completed, self.state.sTaskCompleted)
            self.assign_function_to_state(do.task_failed, self.state.sTaskFailed)   
    
            #print current state and event
            print('\n drop: state= ' + str(self.State) + ' event= ' + str(self.Event))
            
            #define state transitions here

            
            '''state_transition(self,PrevState, event, NextState):'''
            #sinit
            self.state_transition(self.state.sInit, self.event.eNone, self.state.sInit)
            self.state_transition(self.state.sInit, self.event.eMap, self.state.sOctoMap)

            #sOctoMap,
            self.state_transition(self.state.sOctoMap, self.event.eNone, self.state.sOctoMap)
            self.state_transition(self.state.sOctoMap, self.event.eTargetReached, self.state.sLookTarget)
            
            #sLookTarget
            self.state_transition(self.state.sLookTarget, self.event.eNone, self.state.sLookTarget)
            self.state_transition(self.state.sLookTarget, self.event.eMove, self.state.smove_to)
            self.state_transition(self.state.sLookTarget, self.event.eFailed, self.state.sTaskFailed)

            #smove_to
            self.state_transition(self.state.smove_to, self.event.eNone, self.state.smove_to)
            self.state_transition(self.state.smove_to, self.event.eDrop, self.state.sOpen_Gripper)
            self.state_transition(self.state.smove_to, self.event.eFailed, self.state.sTaskFailed)

            #sOpen_Gripper,
            self.state_transition(self.state.sOpen_Gripper, self.event.eNone, self.state.sOpen_Gripper)
            self.state_transition(self.state.sOpen_Gripper, self.event.eOpen, self.state.sHome_Position)
            
            #
            self.state_transition(self.state.sHome_Position, self.event.eTargetReached, self.state.sTaskCompleted)
            

            sleep(1)


if __name__ == '__main__':

    rospy.init_node('dropping_object')

    marker = None
    goal_point_head = PointHeadActionGoal()

    comm = CommunicationChannels()
    cb   = callback()
    pross = ProcessData()
    do = DropObject()
    sm = StateMachine()
    robot = RobotFunctions()
    
    comm.InitAllPublishers()
    comm.InitAllSubcribers()
    comm.InitAllActionServers()

    #sm.state_machine()
    

    rospy.spin()
