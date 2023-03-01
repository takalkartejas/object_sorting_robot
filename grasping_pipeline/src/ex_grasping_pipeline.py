#!/usr/bin/env python

'''
Things to note:- 
1. master refers to pick_and_place_master.py in the comments
2. comments are made above or inline of the relavant code
'''

import rospy
import actionlib
import numpy as np
# from std_srvs import int
from time import sleep

'''********** message *********'''
#Action client
from flexbe_msgs.msg import BehaviorExecutionAction, BehaviorExecutionActionGoal, BehaviorExecutionActionFeedback

#subscriber
from ar_track_alvar_msgs.msg import AlvarMarkers #ar_pose_marker

#publisher
from grasping_pipeline_msgs.msg import GraspingPipelineTrigger   #grasping pipeline goal

#action server
from grasping_pipeline.msg import graspAction, graspGoal, graspResult, graspFeedback #grasp_server

#used to send grasping pipline goal in array form
from geometry_msgs.msg import PoseStamped, Point32
from std_msgs.msg import String

#used in rotate_90
from tf.transformations import euler_from_quaternion, quaternion_from_euler

# transformation messages
import tf
from tf2_ros import TransformStamped
import tf2_geometry_msgs



'''**************** global variables ***************'''
feedback_flag = False
marker = AlvarMarkers()

''' ............................funtions related to all communication protocols.......................'''

class CommunicationChannels():

    def __init__(self):
        self.flexbe_goal = BehaviorExecutionActionGoal()
    
    def InitAllActionClients(self):
        self.flexbe_client = actionlib.SimpleActionClient('/flexbe/execute_behavior', BehaviorExecutionAction)
        self.flexbe_client.wait_for_server()
        self.flexbe_goal.goal.behavior_name = 'grasping_blackbox'

    def InitAllSubcribers(self):
        rospy.Subscriber('/flexbe/execute_behavior/feedback', BehaviorExecutionActionFeedback, cb.feedback_callback )
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)

    def InitAllPublishers(self):
        self.grasp_trigger_pub = rospy.Publisher('/grasping_pipeline_goal', GraspingPipelineTrigger, queue_size=10)

    def InitAllActionServers(self):
        global cb
        self.grasp_action_server = actionlib.SimpleActionServer("/grasp_server", graspAction, cb.grasp_action_callback, auto_start = False)
        self.action_server_name = "grasp_server"
        self.grasp_action_server.start()
        self.grasp_feedback = graspFeedback()
        self.grasp_result = graspResult()
        print('started grasping server')

'''................................... callback related functions.......................................'''

class callback():

    def __init__(self):
        self.id = 2000
    
    def ar_pose_marker_callback(self, msg):
        global marker 
        marker = msg


    def feedback_callback(self, feedback):
        global feedback_flag
        print(feedback)
        feedback_flag = True

    def grasp_action_callback(self, msg):
        global pross, comm
        self.id = msg.target_id
        print(msg)
        if 0 < self.id < 21:
            pross.start_processing_grasp()
            comm.grasp_action_server.set_succeeded(comm.grasp_result)
         
        else:
            print('id out of range')
            comm.grasp_feedback.current_state = 'id out of range'
            comm.grasp_action_server.set_aborted(True)
            
'''................................. Class that has all the functions related to grasping....................................'''

class ProcessData():

    def __init__(self):
        self.marker_array = [None]*20
        for i in range(0,20):
            self.marker_array[i] = marker_details()

    #Main Function that communicates with the grasping server and flexbi pipeline

    def start_processing_grasp(self):
        global comm, cb

        print('connecting to server . . .')
        comm.grasp_feedback.current_state = 'connecting to server . . .'
        
        self.add_data_to_marker(cb.id)
        comm.flexbe_client.send_goal(comm.flexbe_goal.goal)
        self.wait_for_flexbe_client()
    

        print('connected to server')
        comm.grasp_feedback.current_state = 'connected to server'

        success = self.detect_all_markers_detection()

        if success == True:
            print('sending goal')
            self.publish_grasping_goal(cb.id)     
            comm.flexbe_client.wait_for_result()
            result = comm.flexbe_client.get_result()
            rospy.loginfo("Grasping Result: " + str(result.outcome))
            comm.grasp_result.final_state = result.outcome
        else:
            print('target not detected')
            comm.grasp_result.final_state = 'failed'
        
    def wait_for_flexbe_client(self):
        self.counter = 0
        while feedback_flag == False and self.counter < 10:
            self.counter += 1
            sleep(1)

    #Function to detect the markers

    def detect_all_markers_detection(self):
        global comm
        success = False
        counter = 0
        while not rospy.is_shutdown():
            self.update_marker_map_values()
            if self.marker_array[cb.id].pose.pose.position.x != 0 and self.marker_array[7].pose.pose.position.x != 0 and self.marker_array[8].pose.pose.position.x != 0:
                success = True
                break
            elif counter > 2:
                counter = 0
                success = False
                break
            counter += 1
            sleep(1)
        return(success)
    
    #Function to add dimensions and id to the marker

    def add_data_to_marker(self, id):
        global comm
        #pringles
        if 0 < id < 5:
            self.marker_array[id].dim.x = 0.065
            self.marker_array[id].dim.y = 0.065
            self.marker_array[id].dim.z = 0.245    
            self.marker_array[id].id.data = 'pringles'
            print('grasping the pringles')
            comm.grasp_feedback.current_state = 'grasping the pringles'            

        #can - dia = 0.06, height = 0.15
        elif 8 < id  < 13:
            self.marker_array[id].dim.x = 0.05
            self.marker_array[id].dim.y = 0.05
            self.marker_array[id].dim.z = 0.16    
            self.marker_array[id].id.data = 'can'
            print('grasping the can')
            comm.grasp_feedback.current_state = 'grasping the can'            
        
        else:
            print('id out of range')
            comm.grasp_feedback.current_state = 'id out of range'
            comm.grasp_action_server.set_aborted(True)            

        self.marker_array[7].dim.x = 0.0
        self.marker_array[7].dim.y = 0.0
        self.marker_array[7].dim.z = 0.0
        self.marker_array[7].id.data = 'marker7'

        self.marker_array[8].dim.x = 0.0
        self.marker_array[8].dim.y = 0.0
        self.marker_array[8].dim.z = 0.0
        self.marker_array[8].id.data = 'marker8'

    #Function to rotate the marker from any position to 90 degrees

    def rotate_90(self, marker_pose):
        marker_pose.header.frame_id = 'base_footprint'
        marker_pose.pose.position.x += (self.marker_array[cb.id].dim.x - 0.1) /2 # Setting marker pose to the center of the object.
        orientation_q = marker_pose.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        #(roll, pitch, yaw) = euler_from_quaternion (orientation_list)
        roll = 1.5708 # Rotating roll by 90 degrees
        qut = quaternion_from_euler(0.0, 0.0 ,roll)

        marker_pose.pose.orientation.x = qut[0]
        marker_pose.pose.orientation.y = qut[1]
        marker_pose.pose.orientation.z = qut[2]
        marker_pose.pose.orientation.w = qut[3]
        #marker_pose.pose.position.x =  marker_pose.pose.position.x*1.05487 + 0.00932
        return marker_pose

    #Function that transforms from map frame to base_footprint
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

    #Function to publish grasping goal

    def publish_grasping_goal(self, id):
        global comm
        # Set the message goal to send.
        self.grasp_trigger_goal = GraspingPipelineTrigger()
        self.grasp_trigger_goal.target_object = self.marker_array[id].id.data# This object should be in the object_id_list
        self.grasp_trigger_goal.object_id_list = [self.marker_array[7].id, self.marker_array[8].id , self.marker_array[id].id] # Contains an array of std_msgs/String each string is the object id.
        self.grasp_trigger_goal.object_pose_list = [self.marker_array[7].pose, self.marker_array[8].pose, self.marker_array[id].pose] # Array of poses corresponding to the object_id_list.
        self.grasp_trigger_goal.object_dim_list = [self.marker_array[7].dim, self.marker_array[8].dim, self.marker_array[id].dim] # Array type geometry_msgs/Point32 to store dimensions of objects.
        comm.grasp_trigger_pub.publish(self.grasp_trigger_goal)

    #Function to update marker positions
    def update_marker_map_values(self):
        global marker
        local_marker = marker
        if local_marker != 0:
            for i in range(np.size(local_marker.markers)):
            # The position of id_ may shift so always verify if the pos matches with required id and 
            # then save all data of ar_marker_pose topic in the variables
                id = local_marker.markers[i].id
                if id == cb.id or id == 7 or id == 8:
                    if local_marker.markers[i].header.frame_id == "/map":
                        print('\n converting to base footprint')
                        local_marker.markers[i].pose = self.transform_to_base_footprint(local_marker.markers[i].pose)   
                    self.marker_array[id].pose = local_marker.markers[i].pose
                    self.marker_array[id].pose = self.rotate_90(self.marker_array[id].pose) 
                    print( '\nid= ' + str(id) + ' x=' + str(self.marker_array[id].pose.pose.position.x)) 

            self.lower_marker(0.01)
            self.lower_table(0.02)

    #Function to lower the height of table and and marker for avoiding overlapping of cans and table
    
    def lower_table(self, value):
        self.marker_array[7].pose.pose.position.z = self.marker_array[7].pose.pose.position.z - value
        self.marker_array[8].pose.pose.position.z = self.marker_array[8].pose.pose.position.z - value

    def lower_marker(self, value):
        if cb.id < 5:
            self.marker_array[cb.id].pose.pose.position.z = self.marker_array[cb.id].pose.pose.position.z - value

#Class for adding data dimension, id and pose to the marker
class marker_details():
    def __init__(self):
        self.dim = Point32()
        self.id = String ()
        self.pose = PoseStamped()

if __name__ == '__main__':

    #objects of all classes are made global 
    comm = CommunicationChannels()
    cb   = callback()
    pross = ProcessData()
    

    rospy.init_node('ex_grasping_pipeline')

    comm.InitAllActionClients()
    comm.InitAllPublishers()
    comm.InitAllSubcribers()
    comm.InitAllActionServers()

    rospy.spin()
