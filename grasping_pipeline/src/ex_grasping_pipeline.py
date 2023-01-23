#!/usr/bin/env python
import rospy
import actionlib
from flexbe_msgs.msg import BehaviorExecutionAction, BehaviorExecutionActionGoal, BehaviorExecutionActionFeedback
from geometry_msgs.msg import PoseStamped, Point32
from std_msgs.msg import String
from grasping_pipeline_msgs.msg import GraspingPipelineTrigger
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from grasping_pipeline.msg import graspAction, graspGoal, graspResult, graspFeedback
from ar_track_alvar_msgs.msg import AlvarMarkers
import numpy as np
# from std_srvs import int
from time import sleep


'''**************** global variables ***************'''
feedback_flag = False
marker = AlvarMarkers()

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
        self.grasp_action_server = actionlib.SimpleActionServer("grasp_server", graspAction, cb.grasp_action_callback, auto_start = False)
        self.action_server_name = "grasp_server"
        self.grasp_action_server.start()
        self.grasp_feedback = graspFeedback()
        self.grasp_result = graspResult()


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
            comm.grasp_action_server.set_succeeded(True)
         
        else:
            print('id out of range')
            comm.grasp_feedback.current_state = 'id out of range'
            comm.grasp_action_server.set_aborted(True)
            

class ProcessData():

    def __init__(self):
        self.marker_array = [None]*20
        for i in range(0,20):
            self.marker_array[i] = marker_details()

    def start_processing_grasp(self):
        global comm, cb

        print('connecting to server . . .')
        comm.grasp_feedback.current_state = 'connecting to server . . .'
        
        self.add_data_to_marker(cb.id)
        comm.flexbe_client.send_goal(comm.flexbe_goal.goal)
        self.wait_for_flexbe_client()

        print('connected to server')

        self.wait_for_all_markers_detection()
        sleep(2)
        
        print('sending goal')

        self.publish_grasping_goal(cb.id)     
        comm.flexbe_client.wait_for_result()

        
    def wait_for_flexbe_client(self):
        self.counter = 0
        while feedback_flag == False and self.counter < 20:
            self.counter += 1
            sleep(1)

    def wait_for_all_markers_detection(self):
        while not rospy.is_shutdown():
            self.update_marker_map_values()
            if self.marker_array[cb.id].pose.pose.position.x != 0 and self.marker_array[7].pose.pose.position.x != 0 and self.marker_array[8].pose.pose.position.x != 0:
                break
            sleep(1)

    def add_data_to_marker(self, id):

        self.marker_array[id].dim.x = 0.065
        self.marker_array[id].dim.y = 0.065
        self.marker_array[id].dim.z = 0.245    
        self.marker_array[id].id.data = 'chips_can'

        self.marker_array[7].dim.x = 0.0
        self.marker_array[7].dim.y = 0.0
        self.marker_array[7].dim.z = 0.0
        self.marker_array[7].id.data = 'marker7'

        self.marker_array[8].dim.x = 0.0
        self.marker_array[8].dim.y = 0.0
        self.marker_array[8].dim.z = 0.0
        self.marker_array[8].id.data = 'marker8'

    def rotate_90(self, marker_pose):
        marker_pose.header.frame_id = 'base_footprint'
        marker_pose.pose.position.x += 0.075/2 # Setting marker pose to the center of the object.
        orientation_q = marker_pose.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (roll, pitch, yaw) = euler_from_quaternion (orientation_list)
        roll += 1.5708 # Rotating roll by 90 degrees
        qut = quaternion_from_euler(roll, pitch ,yaw)

        marker_pose.pose.orientation.x = qut[0]
        marker_pose.pose.orientation.y = qut[1]
        marker_pose.pose.orientation.z = qut[2]
        marker_pose.pose.orientation.w = qut[3]
        #marker_pose.pose.position.x =  marker_pose.pose.position.x*1.05487 + 0.00932
        return marker_pose

    def publish_grasping_goal(self, id):
        global comm
        # Set the message goal to send.
        self.grasp_trigger_goal = GraspingPipelineTrigger()
        self.grasp_trigger_goal.target_object = self.marker_array[id].id.data# This object should be in the object_id_list
        self.grasp_trigger_goal.object_id_list = [self.marker_array[7].id, self.marker_array[8].id , self.marker_array[id].id] # Contains an array of std_msgs/String each string is the object id.
        self.grasp_trigger_goal.object_pose_list = [self.marker_array[7].pose, self.marker_array[8].pose, self.marker_array[id].pose] # Array of poses corresponding to the object_id_list.
        self.grasp_trigger_goal.object_dim_list = [self.marker_array[7].dim, self.marker_array[8].dim, self.marker_array[id].dim] # Array type geometry_msgs/Point32 to store dimensions of objects.
        comm.grasp_trigger_pub.publish(self.grasp_trigger_goal)


    def update_marker_map_values(self):
        global marker
        
        if marker != 0:
            for i in range(np.size(marker.markers)):
            # The position of id_ may shift so always verify if the pos matches with required id and 
            # then save all data of ar_marker_pose topic in the variables
                
                id = marker.markers[i].id
                self.marker_array[id].pose = marker.markers[i].pose
                self.marker_array[id].pose = self.rotate_90(self.marker_array[id].pose) 

                print( '\nid= ' + str(id) + ' x=' + str(self.marker_array[id].pose.pose.position.x)) 


class marker_details():
    def __init__(self):
        self.dim = Point32()
        self.id = String ()
        self.pose = PoseStamped()



if __name__ == '__main__':

    comm = CommunicationChannels()
    cb   = callback()
    pross = ProcessData()

    rospy.init_node('ex_grasping_pipeline')
    comm.InitAllActionClients()
    comm.InitAllPublishers()
    comm.InitAllSubcribers()
    comm.InitAllActionServers()

    rospy.spin()

    