#!/usr/bin/env python
import rospy
import actionlib
from flexbe_msgs.msg import BehaviorExecutionAction, BehaviorExecutionActionGoal, BehaviorExecutionActionFeedback
from geometry_msgs.msg import PoseStamped, Point32
from std_msgs.msg import String
from grasping_pipeline_msgs.msg import GraspingPipelineTrigger
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from grasping_pipeline.msg import graspAction, graspActionGoal, graspActionResult, graspActionFeedback
from ar_track_alvar_msgs.msg import AlvarMarkers
import numpy as np
from std_srvs import int
from time import sleep


'''**************** global variables ***************'''
feedback_flag = False
marker = AlvarMarkers()

class CommunicationChannels():
    def __inti__(self):
        self.flexbe_goal = BehaviorExecutionActionGoal()
    
    def InitAllActionClients(self):
        self.flexbe_client = actionlib.SimpleActionClient('/flexbe/execute_behavior', BehaviorExecutionAction)
        self.flexbe_client.wait_for_server()
        self.flexbe_goal.goal.behavior_name = 'grasping_blackbox'

    def InitAllSubcribers(self):
        rospy.Subscriber('/flexbe/execute_behavior/feedback', BehaviorExecutionActionFeedback, cb.feedback_callback )
        rospy.Subscriber('/ar_pose_marker', AlvarMarkers, cb.ar_pose_marker_callback)


class callback():
    def ar_pose_marker_callback(self, msg):
        global marker 
        marker = msg


    def feedback_callback(self, feedback):
        global feedback_flag
        print(feedback)
        feedback_flag = True



def add_data_to_marker(id):
    global marker_array

    marker_array[id].dim.x = 0.065
    marker_array[id].dim.y = 0.065
    marker_array[id].dim.z = 0.245    
    marker_array[id].id.data = 'chips_can'

def rotate_90(marker_pose):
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

def publish_grasping_goal(id):
    # Set the message goal to send.
    global marker_array
    grasp_trigger_goal = GraspingPipelineTrigger()
    grasp_trigger_goal.target_object = marker_array[id].id.data# This object should be in the object_id_list
    grasp_trigger_goal.object_id_list = [marker_array[7].id, marker_array[8].id , marker_array[id].id] # Contains an array of std_msgs/String each string is the object id.
    grasp_trigger_goal.object_pose_list = [marker_array[7].pose, marker_array[8].pose, marker_array[id].pose] # Array of poses corresponding to the object_id_list.
    grasp_trigger_goal.object_dim_list = [marker_array[7].dim, marker_array[8].dim, marker_array[id].dim] # Array type geometry_msgs/Point32 to store dimensions of objects.
    grasp_trigger_pub.publish(grasp_trigger_goal)


def update_marker_map_values():
    global marker, marker_array
    
    if marker != 0:
        for i in range(np.size(marker.markers)):
        # The position of id_ may shift so always verify if the pos matches with required id and 
        # then save all data of ar_marker_pose topic in the variables
            
            id = marker.markers[i].id
            marker_array[id].pose = marker.markers[i].pose
            marker_array[id].pose = rotate_90(marker_array[id].pose) 

            print( '\nid= ' + str(id) + ' x=' + str(marker_array[id].pose.pose.position.x)) 

class marker_details():
    def __init__(self):
        self.dim = Point32()
        self.id = String ()
        self.pose = PoseStamped()

if __name__ == '__main__':

    comm = CommunicationChannels()
    cb   = callback()

    marker_array = [None]*20
    for i in range(0,20):
        marker_array[i] = marker_details()

    marker_array[7].dim.x = 0.0
    marker_array[7].dim.y = 0.0
    marker_array[7].dim.z = 0.0
    marker_array[7].id.data = 'marker7'

    marker_array[8].dim.x = 0.0
    marker_array[8].dim.y = 0.0
    marker_array[8].dim.z = 0.0
    marker_array[8].id.data = 'marker8'

    target_id = 10
    

    rospy.init_node('ex_grasping_pipeline')
    print('connecting to server . . .')
        
    comm.flexbe_client.send_goal(comm.flexbe_goal.goal)


    add_data_to_marker(target_id)
    counter = 0
    while feedback_flag == False and counter < 20:
        counter += 1
        sleep(1)
    grasp_trigger_pub = rospy.Publisher('/grasping_pipeline_goal', GraspingPipelineTrigger, queue_size=10)
    print('connected to server')
    while not rospy.is_shutdown():
        update_marker_map_values()
        if marker_array[target_id].pose.pose.position.x != 0 and marker_array[7].pose.pose.position.x != 0 and marker_array[8].pose.pose.position.x != 0:
            break
        sleep(1)
    sleep(2)
    print('sending goal')
    publish_grasping_goal(target_id)

    flexbe_client.wait_for_result()
    rospy.spin()

    