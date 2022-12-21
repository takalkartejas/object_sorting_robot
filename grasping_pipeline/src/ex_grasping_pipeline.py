#!/usr/bin/env python
import rospy
import actionlib
from flexbe_msgs.msg import BehaviorExecutionAction, BehaviorExecutionActionGoal, BehaviorExecutionActionFeedback
from geometry_msgs.msg import PoseStamped, Point32
from std_msgs.msg import String
from grasping_pipeline_msgs.msg import GraspingPipelineTrigger
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from ar_track_alvar_msgs.msg import AlvarMarkers
import numpy as np
from time import sleep

'''**************** global variables ***************'''

marker = AlvarMarkers()

dim_marker7 = Point32()
dim_marker7.x = 0.0
dim_marker7.y = 0.0
dim_marker7.z = 0.0

id_marker7 = String()
id_marker7.data = 'marker7'

pose_marker7 = PoseStamped()
# pose_marker7.pose.position.x = -0.2379
# pose_marker7.pose.position.y = -1.7634
# pose_marker7.pose.position.z = 0.5629
# pose_marker7.pose.orientation.x = 0.317514
# pose_marker7.pose.orientation.y = 0.14698
# pose_marker7.pose.orientation.z = 0.84033
# pose_marker7.pose.orientation.w = 0.414



pose_marker8 = PoseStamped()
# pose_marker8.pose.position.x = 0.5369
# pose_marker8.pose.position.y = -1.9357
# pose_marker8.pose.position.z = 0.5555
# pose_marker8.pose.orientation.x = 0.0773327
# pose_marker8.pose.orientation.y = 0.72696
# pose_marker8.pose.orientation.z = 0.67745
# pose_marker8.pose.orientation.w = 0.08132

dim_marker8 = Point32()
dim_marker8.x = 0.0
dim_marker8.y = 0.0
dim_marker8.z = 0.0

id_marker8 = String()
id_marker8.data = 'marker8'

pose_marker0 = PoseStamped()
# pose_marker0.pose.position.x = 0.2405
# pose_marker0.pose.position.y = -2.0123
# pose_marker0.pose.position.z = 0.773
# pose_marker0.pose.orientation.x = 0.05994
# pose_marker0.pose.orientation.y = 0.6932
# pose_marker0.pose.orientation.z = 0.7156
# pose_marker0.pose.orientation.w = 0.0616


dim_marker0 = Point32()
dim_marker0.x = 0.09
dim_marker0.y = 0.09
dim_marker0.z = 0.2

id_marker0 = String()
id_marker0.data = 'chips_can'

def ar_pose_marker_callback(msg):
    global marker 
    marker = msg


def feedback_callback(feedback):
    print(feedback)
    print('bruh!')


def rotate_90(marker_pose):
    marker_pose.header.frame_id = 'base_footprint'
    marker_pose.pose.position.x += 0.09/2 # Setting marker pose to the center of the object.
    orientation_q = marker_pose.pose.orientation
    orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
    (roll, pitch, yaw) = euler_from_quaternion (orientation_list)
    roll += 1.5708 # Rotating roll by 90 degrees
    qut = quaternion_from_euler(roll, pitch ,yaw)

    marker_pose.pose.orientation.x = qut[0]
    marker_pose.pose.orientation.y = qut[1]
    marker_pose.pose.orientation.z = qut[2]
    marker_pose.pose.orientation.w = qut[3]
    return marker_pose




def publish_grasping_goal():
    # Set the message goal to send.
    grasp_trigger_goal = GraspingPipelineTrigger()
    grasp_trigger_goal.target_object = id_marker0.data # This object should be in the object_id_list
    grasp_trigger_goal.object_id_list = [id_marker7, id_marker8 , id_marker0] # Contains an array of std_msgs/String each string is the object id.
    grasp_trigger_goal.object_pose_list = [pose_marker7, pose_marker8, pose_marker0] # Array of poses corresponding to the object_id_list.
    grasp_trigger_goal.object_dim_list = [dim_marker7, dim_marker8, dim_marker0] # Array type geometry_msgs/Point32 to store dimensions of objects.
    grasp_trigger_pub.publish(grasp_trigger_goal)




def update_marker_map_values():
    global marker, pose_marker0, pose_marker7, pose_marker8
    
    if marker != 0:
        for i in range(np.size(marker.markers)):
        # The position of id_ may shift so always verify if the pos matches with required id and 
        # then save all data of ar_marker_pose topic in the variables
            
            if marker.markers[i].id == 7:
                pose_marker7 = marker.markers[i].pose
                pose_marker7 = rotate_90(pose_marker7)
            if marker.markers[i].id == 8:
                pose_marker8 = marker.markers[i].pose 
                pose_marker8 = rotate_90(pose_marker8)   
                  
            if marker.markers[i].id == 0:
                pose_marker0 = marker.markers[i].pose
                pose_marker0 = rotate_90(pose_marker0)
            print(pose_marker8.pose.position.x) 

if __name__ == '__main__':
    rospy.init_node('ex_grasping_pipeline')
    flexbe_client = actionlib.SimpleActionClient('/flexbe/execute_behavior', BehaviorExecutionAction)
    flexbe_client.wait_for_server()
    rospy.Subscriber('/ar_pose_marker', AlvarMarkers, ar_pose_marker_callback)
    flexbe_goal = BehaviorExecutionActionGoal()
    flexbe_goal.goal.behavior_name = 'grasping_blackbox'
    flexbe_client.send_goal(flexbe_goal.goal, feedback_cb = feedback_callback)
    # Creates a publisher for the topic /grasping_pipeline_goal
    grasp_trigger_pub = rospy.Publisher('/grasping_pipeline_goal', GraspingPipelineTrigger, queue_size=10)
 
    while True:
        update_marker_map_values()
        if pose_marker0.pose.position.x != 0 and pose_marker7.pose.position.x != 0 and pose_marker8.pose.position.x != 0:
            break
        sleep(1)
    print('here')
    publish_grasping_goal()

    #flexbe_client.wait_for_result()
    rospy.spin()