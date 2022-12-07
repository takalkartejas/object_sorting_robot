#!/usr/bin/env python
import rospy
from moveit_commander import RobotCommander, PlanningSceneInterface
from geometry_msgs.msg import PoseStamped



'''initialize all golbal variables here'''

class cartesian_space_planning():

    def __init__(self):
        self.robot = RobotCommander()
        self.arm = self.robot.get_group('arm_torso')
        self.gripper = self.robot.get_group('gripper')
        self.scene = PlanningSceneInterface()
    def move_to(self, x, y, z, qx, qy, qz, qw):
        self.arm.set_start_state_to_current_state()
        target = PoseStamped()
        target.header.frame_id = 'base_footprint'
        target.header.stamp = rospy.Time.now()
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        self.arm.set_pose_target(target)
        self.arm.go(wait=True)


 



if __name__ == '__main__':
    rospy.init_node('go_to_aruco')

    plan = cartesian_space_planning()
    plan.move_to(0.4, -0.3, 0.26, 0.009, 0.707, 0.009, 0.707)
    #plan.move_to(0.2,0.2,0.5,-0.3,-0.3,0.5,0.1)   
    #plan.move_to(0.01,0.01,0.01,0.01,0.01,0.01,0.01)
    rospy.spin()