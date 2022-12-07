#!/usr/bin/env python
import rospy
from moveit_commander import RobotCommander, PlanningSceneInterface
from geometry_msgs.msg import PoseStamped



'''initialize all golbal variables here'''

class joint_space_planning():

    def __init__(self):
        self.robot = RobotCommander()
        self.arm = self.robot.get_group('arm_torso')
        self.gripper = self.robot.get_group('gripper')
        self.scene = PlanningSceneInterface()
    def move_to(self, joint0, joint1, joint2, joint3, joint4, joint5, joint6):
        joint_goal = self.arm.get_current_joint_values()
        joint_goal[0] = joint0
        joint_goal[1] = joint1
        joint_goal[2] = joint2
        joint_goal[3] = joint3
        joint_goal[4] = joint4
        joint_goal[5] = joint5
        joint_goal[6] = joint6
        self.arm.go(joint_goal, wait=True)

 



if __name__ == '__main__':
    rospy.init_node('go_to_aruco')


    plan = joint_space_planning()
    plan.move_to(1.60993203088, -0.935283290572, -3.13986299882, 1.82819808989, -1.57704424345, -0.622000684463, -1.57693156916)
    #plan.move_to(0.2,0.2,0.5,-0.3,-0.3,0.5,0.1)   
    #plan.move_to(0.01,0.01,0.01,0.01,0.01,0.01,0.01)
    rospy.spin()