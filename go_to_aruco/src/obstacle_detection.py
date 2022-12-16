#!/usr/bin/env python3
import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import math
from time import sleep

scan = LaserScan()
vel = Twist()
# for tiago robot :-
# header: 
#   seq: 31
#   stamp: 
#     secs: 3
#     nsecs: 595000000
#   frame_id: "base_laser_link"
# angle_min: -1.9198600053787231
# angle_max: 1.9198600053787231
# angle_increment: 0.005774015095084906
# time_increment: 0.0
# scan_time: 0.0
# range_min: 0.05000000074505806
# range_max: 25.0
# ranges: [data]
# position of -45 degrees := 20 and position of 45 degrees := 47 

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

def scan_callback(msg):
    global scan
    scan = msg


if __name__ == '__main__':
    

    '''rospy related content'''

    rospy.Subscriber('/scan', LaserScan , scan_callback)
    pub = rospy.Publisher('servoing_cmd_vel', Twist)
    rospy.init_node('obstacle_detection')
    pub = rospy.Publisher('servoing_cmd_vel', Twist)
    move = RobotMovement()
    

    
    

    while not rospy.is_shutdown():
        obstacle = move.robot_forward()
        # print('\n angle inc = ' + str(scan.angle_increment + ' angle_min ' + str(scan.angle_max) + ' angle mac = ' + str(scan.angle_min)))
    #     move.robot_forward()
        # laser = LaserModel(scan.ranges, scan.angle_min, scan.angle_max, scan.range_min, scan.range_max )
        # laser.set_angle_inc(scan.angle_increment)
        # obstacle = laser.check_obstacle()
        # print('\n obstacle= ' + str(obstacle))
        sleep(1)
    rospy.spin()