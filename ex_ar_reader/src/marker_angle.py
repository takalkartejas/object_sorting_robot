#! /usr/bin/env python3
'''add imports here'''
import numpy as np
import rospy
import math
from ex_ar_reader.msg import euler_angles
from time import sleep

'''initialize global variables here'''
#initialize euler angles
ex = 0
ey = 0
ez = 0


'''callback for /ar_pose_marker topic'''
def callback(msg):
    global ex, ey, ez
    ex = msg.ex
    ey = msg.ey
    ez = msg.ez

def find_angle():
    #to add latest value of ex, ey, ez in a specific position
    array_pos_counter = 0
    inconsistency_counter = 0

    #initialize empty arrays to store the euler data
    eulerx = []
    eulery = []
    eulerz = []

    while (True):

        global ex, ey, ez

        #append the values of array till the array size reach 10
        if np.size(eulerx) < 10:
            eulerx = np.append(eulerx, ex)
            eulery = np.append(eulery, ey)
            eulerz = np.append(eulerz, ez)
            

        # # wait for some time to let the data settle keep adding into array
        # if wait_counter < 20:
        #     eulerx[array_pos_counter] = ex
        #     eulery[array_pos_counter] = ey
        #     eulerz[array_pos_counter] = ez

        #print('abs(x)='+ str(abs(ex)))
        average_ex = np.sum(eulerx)/np.size(eulerx)
        average_ey = np.sum(eulery)/np.size(eulery)
        average_ez = np.sum(eulerz)/np.size(eulerz)
        #print( ' average_ex=' + str(average_ex) + ' average_ey='+ str(average_ey) + ' average_ez=' + str(average_ez))
        #print(np.size(eulerx) == 10)
        #print(average_ex + 5 > ex > average_ex - 5)
        #after reaching size of 10 update the values in array only if following conditions are satisfied
        if (np.size(eulerx) == 10 and average_ex + 5 > ex > average_ex - 5 and 
           average_ey + 5 > ey > average_ey - 5 and 
           average_ez + 5 > ez > average_ez - 5):
           # the range of arctan() is -pi/2 to pi/2, the values more than 90 are -90
           #this is done avoid messing up the average
            
            if abs(ex) < 75:
                eulerx[array_pos_counter] = ex
            else:
                eulerx[array_pos_counter] = abs(ex)
            if abs(ey) < 75:
                eulery[array_pos_counter] = ey
            else:
                eulery[array_pos_counter] = abs(ey)
            if abs(ez) <75:
                eulerz[array_pos_counter] = ez      
            else:
                eulery[array_pos_counter] = abs(ez)      
            print('im here')
        #print(eulerx)
        # print('/n')
        # print(eulery)
        # print('/n')
        # print(eulerz)
        # print('/n')                        
        # check if data is consistent
        inconsistency = ((average_ex - ex)/average_ex + (average_ey - ey)/average_ey + (average_ez -ez)/average_ez)/3*100
        #print('inconsistency = ', inconsistency) 
        
        #If data is inconsitent the array will stop updating due to the update filters
        #To avoid this stale condition we reset the array to store new values
        if inconsistency > 10:
            inconsistency_counter += 1
            if inconsistency_counter > 10:
                print('data inconsistent, reseting the array storing the data')
                eulerx = []
                eulery = []
                eulerz = []
                inconsistency_counter = 0
        else: 
            inconsistency_counter = 0

        # we will modify all 10 positions in array one by one with new values
        #sliding window approach
        array_pos_counter += 1
        if array_pos_counter > 9:
            array_pos_counter = 0 
        sleep(0.5)


if __name__ == '__main__':
    rospy.init_node('marker_angle')
    #pub = rospy.Publisher('marker_euler_angles', euler_angles)
    rospy.Subscriber('marker_euler_angles', euler_angles, callback)
    sleep(1)
    while(True):
        find_angle()
        sleep(0.5)
    rospy.spin()
    
