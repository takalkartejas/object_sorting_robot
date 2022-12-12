#! /usr/bin/env python
'''add imports here'''
import numpy as np
import rospy
import math
from ex_ar_reader.msg import euler_angles
from time import sleep
from std_msgs.msg import Float32

'''initialize global variables here'''
#initialize euler angles
ex = 0
ey = 0
ez = 0
itr = 0
itr_counter = 0
inconsistency_counter = 0
'''callback for /ar_pose_marker topic'''
def callback(msg):

    
    #there are multiple values from different faces, we will use only one value at a time
    global ex, ey, ez, itr, itr_counter
    if msg.itr == 0:
        itr_counter += 1
    else:
        itr_counter == 0

    if itr_counter > 10:
        itr = 0

    #print ('itr=', itr)
    if msg.itr == itr:
        ex = msg.ex
        ey = msg.ey
        ez = msg.ez

def toggle_itr():
    global itr
    if itr == 0:
        itr = 1
    else:
        itr = 0

def find_angle():
    global inconsistency_counter
    #to add latest value of ex, ey, ez in a specific position
    array_pos_counter = 0
    # We are goning to use inconsistence in data for multiple purposes
    inconsistency = 0
    avg_inconsistency = 0
    tot_inconsistency = []
    global ex, ey, ez, itr
    #initialize empty arrays to store the euler data
    eulerx = []
    eulery = []
    eulerz = []

    exclude_ex = False
    exclude_ey = False
    exclude_ez = False

    angle1 = Float32()
    while (True):
        ex1 = ex 
        ey1 = ey
        ez1 = ez

        # the range of arctan() is -pi/2 to pi/2, the values more than 90 are -90
        #this is done avoid messing up the average value of array
        if abs(ex) > 75:
            ex1 = abs(ex) 
        if abs(ey) > 75:
            ey1 = abs(ey)
        if abs(ez) > 75:
            ez1 = abs(ez)

        #append the values of array till the array size reach 10
        if np.size(eulerx) < 10:
            eulerx = np.append(eulerx, ex1)
            eulery = np.append(eulery, ey1)
            eulerz = np.append(eulerz, ez1)     
            tot_inconsistency = np.append(tot_inconsistency, inconsistency)

        #print('abs(x)='+ str(abs(ex)))
        average_ex = np.sum(eulerx)/np.size(eulerx)
        average_ey = np.sum(eulery)/np.size(eulery)
        average_ez = np.sum(eulerz)/np.size(eulerz)
        avg_inconsistency = np.sum(tot_inconsistency)/np.size(tot_inconsistency)
        #print( ' average_ex=' + str(average_ex) + ' average_ey='+ str(average_ey) + ' average_ez=' + str(average_ez))
  
        #after reaching size of 10 update the values in array only if following conditions are satisfied
        if (np.size(eulerx) == 10 and average_ex + 5 > ex1 > average_ex - 5 and 
            average_ey + 5 > ey1 > average_ey - 5 and 
            average_ez + 5 > ez1 > average_ez - 5):
            eulerx[array_pos_counter] = ex1
            eulery[array_pos_counter] = ey1
            eulerz[array_pos_counter] = ez1   
            tot_inconsistency[array_pos_counter] = inconsistency     
            
        #print(eulerx)
        #print('/n')
        #print(eulery)
        # print('/n')
        # print(eulerz)
        # print('/n')                        
        # check if data is consistent
        inconsistency = ((average_ex - ex1) + (average_ey - ey1) + (average_ez -ez1))
        #print('\n inconsistency = ', inconsistency) 
        #print('avg inconsistency=', avg_inconsistency)

        #If data is inconsitent the array will stop updating due to the update filters
        #To avoid this stale condition we reset the array to store new values
        if abs(avg_inconsistency) > 5 or inconsistency_counter > 10:
            print('\n data inconsistent, unable to find angle')
            eulerx = []
            eulery = []
            eulerz = []
            tot_inconsistency = []
            inconsistency_counter = 0
           
        if np.size(tot_inconsistency) ==10 and avg_inconsistency < 1:
            #print('data is consistent, calculating angle')
            if 90 > average_ex > 80 or -5 < average_ex < 5:
                exclude_ex = True
            if 90 > average_ey > 80 or -5 < average_ey < 5:
                exclude_ey = True           
            if 90 > average_ez > 80 or -5 < average_ez < 5:
                exclude_ez = True    

            if exclude_ex:
                if exclude_ey:
                    if exclude_ez:
                        #if all values are eiter 0 or 90 then cube is aligned
                        angle = 0
                    else:
                        #if x and y are eiter parallel or perpendicular then angle is y
                        angle = ez
                else:
                    if exclude_ez:
                        #if x and z are eiter parallel or perpendicular then angle is y
                        angle = ey
                    else:
                        #error
                        angle = 2000
            else:
                if exclude_ey:
                    if exclude_ez:
                        #if y and z are eiter parallel or perpendicular then angle is y
                        angle = ex
                    else:
                        #error
                        angle = 2000
                else:
                    #error
                    angle = 2000
            print('angle='+ str(angle))

            # # if unable to get good angle toggle itr
            # if angle == 2000:
            #     toggle_itr()

            angle1.data = angle
            pub.publish(angle1)
            break
        else:
            inconsistency_counter +=1

        

        # we will modify all 10 positions in array one by one with new values
        #sliding window approach
        array_pos_counter += 1
        if array_pos_counter > 9:
            array_pos_counter = 0 
        sleep(0.5)


if __name__ == '__main__':
    rospy.init_node('marker_angle')
    pub = rospy.Publisher('marker_angle', Float32)
    rospy.Subscriber('marker_euler_angles', euler_angles, callback)
    sleep(1)
    while(True):
        find_angle()
        sleep(0.5)
    rospy.spin()
    
