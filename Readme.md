# Objects sorting robot


## General description
 
* The aim of this project is to create an algorithm for a tiago robot to pick up objects which are on table and put them in the respective bins. 
* Aruco markers should be used to detect the objects and the bin.

## Objectives
1. Run tiago robot simulation and qr-code-reader package.
2. Use the data from qr-code-reader package to write a program which drives the robot to marker
3. Pick the object using grasping pipleine
4. Drive to the bin
5. Put the object in the bin
6. Repeat the process

## Project structure

* The package go_to_aruco contains  a node called go_to_aruco which goes to the aruco marker whos no. is given and faces towards it.
  
<!-- ## Dependencies 
* Ubuntu 20.04
* ROS Noetic
* Gazebo
* Turtlebot3 Packages
* Python 3.8.10
* Python Packages: numpy, math, time -->

# Elements:-
* Package:- go_to_aruco
   * Node :- go_to_aruco
        1. This node is subscribed to the topics ar_pose_marker, amcl_pose, marker_angle and scan
        2. This node publishes to the topic servoing_cmd_vel 
        3. The node is a client to the 'move_base' action server
        4. The node uses finite starte machine to execute different behaviours which leads him to the goal


### In project data

1. In case of simulation their is difference between the x found by qr_code_reader and real x  The relation is found out using linear regression  Xact = 1.05487*Xqr + 0.00932 


 



