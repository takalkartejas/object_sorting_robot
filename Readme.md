# Pick and place robot

This repository contains a program for a tiago robot which picks up pringle cans and sodae cans and puts them into respective bins. Refer ur [wiki](https://fbe-gitlab.hs-weingarten.de/stud-amr/2022-ws-aamr/tt-213268_tier3/-/wikis/Object-Sorting-Robot) for more information

## Dependencies
* Ubuntu 20.04
* ROS Noetic
* Gazebo
* Python 3.8.10
* docker 20.10.07


## Getting started
* To execute the program it must be ensured that the pc is connected to the robot.
* Assign the robots ip address to ROS_IP and ROS_HOSTNAME
* And also execute following command
``` bash
ROS_MASTER_URI=http://tiago-66c:11311
```
        
      
## Problems and solutions
Here you should state things that  might occur when starting your container / during runtime and how to fix them. This does not relate to the problems you were facing during developement.

        
      
## Authors
Tejas Takalkar
Animesh Gunaki
Aakash Kavi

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
        5. The FSM is as shown below
        [go_to_aruco FSM](https://user-images.githubusercontent.com/67382565/210396826-e56ca9d9-501a-4320-88b5-6fa6e77c4f93.jpg)


### In project data

1. In case of simulation their is difference between the x found by qr_code_reader and real x  The relation is found out using linear regression  Xact = 1.05487*Xqr + 0.00932 


 



