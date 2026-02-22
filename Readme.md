# Pick and place robot

This repository contains a program for a tiago robot which picks up pringle cans and soda cans and puts them into respective bins. The robot uses the aruco marker on the table, cans and bins to locate them.Grasping pipleine, moveit and movebase are used to achieve the end result. Refer our [wiki](https://fbe-gitlab.hs-weingarten.de/stud-amr/2022-ws-aamr/tt-213268_tier3/-/wikis/Object-Sorting-Robot) for more information
<video src="https://github.com/user-attachments/assets/d8ab5b0a-e155-4184-8f1d-fe641157fd9c"
       controls
       muted
       playsinline
       width="700">
</video>

## Dependencies
* Ubuntu 20.04
* docker 20.10.07
* docker-compose version 5.0.3
* Docker images :
  *  fbe-dockerreg.rwu.de/mat-iki/amr-grasping-pipeline 
  *  fbe-dockerreg.rwu.de/prj-iki-robotics/robots/kurt
  *  fbe-dockerreg.rwu.de/prj-iki-robotics/utils/code-reader-qr

## Getting started
* Ensure that above mentioned dependencies are met
* To execute the program it must be ensured that the pc is connected to the robot.
Add the following line to the `/etc/hosts` file (Use `sudo` to edit this file).

```
192.168.7.31	tiago-66c tiagoc tiago control embedded
``` 

* Assign the robot's ip address to ROS_IP and ROS_HOSTNAME

* And also execute the following command in terminal
``` bash
ROS_MASTER_URI=http://tiago-66c:11311
```
* also run 
```bash
xhost local:root
```
* preferably add the above mentioned commands in bashrc
* run the file docker-compose-robot-tiago-all.yml in the docker folder using docker-compose up
``` bash
docker-compose -f docker/docker-compose-robot-tiago-all.yml up
```
* access the aamr-tiago-workspace container in bash
```bash
docker exec -it aamr-tiago-workspace bash
```
* start the program using following command inside the container
```bash
roslaunch pick_and_place start.launch
```

## The file structure
* The package dropping object containes the node dropping object
* The package pick_and_place containes the nodes drive_to_table, drive_to_bin and pick_and_place
* The package grasping pipeline containes the node 'ex_grasping_pipeline'

## Problems and solutions
* Problem1 : Grasping pipeline stops responding 
* Solutions: Restart the dockers
* Problem2 : movegroup not working
* Solutions: try restoring movegroup or the robot should be restarted

      
## Authors
* Tejas Takalkar
* Animesh Gunaki
* Aakash Kavi




 



