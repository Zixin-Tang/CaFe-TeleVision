

This ros package is used as demonstration collector for saving robot proprioceptive states.


# Core scripts
Typicla launch order for demonstration collection:
1. (Xsens human motions) roslaunch xsens run_xsens.launch
2. (Bimanual position from ee to torso for hand-eye situated visualization in Unity app) roslaunch teleop run_arm_zmq_server.launch
3. (Video streaming) Pair VR with PC via Air Link and run Unity app on a Windows system
4. (Motion command sender for two Franka arms and grippers) roslaunch teleop run_tt_control_pose.launch / roslaunch teleop run_baseline_delta_pose.launch
5. (Timestamp reply side runs on the Windows system with Unity app) python3 zmq_time_server.py
6. (Demonstration collection of camera data) python3 collect_with_vr.py
7. **(Demonstration collection of robot proprioceptive states, which will request timestamp from Windows system for time synchronization in demonstrations) roslaunch collector run_bimanual_collector.launch**


## scripts/bimanual_collection_client.py
This file should be launched last, after running Unity app, command sender program, and collection program for camera data.
```
roslaunch teleop run_bimanual_collector.launch
```
+ Used for bimanual demonstration collection.
+ Saving only robot proprioceptive states in episode_X_bimanual_state_X.pkl format


## scripts/configs.py

+ Define ZMQ ip and port configurations.
  + time server - ip: 192.168.10.30 port: 4000
  + VR controller server - ip: 192.168.10.30 port: 5002
+ Define saving folder, task name, saving frequency for collecting demonstrations.
+ Define required ros topic and parameter names for proprioceptive states of the robot.