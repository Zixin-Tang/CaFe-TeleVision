This ros package is used as commend sender for bimanual teleoperation with coarse-to-fine retargeting mechanism. 


# Core scripts
Typicla launch order:
1. (Xsens human motions) roslaunch xsens run_xsens.launch
2. **(Bimanual position from ee to torso for hand-eye situated visualization in Unity app) roslaunch teleop run_arm_zmq_server.launch**
3. (Video streaming) Run VR app in another Windows system
4. **(Motion command sender for two Franka arms and grippers) roslaunch teleop run_tt_control_pose.launch / roslaunch teleop run_baseline_delta_pose.launch**

## scripts/tt_control_pose.py
This file should be launched after running Unity app.
```
roslaunch teleop run_tt_control_pose.launch
```

+ Retargeting the human hand motions from Xsens and VR controller states to the motion commands for two Franka arms and grippers.
+ Coarse-to-fine retargeting mechanism is implemented here, where the communication with VR controller to get real-time VR button states is built via ZMQ (REQ-REP). Specifically, `scripts/tt_control_pose.py` as ZMQ request side will reqeust the message from the ZMQ reply side from `VRControllerZMQ` component in Unity app running on another Windows system.

## scripts/baseline_delta_pose.py
This file should be launched after running Unity app.
```
roslaunch teleop run_baseline_delta_pose.launch
```

+ Baseline teleoperation system with Relative mode.
+ The communication with VR controller is built via ZMQ, similar to the above one.


## scripts/zmq_arm_server.py
This file should be launched before running Unity app.
```
roslaunch teleop run_arm_zmq_server.launch
```

+ Used as ZMQ reply side to reply the requsted message of bimanual positions from ee to torso end
+ ZMQ request side from `VRControllerZMQ` component runs in the Unity app on another Windows system.


## scripts/zmq_configs.py

+ Define ZMQ ip and port configurations.
    + zmq arm server for situated visualization - ip: 192.168.10.8, port: 6000
    + VR controller server - ip: 192.168.10.30, port: 5005