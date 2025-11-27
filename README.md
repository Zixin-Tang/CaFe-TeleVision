# Introduction
This repository is aimed to provide practical and easily deployable interfaces for VR-based teleoperation, with a kind of innovative mechanisms designed to enhance efficiency, pysical ergonomics, and cognitive ergonomics for human vision system.

💫 We are keeping to open source more useful new features.



# Key Work
## CaFe-TeleVision
Teleoperation presents a promising paradigm for remote control and robot proprioceptive data collection. Despite recent progress, current teleoperation systems still suffer from limitations in efficiency and ergonomics, particularly in challenging scenarios. In this paper, we propose CaFe-TeleVision, a coarse-to-fine teleoperation system with immersive situated visualization for enhanced ergonomics. At its core, a coarse-to-fine control mechanism is proposed in the retargeting module to bridge workspace disparities, jointly optimizing efficiency and physical ergonomics. To stream immersive feedback with adequate visual cues for human vision systems, an on-demand situated visualization technique is integrated in the perception module, which reduces the cognitive load for multi-view processing. The system is built on a humanoid collaborative robot and validated with six challenging bimanual manipulation tasks. User study among 24 participants confirms that CaFe-TeleVision enhances ergonomics with statistical significance, indicating a lower task load and a higher user acceptance during teleoperation. Quantitative results also validate the superior performance of our system across six tasks, surpassing comparative methods by up to 28.89% in success rate and accelerating by 26.81% in completion time.

[Project website](https://clover-cuhk.github.io/cafe_television/)

### Highlight
![Overview](assets/figs/crop_overview.png)

- [x] Stereo video streaming
- [x] Bimanual teleoperation
- [x] Fully open-sourced
- [x] Coarse-to-fine retargeting mechanism to jointly optimize efficiency and physical ergonomics
- [x] On-demand gripper-anchored situated visualization technique in perception module for enhanced cognitive ergonomics     
- [x] Demonstration collection and time alignment 

### Workflow and Human-Robot Interfaces (HRIs)
![Overview](assets/figs/crop_workflow.png)

**Required HRIs**

+ Xsens motion capture suit
+ Meta Quest 2 / 3
+ ZED 2i stereo camera
+ Two realsense d435i
+ PC with Windows system and suitable GPU (refer to ZED document)
+ PC with Ubuntu system

> The robot used for this work is CURI made by [CLOVER Lab](https://feichenlab.com/).  

### Reproduction Instructions
#### Bimanual teleoperation (Retargeting module)
On Ubuntu PC with ROS:
1. Download *bimanual_tele* folder in the repository
2. cd bimanual_tele and `catkin_make`
3. Append `source /path/to/bimanual_tele/devel/setup.bash` into *.bashrc* file


#### VR Unity Application (Perception module)
On Windows PC with Meta Quest Link and Unity hub:
1. Make sure the Quest HMD has turned on Developer mode
2. Install CUDA and ZED SDK v4.2 (need to make sure the version is compatible, e.g., SDK 4.2.1+CUDA 12.1)
3. Download *vr* folder in the repository
4. In Unity hub, install Unity Editor 2022.3 and Visual Studio
5. Open Unity hub -> Project Open (load from disk) -> Select the *vr* folder
6. In Unity editor, make sure
    + Unity editor -> Edit -> Project Settings -> XR Plugin Management and install XR Plugin Management
    + Choose Oculus as the Plug-in provider in both PC tab and Android tab, accept all recommended project settings
    + Oculus plugin panel, select rendering mode to Multi Pass
    + Download VR packaged in `assets/vr pkgs`
    + Unity editor -> Window -> Package Manager, add downloaded Meta XR SDK Core, Meta XR SDK Interaction OVR, ZED-Unity package (need to make sure the version is compatible to installed ZED SDK)

> Note that the robot we used is specialized with two Franka arms mounted on a torso and the ZED camera mounted on a FLIR PTU neck. Script codes in the project need to be modified for situated visualization.


#### VR Controller Instructions

![Overview](assets/figs/crop_modules.png)




### Run Order Guidelines
#### Teleoperation
1. Calibrate Xsens, make sure the data content, ip and port of streaming UDP packages is correct in Network Streamer pannel.
2. roslaunch xsens run_xsens.launch
3. roslaunch teleop run_arm_zmq_server.launch
4. Pair VR with Windows PC via Air Link in Meta Quest Link app
5. Open the VR project and run it in VR HMD
6. roslaunch teleop run_tt_control_pose.launch


#### Demonstration 
+ Collection
  1. Calibrate Xsens, make sure the data content, ip and port of streaming UDP packages is correct in Network Streamer pannel.
  2. roslaunch xsens run_xsens.launch
  3. roslaunch teleop run_arm_zmq_server.launch
  4. Pair VR with Windows PC via Air Link in Meta Quest Link app
  5. Open the VR project and run it in VR HMD
  6. roslaunch teleop run_tt_control_pose.launch
  7. On Windows PC, python time_server.py
  8. On Windows PC, python collect_with_vr.py
  9. On Ubuntu PC, roslaunch collector run_bimanual_cllector.launch

    > Make sure the demonstration saving root and task name is consitent for `collect_with_vr.py`, `OVRCameraRig` component (Zed Recorder), `LeftRsDevice` component (FFmpeg Rs Device), and `RightRsDevice` component (FFmpeg Rs Device)

+ Processing
  1. Copy the demonstrations of camera and vr state data to the same folder saving robot demonstrations in the Ubuntu system
  2. cd bimanual_tele/src/collector/scripts
  3. python process.py




# References
```
@article{tang2025cafetelevision,
  title={CaFe-TeleVision: A Coarse-to-Fine Teleoperation System with Immersive Situated Visualization for Enhanced Ergonomics}, 
  author={Tang, Zixin and Chen, Yiming and Rouxel, Quentin and Li, Dianxi and Wu, Shuang and Chen, Fei},
  journal={IEEE Robotics and Automation Letters},
  year={2025},
  publisher={IEEE}
}
```