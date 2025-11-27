
# Reply server
Robot_ZMQ_Hosts = {
    "bimanual": {"ip": "192.168.10.8", "port": 6000, "method": "robot_bimanual_motion_states"},
    "arm": {"ip": "192.168.10.8", "port": 6002},  # for VR hand view adapter
}

# Request client
Demonstration_ZMQ_Hosts = {
    "vrController": {"ip": "192.168.10.30", "port": 5002, "method": "json"},
    "time": {"ip": "192.168.10.30", "port": 4000}
}

################ Bimanual Demonstration #####################
Save_Folder = "/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/demonstrations/recordings"
Task_Name = "grasp_fruits"
Save_fq = 30


###################### Robot ################################
# !!! teleop should be launched first
# end-effector
Default_EE_Type_Param = "ee_type"

# Default_EE_Left_Open_Width_Topic = "/panda_left/gripper/joint_states"
# Default_EE_Right_Open_Width_Topic = "/panda_right/gripper/joint_states"
Default_EE_Left_Open_Width_Topic = "/panda_left/gripper_states"
Default_EE_Right_Open_Width_Topic = "/panda_right/gripper_states"

# arm joint space
Default_Robot_Left_Arm_joint_Msg_Param = "teleop/left_curr_q_topic"
Default_Robot_Right_Arm_joint_Msg_Param = "teleop/right_curr_q_topic"


# arm Cartesian space
Default_Robot_Left_Arm_Pose_Topic = "/panda_left/cartesian_states"
Default_Robot_Right_Arm_Pose_Topic = "/panda_right/cartesian_states"


Default_Robot_Left_Arm_Expected_Pose_Topic = "/panda_left/cartesian_command_tele"
Default_Robot_Right_Arm_Expected_Pose_Topic = "/panda_right/cartesian_command_tele"

