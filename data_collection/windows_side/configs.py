import os


Save_fq = 10


Audio_Root = "assets\\audios"
Dataset_Folder = "assets\\demonstrations\\zhihao"  # close_laptop_1

Episode_Length = 50  # 5s


Save_fq = 15

Camera_Fps = 30
Img_Height = 480
Img_width = 640


ALL_ZMQ_Hosts = {
    "bimanual": {"ip": "192.168.10.8", "port": 6000, "method": "human_main_body_motion_states"},
    # run in cz PC
    "neck":  None,  # {"ip": "192.168.10.30", "port": 6001},
    "vision":  None,  # {"ip": "192.168.10.30", "port": 6002, "method": "all_images"}, 
    "tactile":  None,  # {"ip": "192.168.10.30", "port": 6003, "method": "all_images"}, 
}

Motion_ZMQ_Hosts = {
    "bimanual": {"ip": "192.168.10.8", "port": 6000, "method": "robot_bimanual_motion_states"},
}

Vision_ZMQ_Hosts = {
    "vision": {"ip": "192.168.10.30", "port": 6002, "method": "all_images"}, 
}

Tactile_ZMQ_Hosts = {
    "tactile": {"ip": "192.168.10.30", "port": 6003, "method": "all_images"}, 
}

VR_ZMQ_Hosts = {
    "vr": {"ip": "192.168.10.30", "port": 6004, "method": "json"}, 
}




Demonstration_ZMQ_Hosts = {
    "bimanual": {"ip": "192.168.10.8", "port": 6000, "method": "robot_bimanual_motion_states"},
    # "tactile": {"ip": "192.168.10.30", "port": 6003, "method": "all_images"}, 
    "vrController": {"ip": "192.168.10.30", "port": 5000, "method": "json"}, 
    "camLeftEye": {"ip": "192.168.10.30", "port": 7000}, 
    "camRightEye": {"ip": "192.168.10.30", "port": 7001}, 
    "camLeftHand": {"ip": "192.168.10.30", "port": 7002}, 
    "camRightHand": {"ip": "192.168.10.30", "port": 7003}, 
}

EfficientDemonstration_ZMQ_Hosts = {
    # "bimanual": {"ip": "192.168.0.8", "port": 6000, "method": "robot_bimanual_motion_states"},
    "vrController": {"ip": "192.168.10.30", "port": 5000, "method": "json"}, 
}


"""
Motion_ZMQ_Hosts = {
    "bimanual": None,
    "neck":  None,  # {"ip": "127.0.0.1", "port": 6001},
}

Vision_ZMQ_Hosts = {
    "vision": {"ip": "192.168.2.102", "port": 6002, "method": "all_images"}, 
}

Tactile_ZMQ_Hosts = {
    "tactile": {"ip": "192.168.2.102", "port": 6003, "method": "all_images"}, 
}
"""

Default_Human_Main_Body_Poses_Topic_Name = "/xsens/main_body_poses"

# armteleop and eeteleop should be launched first (whether or not in the debug mode)
Default_Robot_Left_Arm_joint_Msg_Param = "armteleop/left_curr_q_topic"
Default_Robot_Right_Arm_joint_Msg_Param = "armteleop/right_curr_q_topic"

Default_Human_Left_Finger_joint_Msg_Param = "eeteleop/left_finger_joints_topic"
Default_Human_Right_Finger_joint_Msg_Param = "eeteleop/right_finger_joints_topic"
Default_Robot_Left_Softhand_synergy_Msg_Param = "eeteleop/left_softhand_synergies_topic"
Default_Robot_Right_Softhand_synergy_Msg_Param = "eeteleop/right_softhand_synergies_topic"