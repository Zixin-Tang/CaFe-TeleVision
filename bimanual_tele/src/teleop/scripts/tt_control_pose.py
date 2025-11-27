#!/usr/bin/python3.8
import rospy
import numpy as np
import pickle
import threading
import socket
import struct
from datetime import datetime
import pinocchio as pin
from scipy.optimize import minimize
import time

from scipy.spatial.transform import Rotation as RT


import rospy
import math
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

from geometry_msgs.msg import Pose, PoseStamped
from eeteleop.srv import ExecuteFrankaGripperGrasp, ExecuteFrankaGripperGraspRequest

from tf_checker import TFChecker

from utility import common
import zmq


Human_arm_length = 0.5
Human_shoulder_to_torso_length = 0.2
ActivatedSide = ["left", "right"]
Adaptive = True
AdaptUnit = 1


EE_cnt = {
    "left": 0,
    "right":0 
}


######################################
left_q_curr = None
right_q_curr = None

def left_q_callback(msg):
    global left_q_curr
    left_q_curr = np.array(msg.position)


def right_q_callback(msg):
    global right_q_curr
    right_q_curr = np.array(msg.position)

########################################





class EndEffectorBase:
    def __init__(self, ee_type):
        self.ee_type = ee_type
    

    def get_T_of_ee2tcp(self, side):
        if self.ee_type == "gripper":
            return self.get_T_of_gripper2tcp(side)
        elif self.ee_type == "softhand":
            return self.get_T_of_softhand2tcp(side)
        else:
            raise NotImplementedError(f"ee_type {self.ee_type} is not supported")


    def get_T_gripper2flange(self, side):
        # defined in End-effector setting of Franka website
        if side == "left":
            # Franka website transformation of flange to ee
            rm2 = RT.from_euler("XYZ", [0, 0, -45], degrees=True).as_matrix()
            p2 = np.array([0, 0, 0.1034])
            T_ee2flange = self.transformation_matrix(rm2, p2)
        else:
            # Franka website transformation of flange to ee
            rm2 = RT.from_euler("XYZ", [0, 0, -45], degrees=True).as_matrix()
            p2 = np.array([0, 0, 0.1034])
            T_ee2flange = self.transformation_matrix(rm2, p2)

        return T_ee2flange

    def get_T_softhand2flange(self, side):
        # defined in End-effector setting of Franka website
        if side == "left":
            # tt's transformation of flange to ee
            rm2 = np.eye(3)
            p2 = np.array([0.096, -0.091, 0.04414])
            T_ee2flange = self.transformation_matrix(rm2, p2)
        else:
            # tt's transformation of flange to ee
            rm2 = np.eye(3)
            p2 = np.array([-0.096, -0.091, 0.04414])
            T_ee2flange = self.transformation_matrix(rm2, p2)

        return T_ee2flange
    

    def get_T_of_gripper2tcp(self, side):
        return np.eye(4)

    def get_T_of_softhand2tcp(self, side):
        if side == "left":
            # rviz (curi_description urdf) transformation of softhand to link7
            rm = np.eye(3)
            p = np.array([0.1, 0, 0.207])
            T_softhand2link7 = self.transformation_matrix(rm, p)
        else:
            # rviz (curi_description urdf) transformation of softhand to link7
            rm = RT.from_euler("XYZ", [0, 0, -1.5708], degrees=False).as_matrix()
            p = np.array([0, -0.1, 0.207])
            T_softhand2link7 = self.transformation_matrix(rm, p)

        # Default transformation of link7 to flange
        T_link72flange = np.eye(4)
        T_link72flange[2, 3] = -0.107  # position of z

        T_softhand2flange = common.get_transform_commutative(mid2base=T_link72flange, target2mid=T_softhand2link7)
        # tt's transformation of ee to flange
        T_tcp2flange = self.get_T_softhand2flange(side)


    
        T = common.get_transform_commutative(mid2base=np.linalg.inv(T_tcp2flange), target2mid=T_softhand2flange)
        return T




    def transformation_matrix(self, R, p):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p
        return T


class FrankaBase(EndEffectorBase):
    def __init__(self, kwargs):
        super().__init__(kwargs["ee_type"])
        self.scaling_factor = self.get_scaling_factor()


        # fixed transformation matrix of end-effector2arm-tcp=arm-tcp2flange (defined in Franka website) * flange2end-effector
        left_T_ee2tcp = self.get_T_of_ee2tcp("left")
        right_T_ee2tcp = self.get_T_of_ee2tcp("right")
        self.T_tcp2ee_dict = {
            "left": np.linalg.inv(left_T_ee2tcp),
            "right": np.linalg.inv(right_T_ee2tcp)
        }

        # fixed transformation matrix of end-effector2human-hand
        left_R_ee2human = self.get_R_ee2human("left")
        right_R_ee2human = self.get_R_ee2human("right")
        self.R_ee2human_dict = {
            "left": left_R_ee2human,
            "right": right_R_ee2human
        }

        # create TF checker for visualization in Rviz
        self.tf_checker_dict = {
            "left_ee2torsoend": TFChecker(parent_frame="torso_end", child_frame="zx_left_ee"),
            "right_ee2torsoend": TFChecker(parent_frame="torso_end", child_frame="zx_right_ee"),
        }

        
    def get_scaling_factor(self):
        
        # robot arm length (0.855) + softhand delta z length (0.025)
        Robot_workspace_sphere_radius = 0.88
        
        # robot link1 to torso length
        Robot_workspace_origin_to_torso_length = 0.30697
        
        s = np.array([Robot_workspace_sphere_radius/Human_arm_length, 
                      max(Robot_workspace_sphere_radius / Human_arm_length, Robot_workspace_origin_to_torso_length / Human_shoulder_to_torso_length),
                      Robot_workspace_sphere_radius/Human_arm_length], dtype=np.float32)
        return s        

    def get_R_ee2human(self, side):
        if self.ee_type == "gripper":
            if side == "left":
                return common.euler_to_rotation_matrix([math.pi, 0, -math.pi/2], order="XYZ", degrees=False)
            else:
                return common.euler_to_rotation_matrix([math.pi, 0, math.pi/2], order="XYZ", degrees=False)
        elif self.ee_type == "softhand":
            if side == "left":
                return common.euler_to_rotation_matrix([math.pi, 0, -math.pi/2], order="XYZ", degrees=False)
            else:
                return common.euler_to_rotation_matrix([math.pi, 0, math.pi/2], order="XYZ", degrees=False)
        else:
            raise NotImplementedError(f"ee_type {self.ee_type} is not supported")


    @property
    def armbase2torsoend(self):
        """
            Fixed transformation matrix from armbase to torsoend (base frame)
            return (4, 4) matrix
        """
        T_left_armbase2torsoend = self.get_T_of_armbase2torsoend(
            np.array([math.pi / 2, -math.pi / 4, -math.pi / 6, -math.pi / 18]),
            np.array([[-0.08537, 0.07009, 0.2535]]),
        )
        T_right_armbase2torsoend = self.get_T_of_armbase2torsoend(
            np.array([math.pi / 2, math.pi / 4, math.pi / 6, -math.pi / 18]),
            np.array([[-0.08537, -0.07009, 0.2535]]),
        )
        return {
            "left": T_left_armbase2torsoend,
            "right": T_right_armbase2torsoend
        }


    def get_T_of_armbase2torsoend(self, data, vec):
        R_1 = np.array(
            [
                [math.cos(data[0]), 0, math.sin(data[0])],
                [0, 1, 0],
                [-math.sin(data[0]), 0, math.cos(data[0])],
            ]
        )
        R_2 = np.array(
            [
                [1, 0, 0],
                [0, math.cos(data[1]), -math.sin(data[1])],
                [0, math.sin(data[1]), math.cos(data[1])],
            ]
        )
        R_3 = np.array(
            [
                [math.cos(data[2]), -math.sin(data[2]), 0],
                [math.sin(data[2]), math.cos(data[2]), 0],
                [0, 0, 1],
            ]
        )
        R_4 = np.array(
            [
                [math.cos(data[3]), 0, math.sin(data[3])],
                [0, 1, 0],
                [-math.sin(data[3]), 0, math.cos(data[3])],
            ]
        )
        T = np.around(np.array([R_4 @ R_1 @ R_2 @ R_3]).reshape(-1, 3), decimals=6)
        T = np.r_[np.c_[T, vec.T], np.array([[0, 0, 0, 1]])]

        return T
    




class ZMQTeleopWrapper(FrankaBase):
    def __init__(self, kwargs):
        FrankaBase.__init__(self, kwargs)

        self.activated_side = ActivatedSide
        self.adaptive = Adaptive


        self.delta_meter = 0.03
        self.delta_angle = 2. / 180 * math.pi


        self.debug = kwargs["debug"]
        self.ee_type = kwargs['ee_type']

        self.print_teleoperation_readme()

        self.zmq_ip = kwargs["zmq_ip"]
        self.zmq_port = kwargs["zmq_port"]
        self.zmq_message_type = kwargs['zmq_message_type']

        if self.check_teleopration_conditions() is False:
            print("[Error] Teleoperation initialization failed, exit...")
            exit()

        if self.debug:
            self.initialize_debug_mode(kwargs)
        else:
            self.initialize(kwargs)
        

        if self.debug:
            self.visualize_in_rviz()
        else:
            print("[Info] Teleoperation is ready to start")
            flag = input("Are you sure? Input 'q' to stop")
            if flag != 'q':

                self.ee_rate = rospy.Rate(30)
                left_ee_thread = threading.Thread(target=self.publish_ee_command, args=("left", ))
                left_ee_thread.start()
                right_ee_thread = threading.Thread(target=self.publish_ee_command, args=("right", ))
                right_ee_thread.start()
                time.sleep(1)
                print("    Done")
                self.send_teleop_commands()
            else:
                print("User input 'q' to exit...")
                exit()

    def print_teleoperation_readme(self):
        print("#####################################")
        print(f"Current teleoperation is working on:")
        print(f"    mode={'Debug' if self.debug else 'Command'} & {'Adapting' if self.adaptive else 'Not adapting'} Orientation")
        print(f"    ee type={self.ee_type}")
        print(f"    activated side={self.activated_side}")
        print("#####################################")


    def check_teleopration_conditions(self):
        print("[Info] Check Teleoperation Conditions")

        print("1. Check whether config parameters are legal")
        candidatezmq_message_type = ["json", "bytes"]
        if self.zmq_message_type not in candidatezmq_message_type:
            print(f"Failed: zmq messgae type can only be set in {candidatezmq_message_type}")
            return False
        
        candidateEETtpe = ["gripper", "softhand"]
        if self.ee_type not in candidateEETtpe:
            print(f"Failed: end-effector type can only be set in {candidateEETtpe}")
            return False
        
        print("    Done")


        print("2. Check whether VRControllerZMQ server can be connected")
        try:
            _sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            _sock.settimeout(1)
            _connect_res = _sock.connect_ex((self.zmq_ip, self.zmq_port))
            _sock.close()
            if _connect_res != 0:
                print("Connection failed")
                return False
        except socket.error:
            print("Connection failed")
            return False

        print("    Done")


        return True
    

    def initialize_debug_mode(self, kwargs):
        print("[Info] Teleoperation initialization conditions passed, begin to initialize...")
        print(f"1. Reset command cache")
        self._initialize_teleoperation_cache()
        print("    Done")


        print(f"2. Set control frequency to {kwargs['ctrl_fq']}")
        self.ctrl_rate = rospy.Rate(kwargs["ctrl_fq"])
        print("    Done")

    
        print("3. Create subscriber to Franka arm joint position")
        left_curr_q_topic = kwargs["left_curr_q_topic"]
        right_curr_q_topic = kwargs["right_curr_q_topic"]
        self._initialize_franka_arm_q_subscriber(left_curr_q_topic, right_curr_q_topic)
        print("    Done")
        
        print("4. Create subscriber to xsens (hand pose 2 shoulder base)")
        left_arm_pose_xsens_topic = kwargs["left_arm_pose_xsens_topic"]
        right_arm_pose_xsens_topic = kwargs["right_arm_pose_xsens_topic"]
        self._initialize_xsens_subscriber(left_arm_pose_xsens_topic, right_arm_pose_xsens_topic)
        print("    Done")

        print("5. Create client to VRControllerZMQServer")
        self._initialize_vrcontroller_zmq_client()

        self.zmq_rate = rospy.Rate(120)
        zmq_thread = threading.Thread(target=self.update_vr_controllor_state)
        zmq_thread.start()
        time.sleep(1)
        print("    Done")

    def initialize(self, kwargs):
        print("[Info] Teleoperation initialization conditions passed, begin to initialize...")
        print(f"1. Reset command cache")
        self._initialize_teleoperation_cache()
        print("    Done")


        print(f"2. Set control frequency to {kwargs['ctrl_fq']}")
        self.ctrl_rate = rospy.Rate(kwargs["ctrl_fq"])
        print("    Done")
         
        print("3. Create client to VRControllerZMQServer")
        self._initialize_vrcontroller_zmq_client()

        self.zmq_rate = rospy.Rate(120)
        zmq_thread = threading.Thread(target=self.update_vr_controllor_state)
        zmq_thread.start()
        time.sleep(1)
        print("    Done")

        print("4. Create subscriber to Franka arm joint position")
        left_curr_q_topic = kwargs["left_curr_q_topic"]
        right_curr_q_topic = kwargs["right_curr_q_topic"]
        self._initialize_franka_arm_q_subscriber(left_curr_q_topic, right_curr_q_topic)
        print("    Done")
        
        print("5. Create subscriber to xsens (hand pose 2 shoulder base)")
        left_arm_pose_xsens_topic = kwargs["left_arm_pose_xsens_topic"]
        right_arm_pose_xsens_topic = kwargs["right_arm_pose_xsens_topic"]
        self._initialize_xsens_subscriber(left_arm_pose_xsens_topic, right_arm_pose_xsens_topic)
        print("    Done")

        print("6. Create command sender to arm controller")
        left_arm_control_topic = kwargs["left_arm_control_topic"]
        right_arm_control_topic = kwargs["right_arm_control_topic"]
        self._initialize_arm_command_sender(left_arm_control_topic, right_arm_control_topic)
        print("    Done")

        print("7. Create command sender to ee controller")
        left_ee_control_topic = kwargs["left_ee_control_topic"]
        right_ee_control_topic = kwargs["right_ee_control_topic"]
        self._initialize_ee_command_sender(left_ee_control_topic, right_ee_control_topic)
        print("    Done")


    def _initialize_teleoperation_cache(self):

        # transformation matrix of tcp2armbase
        self.arm_command_dict = {
            "left": None,
            "right": None
        }

        # used if adapting orientation
        self.prev_arm_command_dict = {
            "left": None,
            "right": None
        }

        # bool command to open / close end-effector  (True means close)
        self.ee_close_command_dict = {
            "left": None,
            "right": None
        }

        self.fine_to_coarse_switch_dict = {
            "left": False,
            "right": False
        }

        self.vrControllerState = {
            "left": {
                "handTrigger": False,
                "indexTrigger": False,
                "buttonBottom": False,
                "buttonTop": False,
                "thumbStickLeftRight": 0,
                "thumbStickFrontBack": 0,
            },
            "right": {
                "handTrigger": False,
                "indexTrigger": False,
                "buttonBottom": False,
                "buttonTop": False,
                "thumbStickLeftRight": 0,
                "thumbStickFrontBack": 0,
            },
        }



    def _initialize_vrcontroller_zmq_client(self):
        # Create ZMQ client to request VR Controller information

        addr = f"tcp://{self.zmq_ip}:{self.zmq_port}"
        _context = zmq.Context()
        self.zmq_client = _context.socket(zmq.REQ)
        # self.zmq_client = _context.socket(zmq.SUB)
        self.zmq_client.connect(addr)
        self.zmq_client.setsockopt(zmq.RCVTIMEO, 10000)
        # self.zmq_client.setsockopt_string(zmq.SUBSCRIBE, "")

        self.zmq_timeout_message = f"[Warning] Receive timeout in Demonstration ZMQ Client"

    def _initialize_franka_arm_q_subscriber(self, left_curr_q_topic, right_curr_q_topic):
        # Subscribe current joint configurations
        rospy.Subscriber(left_curr_q_topic, JointState, left_q_callback)
        rospy.Subscriber(right_curr_q_topic, JointState, right_q_callback)

        time.sleep(1)
        if left_q_curr is None or right_q_curr is None:
            print("[Warning] no joint position message received")
        

    def _initialize_xsens_subscriber(self, left_arm_pose_xsens_topic, right_arm_pose_xsens_topic):
        # Receiving data from Xsens and retargeting it to robot side transformation from ee to armbase
        rospy.Subscriber(left_arm_pose_xsens_topic, PoseStamped, self.retargeting, ("left"))
        rospy.Subscriber(right_arm_pose_xsens_topic, PoseStamped, self.retargeting, ("right"))


    def _initialize_arm_command_sender(self, left_arm_control_topic, right_arm_control_topic):        
        self.arm_sender_dict = {
            "left": rospy.Publisher(left_arm_control_topic, PoseStamped, queue_size=1),
            "right": rospy.Publisher(right_arm_control_topic, PoseStamped, queue_size=1)
        }
    
    def _initialize_ee_command_sender(self, left_ee_control_topic, right_ee_control_topic):
        if self.ee_type == "gripper":
            self.ee_sender_dict = {
                "left": rospy.ServiceProxy(left_ee_control_topic, ExecuteFrankaGripperGrasp),
                "right": rospy.ServiceProxy(right_ee_control_topic, ExecuteFrankaGripperGrasp)
            }
        else:
            self.ee_sender_dict = {
                "left": rospy.Publisher(left_ee_control_topic, JointTrajectory, queue_size=1),
                "right": rospy.Publisher(right_ee_control_topic, JointTrajectory, queue_size=1)
            }



    def update_vr_controllor_state(self):
        while True:
            try:
                # construct request
                self.zmq_client.send_string("request")

                if self.zmq_message_type == "json":
                    response = self.zmq_client.recv_json()
                    leftHandTrigger = response["leftHandTrigger"]
                    leftIndexTrigger = response["leftIndexTrigger"]
                    leftButtonX = response["leftButtonX"]
                    leftButtonY = response["leftButtonY"]
                    leftThumbStickX = response["leftThumbStickX"]
                    leftThumbStickY = response["leftThumbStickY"]

                    rightHandTrigger = response["rightHandTrigger"]
                    rightIndexTrigger = response["rightIndexTrigger"]
                    rightButtonA = response["rightButtonA"]
                    rightButtonB = response["rightButtonB"]
                    rightThumbStickX = response["rightThumbStickX"]
                    rightThumbStickY = response["rightThumbStickY"]
                    

                elif self.zmq_message_type == "bytes":
                    response = self.zmq_client.recv()
                    leftHandTrigger, leftIndexTrigger, leftButtonX, leftButtonY, leftThumbStickX, leftThumbStickY, rightHandTrigger, rightIndexTrigger, rightButtonA, rightButtonB, rightThumbStickX, rightThumbStickY = struct.unpack("????ff????ff", response)
                else:

                    raise NotImplementedError("[Error] zmq_message_type Error, exit...")

                # detect Fine-to-Coarse
                if self.vrControllerState["right"]["indexTrigger"]:  # fine
                    self.fine_to_coarse_switch_dict["right"] = not rightIndexTrigger
                if self.vrControllerState["left"]["indexTrigger"]:
                    self.fine_to_coarse_switch_dict["left"] = not leftIndexTrigger


                self.vrControllerState = {
                    "left": {
                        "handTrigger": leftHandTrigger,
                        "indexTrigger": leftIndexTrigger,
                        "buttonBottom": leftButtonX,
                        "buttonTop": leftButtonY,
                        "thumbStickLeftRight": leftThumbStickX,
                        "thumbStickFrontBack": leftThumbStickY,
                    },
                    "right": {
                        "handTrigger": rightHandTrigger,
                        "indexTrigger": rightIndexTrigger,
                        "buttonBottom": rightButtonA,
                        "buttonTop": rightButtonB,
                        "thumbStickLeftRight": rightThumbStickX,
                        "thumbStickFrontBack": rightThumbStickY,
                    },
                }
                self.zmq_rate.sleep()
                

            except zmq.Again:
                print(self.zmq_timeout_message)
        

        
    def retargeting(self, msg, side):
        xsens_wrist_pose = common.sd_pose(msg)
        palm_orn_matrix = xsens_wrist_pose[:3, :3]
        if side == "left":
            delta_palm2wrist = np.array([0, 0.2, 0, 1])
        else:
            delta_palm2wrist = np.array([0, -0.2, 0, 1])
        palm_pos = np.matmul(xsens_wrist_pose, delta_palm2wrist)[:3]
        
        # print(xsens_pos)

        # orientation
        franka_ee2torsoend_orn_matrix = np.dot(palm_orn_matrix, self.R_ee2human_dict[side])
        franka_ee2armbase_orn_matrix = np.dot(self.armbase2torsoend[side][:3, :3].T, franka_ee2torsoend_orn_matrix)
        
        # translation
        # define reference frame in link1 frame
        T_ref2armbase = np.eye(4)
        T_ref2armbase[:3, :3] = self.armbase2torsoend[side][:3, :3].T
        T_ref2armbase[:3, 3] = np.array([0, 0, 0.335])
        
        aug_p = np.ones(4)
        # print(palm_pos)
        # softhand position in link1 frame but the orientation is the same as torso frame
        aug_p[:3] = self.scaling_factor * palm_pos
        # print(self.scaling_factor)

        franka_ee2armbase_pos = np.matmul(T_ref2armbase, aug_p.reshape((4, 1)))[:3, 0]

        # np.ndarray to ros_pose_stamped
        franka_ee2armbase_pose = np.eye(4)
        franka_ee2armbase_pose[:3, :3] = franka_ee2armbase_orn_matrix
        franka_ee2armbase_pose[:3, 3] = franka_ee2armbase_pos

        # controller is working on tcp frame, need to map ee frame to tcp frame
        self.arm_command_dict[side] = np.matmul(franka_ee2armbase_pose, self.T_tcp2ee_dict[side])
        
    def visualize_in_rviz(self):
        step = 0
        verbose = True
        while not rospy.is_shutdown():
            verbose =  (step % 1200 == 0)
            
            # self.update_vr_controllor_state()
            
            if verbose:
                print(f"[Info] Visualization in Rviz")
            
            for side in self.activated_side:
                franka_target_poses = self.generate_arm_target_pose(side)

                for franka_target_pose in franka_target_poses:

                    if franka_target_pose is None:
                        print("[Warning] Retargeted pose is None.")
                        continue
                        # exit()
                    franka_target_pose_in_torsoend = np.matmul(self.armbase2torsoend[side], franka_target_pose)
                    self.tf_checker_dict[side + "_ee2torsoend"].send_tf(common.to_ros_pose_stamped(franka_target_pose_in_torsoend).pose)
                
                    self.ctrl_rate.sleep()
            if verbose:
                step = 0
            step += 1

            self.ctrl_rate.sleep()

    def generate_arm_target_pose(self, side):
        target_pose = None
        target_poses = []
        # print(self.vrControllerState)
        if self.adaptive and self.vrControllerState[side]["indexTrigger"]:
            # print(side, "*************")
            if self.prev_arm_command_dict[side] is None:
                self.prev_arm_command_dict[side] = self.arm_command_dict[side]
            
            # print("*****************")
            R_adaptive = RT.from_euler("XYZ", angles=[0, -self.vrControllerState[side]["thumbStickFrontBack"]*AdaptUnit/2, self.vrControllerState[side]["thumbStickLeftRight"]*AdaptUnit], degrees=True).as_matrix()
            
            
            T_adaptive = np.eye(4)
            T_adaptive[:3, :3] = R_adaptive
            target_pose = np.matmul(self.prev_arm_command_dict[side], T_adaptive)
            target_pose[:3, 3] = self.arm_command_dict[side][:3, 3]
            self.prev_arm_command_dict[side] = target_pose
        else:
            if self.fine_to_coarse_switch_dict[side] and self.prev_arm_command_dict[side] is not None:
                self.fine_to_coarse_switch_dict[side] = False
                rm_waypoints, N_waypoints = self._slerp(rm1=self.prev_arm_command_dict[side][:3, :3], rm2=self.arm_command_dict[side][:3, :3])
                print(f"Fine-to_coarse switch with {N_waypoints}")
                for rm in rm_waypoints:
                    target_pose = np.eye(4)
                    target_pose[:3, :3] = rm
                    target_pose[:3, 3] = self.arm_command_dict[side][:3, 3]
                    target_poses.append(target_pose)
            else:
                target_pose = self.arm_command_dict[side]
            # used if adapting orientation
            self.prev_arm_command_dict[side] = None

        if len(target_poses) == 0:
            target_poses = [target_pose]
        # print(target_poses, "**", side)
        return target_poses
    


    def _slerp(self, rm1, rm2):
        """ SLERP """
        r1 = RT.from_matrix(rm1)
        r2 = RT.from_matrix(rm2)
        axis_angle_rel = (r1.inv() * r2).as_rotvec()

        angle = np.linalg.norm(axis_angle_rel)
        axis = axis_angle_rel / angle


        N = int(np.max(np.ceil(angle / self.delta_angle))) + 1


        if N > 1:
           
            theta_list = np.linspace(0, angle, N)
            rm_waypoints = []
            for theta in theta_list:
                tmp_axis_angle = theta * axis
                rm_waypoints.append((r1*RT.from_rotvec(tmp_axis_angle)).as_matrix())
        else:
            rm_waypoints = [rm2]

        return rm_waypoints, N
    
    def publish_arm_command(self):
        for side in self.activated_side:
            franka_target_poses = self.generate_arm_target_pose(side)
            for franka_target_pose in franka_target_poses:
                if franka_target_pose is None:
                    print("[Warning] Retargeted pose is None.")
                    continue
                    # exit()
                
                arm_msg = common.to_ros_pose_stamped(franka_target_pose)
                self.arm_sender_dict[side].publish(arm_msg)
                self.ctrl_rate.sleep()

    def generate_ee_target_trigger(self, side):

        # send = True
        # close = self.vrControllerState[side]["handTrigger"]
        # self.ee_close_command_dict[side] = close
        send = False
        close = self.vrControllerState[side]["handTrigger"]
        if close != self.ee_close_command_dict[side]:
            send = True
            self.ee_close_command_dict[side] = close
        

        return send


    def publish_ee_command(self, side):
        while True:
            try:
                send = self.generate_ee_target_trigger(side)
                
                close_width = 1. if self.ee_close_command_dict[side] else 0.
                if send:
                    print(f"{side}: {'close' if close_width else 'open'}, {self.ee_close_command_dict[side]}")
                    rospy.set_param(f"{side}_ee_close_width", close_width)
                    if self.ee_type == "gripper":
                        req = ExecuteFrankaGripperGraspRequest(close_width_percentage=close_width, speed_percentage=1, force_percentage=1)
                        self.ee_sender_dict[side].call(req)
                    elif self.ee_type == "softhand":
                        raise NotImplementedError("To be implemented")
                    else:
                        raise NotImplementedError(f"ee_type {self.ee_type} is not supported")
                
                self.ee_rate.sleep()
            except KeyboardInterrupt:
                exit()
                

    def publish_command(self):  
        for side in self.activated_side:
            franka_target_poses = self.generate_arm_target_pose(side)
            for franka_target_pose in franka_target_poses:
                if franka_target_pose is None:
                    print("[Warning] Retargeted pose is None.")
                    continue
                    # exit()
                
                # arm commands
                arm_msg = common.to_ros_pose_stamped(franka_target_pose)
                self.arm_sender_dict[side].publish(arm_msg)


                # ee commands
                EE_cnt[side] += 1
                send = self.generate_ee_target_trigger(side)
                if send:
                    close_width = 1. if self.ee_close_command_dict[side] else 0.
                    rospy.set_param(f"{side}_ee_close_width", close_width)
                    if self.ee_type == "gripper":
                        req = ExecuteFrankaGripperGraspRequest(close_width_percentage=close_width, speed_percentage=1, force_percentage=1)
                        self.ee_sender_dict[side].call(req)
                    elif self.ee_type == "softhand":
                        raise NotImplementedError("To be implemented")
                    else:
                        raise NotImplementedError(f"ee_type {self.ee_type} is not supported")
                else:
                    if EE_cnt[side] % 10 == 0:
                        close_width = 1. if self.ee_close_command_dict[side] else 0.
                        rospy.set_param(f"{side}_ee_close_width", close_width)
                        if self.ee_type == "gripper":
                            req = ExecuteFrankaGripperGraspRequest(close_width_percentage=close_width, speed_percentage=1, force_percentage=1)
                            self.ee_sender_dict[side].call(req)
                        elif self.ee_type == "softhand":
                            raise NotImplementedError("To be implemented")
                        else:
                            raise NotImplementedError(f"ee_type {self.ee_type} is not supported")
                if EE_cnt[side] > 10000:
                    EE_cnt[side] = 0
                self.ctrl_rate.sleep()




    def send_teleop_commands(self):
        step = 0
        verbose = True
        while not rospy.is_shutdown():
            verbose =  (step % 1200 == 0)
            
            # self.update_vr_controllor_state()
            
            if verbose:
                print(f"[Info] Publishing teleoperation commands")
                print("1. Publish arm control commands")
            self.publish_arm_command()

            # if verbose:
            #     print("2. Publish end-effector control commands")
            # self.publish_ee_command()


            # if verbose:
            #     print(f"[Info] Publishing teleoperation commands")
            # self.publish_command()
            
                
            if verbose:
                step = 0
            step += 1

            self.ctrl_rate.sleep()

        

    

        
if __name__ == "__main__":

    try:
        rospy.init_node("teleop_franka")


        configs = {
            "debug": common.get_param("debug"),  # If debug=True, only test the Xsens part (without vr)
            "ctrl_fq": common.get_param("ctrl_fq"),
            "ee_type": common.get_param("ee_type"),

            # ZMQ: receive VR controller reply from Unity
            "zmq_message_type": common.get_param("zmq_message_type"),
            "zmq_ip": common.get_param("zmq_ip"),
            "zmq_port": common.get_param("zmq_port"),

            # CURI: current curi franka joint position
            "left_curr_q_topic": common.get_param("left_curr_q_topic"),
            "right_curr_q_topic": common.get_param("right_curr_q_topic"),
            
            # Xsens: human hand pose 2 shoulder pose
            "left_arm_pose_xsens_topic": common.get_param("left_arm_pose_xsens_topic"),
            "right_arm_pose_xsens_topic": common.get_param("right_arm_pose_xsens_topic"),



            # Arm Control Topic: tcp pose 2 armbase
            "left_arm_control_topic": common.get_param("left_arm_control_topic"),
            "right_arm_control_topic": common.get_param("right_arm_control_topic"),

            # EE Control Topic: gripper or Softhand
            "left_ee_control_topic": common.get_param("left_ee_control_topic"),
            "right_ee_control_topic": common.get_param("right_ee_control_topic")

        }

        assert "armbase" in configs["left_arm_pose_xsens_topic"] and "armbase" in configs["right_arm_pose_xsens_topic"], "Poses from xsens should based in armbase frame"
        
        wrapper = ZMQTeleopWrapper(configs)
        
        rospy.spin()

    except rospy.ROSInterruptException as e:
        print(e)

