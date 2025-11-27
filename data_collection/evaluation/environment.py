import torch
import math
import os
import glob
import numpy as np
import pickle
import time
import rospy
import rostopic
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from geometry_msgs.msg import Pose, PoseStamped
from trajectory_msgs.msg import JointTrajectory
from eeteleop.srv import ExecuteFrankaGripperGrasp, ExecuteFrankaGripperGraspRequest
import matplotlib.pyplot as plt
import pyrealsense2 as rs
import pyzed.sl as sl
import pinocchio as pin
from einops import rearrange
import cv2
from scipy.spatial.transform import Rotation as RT
from scipy.spatial.transform import Slerp


from utility import common
from utility.transform import transformation_matrix_from_pose7d


def get_image(ts, camera_names):
    curr_images = []
    for cam_name in camera_names:
        curr_image = rearrange(ts.observation['images'][cam_name], 'h w c -> c h w')
        curr_images.append(curr_image)
    curr_image = np.stack(curr_images, axis=0)
    curr_image = torch.from_numpy(curr_image / 255.0).float().cuda().unsqueeze(0)
    return curr_image



class Envrironment:
    def __init__(self, ctrl_fq, env_max_reward, norm_stats, extra_timesteps, state_representation, action_representation):
        self._ctrl_fq = ctrl_fq
        self.rate = rospy.Rate(ctrl_fq)
        self.env_max_reward = env_max_reward

        if norm_stats is not None:
            self._max_timesteps = np.max(norm_stats["episode_lens"]) + extra_timesteps
            self.start_configuration = {
                "left_arm_qpos": norm_stats["start_qpos_mean"][:7],
                "right_arm_qpos": norm_stats["start_qpos_mean"][8:15],
                "left_arm_pose": norm_stats["start_pose_mean"][:7],
                "right_arm_pose": norm_stats["start_pose_mean"][8:15],
                "left_ee": norm_stats["start_qpos_mean"][7],
                "right_ee": norm_stats["start_qpos_mean"][-1]
            }
        else:
            self._max_timesteps = 1000 
        
        if state_representation is not None:
            self.state_representation = state_representation
            state_mean = np.array([])
            state_std = np.array([])
            for state_name in state_representation:
                state_mean = np.concatenate((state_mean, norm_stats[f"{state_name}_mean"]))
                state_std = np.concatenate((state_std, norm_stats[f"{state_name}_std"]))
            self.state_pre_process = lambda state: (state - state_mean) / state_std
            self.state_post_process = lambda a: a * state_std + state_mean

        if action_representation is not None:
            self.action_pre_process = lambda action: (action - norm_stats[f'{action_representation}_mean']) / norm_stats[f'{action_representation}_std']
            self.action_post_process = lambda a: a * norm_stats[f'{action_representation}_mean'] + norm_stats[f'{action_representation}_std']
        
    def reset(self):
        # return obs
        raise NotImplementedError("reset function should be implemented by subclass")

    def step(self, action):
        # observation, reward, done, info
        raise NotImplementedError("step function should be implemented by subclass")

    def get_obs(self):
        raise NotImplementedError("get_obs function should be implemented by subclass")

    def render(self):
        raise NotImplementedError("render function should be implemented by subclass")
     
    def is_done(self):
        raise NotImplementedError("is_done function should be implemented by subclass")

    def stop(self):
        raise NotImplementedError("stop function should be implemented by subclass")

    @property
    def max_timesteps(self):
        return self._max_timesteps

    @property
    def ctrl_fq(self):
        return self._ctrl_fq


class InterpolationInterface:
    def __init__(self):
        self.delta_q_rad = 2. / 180. * math.pi
        self.delta_meter = 0.03
        self.delta_angle = 10. / 180 * math.pi



    def interpolation_qpos_hard(self, q_curr, q_target):
        waypoints = []
        delta_q_configuration = q_target - q_curr
        N = int(np.max(np.ceil(np.abs(delta_q_configuration) / self.delta_q_rad))) + 1
        for kk in range(N):
            qs = []
            for ind in range(7):
                sign = 1 if delta_q_configuration[ind] >= 0 else -1
                q_tmp = q_curr[ind] + sign * kk * self.delta_q_rad
                if sign == 1:
                    q_tmp = min(q_tmp, q_target[ind])
                else:
                    q_tmp = max(q_tmp, q_target[ind])
                qs.append(q_tmp)


            qs = np.array(qs)
            waypoints.append(qs)

        return waypoints, N
    

    def interpolation_qpos(self, q_curr, q_target):
        waypoints = []
        delta_q_configuration = q_target - q_curr
        N = int(np.max(np.ceil(np.abs(delta_q_configuration) / self.delta_q_rad))) + 1

        waypoints = np.linspace(q_curr, q_target, N).tolist()

        return waypoints, N
    


    def interpolation_pose7d(self, pose7d_curr, pose7d_target):
        p1 = pose7d_curr[:3]
        p2 = pose7d_target[:3]
        q1 = pose7d_curr[3:]
        q2 = pose7d_target[3:]

        p_waypoints, N_p = self._lerp(p1, p2)
        q_waypoints, N_q = self._slerp(q1, q2)

        print(N_p, "    ", N_q)
        N = max(N_p, N_q)

        p_waypoints = p_waypoints + [p_waypoints[-1]] * (N - N_p)
        q_waypoints = q_waypoints + [q_waypoints[-1]] * (N - N_q)

        # (N, 7)
        waypoints = np.concatenate((np.array(p_waypoints), np.array(q_waypoints)), axis=-1).astype(np.float32)

        # import matplotlib.pyplot as plt

        # plt.plot(np.arange(N), waypoints[:, 0], label='p.x')
        # plt.plot(np.arange(N), waypoints[:, 1], label='p.y')
        # plt.plot(np.arange(N), waypoints[:, 2], label='p.z')
        # plt.plot(np.arange(N), waypoints[:, 3], label='q.x')
        # plt.plot(np.arange(N), waypoints[:, 4], label='q.y')
        # plt.plot(np.arange(N), waypoints[:, 5], label='q.z')
        # plt.plot(np.arange(N), waypoints[:, 6], label='q.w')

        # plt.legend()
        # plt.show()
        waypoints = waypoints.tolist()


        return waypoints, N


    
    def _lerp(self, p1, p2):
        """ LERP """
        N = int(np.max(np.ceil(np.abs(p2-p1) / self.delta_meter))) + 1

        # (N, 3)
        p_waypoints = np.linspace(p1, p2, N).tolist()

        return p_waypoints, N



    def _slerp(self, q1, q2):
        """ SLERP """
        r1 = RT.from_quat(q1)
        r2 = RT.from_quat(q2)
        axis_angle_rel = (r1.inv() * r2).as_rotvec()

        angle = np.linalg.norm(axis_angle_rel)
        axis = axis_angle_rel / angle


        N = int(np.max(np.ceil(angle / self.delta_angle))) + 1


        if N > 1:
           
            theta_list = np.linspace(0, angle, N)
            q_waypoints = []
            for theta in theta_list:
                tmp_axis_angle = theta * axis
                q_waypoints.append((r1*RT.from_rotvec(tmp_axis_angle)).as_quat())
        else:
            q_waypoints = [q2]

        return q_waypoints, N


class CameraInterface:
    def __init__(self, img_height, img_width, camera_fps=30):
        self._img_height = img_height
        self._img_width = img_width
        self.camera_fps = camera_fps

        self.default_rs_serial_dict = {
            "LeftHand": "943222071899",
            "RightHand": "104422070952"
        }

        self.default_zed_serial_dict = {
            "Eye": 37182478,
            # "top": 38709363,
            # "front": 31021548
        }

        self.zed_camera_dict = dict()
        self.realsense_camera_dict = dict()
        
        self.initialize_camera_envinronment()


    @property
    def img_height(self):
        return self._img_height


    @property
    def img_width(self):
        return self._img_width
    

    def initialize_camera_envinronment(self):
        self._multiview_camera_dict = {
            "camLeftEye": None,
            "camRightEye": None,
            "camLeftHand": None,
            "camRightHand": None
        }

        print("[Info] Initialize Camera Envrionment")
        print("1. Initialize zed cameras")
        zed_devices = self.get_all_zed_cameras()
        self.initialize_all_zed_cameras(zed_devices)
        print("    Done")
        print("2. Initialize realsense cameras")
        realsense_devices = self.get_all_realsense_cameras()
        self.initialize_all_realsense_cameras(realsense_devices)
        print("    Done")




    def get_all_zed_cameras(self):
        zed_devices = sl.Camera.get_device_list()
        print(f"Found {len(zed_devices)} ZED cameras:")
        for i, zed in enumerate(zed_devices):
            print(f"ZED {i+1}: SN={zed.serial_number}, Model={zed.camera_model}")
        return zed_devices

    def get_all_realsense_cameras(self):
        ctx = rs.context()
        realsense_devices = ctx.query_devices()
        print(f"Found {len(realsense_devices)} RealSense cameras:")
        for i, dev in enumerate(realsense_devices):
            print(f"RealSense {i+1}: SN={dev.get_info(rs.camera_info.serial_number)}")
        return realsense_devices

    def initialize_all_zed_cameras(self, zed_devices):
        
        opened_num = 0

        for idx, zed_info in enumerate(zed_devices):
            zed = sl.Camera()
            init_params = sl.InitParameters()
            sn = zed_info.serial_number
            init_params.set_from_serial_number(sn)
            init_params.camera_resolution = sl.RESOLUTION.HD1080
            init_params.camera_fps = self.camera_fps
            

            status = zed.open(init_params)
            if status != sl.ERROR_CODE.SUCCESS:
                print(f"Failed to open ZED {idx+1} (SN: {sn})")
                self.shut_down()
                exit()
            else:
                candidate_value_list = list(self.default_zed_serial_dict.values())
                if sn in candidate_value_list:
                    side_ind = candidate_value_list.index(sn)
                    side = list(self.default_zed_serial_dict.keys())[side_ind]
                    
                    opened_num += 1
                    print(f"Successfully open ZED {idx+1}, it is in the {side} side.")
                    self.zed_camera_dict[f"{side}"] = zed
                else:
                    print(f"Successfully open ZED {idx+1}, it is not in any default side.")
                    # self.zed_camera_dict[f"other_{idx}"] = zed
                    exit()

        if opened_num != len(self.default_zed_serial_dict.keys()):
            print("[Error] Not all required zed cameras is opened")
            exit()


    def initialize_all_realsense_cameras(self, realsense_devices):
        opened_num = 0
        for idx, dev in enumerate(realsense_devices):
            pipeline = rs.pipeline()
            config = rs.config()
            sn = dev.get_info(rs.camera_info.serial_number)
            
            config.enable_device(sn)
            config.enable_stream(rs.stream.color, self.img_width, self.img_height, rs.format.bgr8, self.camera_fps)
            
            try:
                for side, value in self.default_rs_serial_dict.items():
                    if value == sn:
                        pipeline.start(config)
                        print(f"Successfully started RealSense {idx}, it is in the {side} side.")
                        self.realsense_camera_dict[f"{side}"] = pipeline
                        opened_num += 1
            except Exception as e:
                print(f"Failed to start RealSense {idx}: {e}")
                self.shut_down()
                exit()
        if opened_num != len(self.default_rs_serial_dict.keys()):
            print("[Error] Not all required realsense cameras is opened")
            exit()
             
    def capture_zed_images(self):
        # if not vis:
        #     cv2.destroyAllWindows()
        for side, camera in self.zed_camera_dict.items():
            left_frame = sl.Mat()
            right_frame = sl.Mat()
            while True:
                if camera.grab() == sl.ERROR_CODE.SUCCESS:
                    # left image
                    camera.retrieve_image(left_frame, sl.VIEW.LEFT)
                    # right image
                    camera.retrieve_image(right_frame, sl.VIEW.RIGHT)

                    # image to ndarray, bgr, uint8 ndaaray
                    left_image = left_frame.get_data()[..., :3]
                    right_image = right_frame.get_data()[..., :3]

                    tmp =  400
                    
                    cropped_img_shape = (tmp, int((1920 - (1080-tmp) * 4. / 3.) / 2.) )
                    # print(left_image.shape)
                    processed_left_eye = np.ascontiguousarray(left_image)[cropped_img_shape[0]:, cropped_img_shape[1]:-cropped_img_shape[1]]
                    processed_right_eye = np.ascontiguousarray(right_image)[cropped_img_shape[0]:, cropped_img_shape[1]:-cropped_img_shape[1]]
                    # print(processed_left_eye.shape)
                    self._multiview_camera_dict[f"camLeft{side}"] = cv2.resize(processed_left_eye, (self.img_width, self.img_height))
                    self._multiview_camera_dict[f"camRight{side}"] = cv2.resize(processed_right_eye, (self.img_width, self.img_height))
                    
                    break
                else:
                    print(f"[Warning] grab {side} failed")

    

    def capture_realsense_images(self):
        for side, camera in self.realsense_camera_dict.items():
            while True:
                frames = camera.wait_for_frames()
                color_frame = frames.get_color_frame()

                if not color_frame:
                    print(f"[Warning] {side} realsense images are not ready.", end='\r') 
                    continue
                
                # frame to ndarray
                color_image = np.asanyarray(color_frame.get_data())
                self._multiview_camera_dict[f"cam{side}"] = color_image
                break
            
    
    def shutdown_cameras(self):
        for zed in self.zed_camera_dict.values():
            zed.close()

        for rs in self.realsense_camera_dict.values():
            rs.stop()



class RobotInterface(InterpolationInterface):
    def __init__(self, arm_qpos_control, ee_type, enable_ee, robot_state_config, robot_control_config, robot_arm_urdf="/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/franka_arm.urdf"):
        InterpolationInterface.__init__(self)
        
        self.ee_type = ee_type
        self.arm_model = pin.buildModelFromUrdf(robot_arm_urdf)
        """
            - left_arm_qpos: topic name
            - right_arm_qpos: topic name
            - left_arm_pose: topic name
            - right_arm_pose: topic name
            - left_ee: topic name
            - right_ee: topic name
        """
        self.robot_state_config = robot_state_config
        self.robot_control_config = robot_control_config
    
        self._bimanual_state_dict = {
            "left_arm_qpos": None,
            "right_arm_qpos": None,
            "left_arm_pose": None,
            "right_arm_pose": None,
            "left_ee": None,
            "right_ee": None
        }

        self.arm_qpos_control = arm_qpos_control
        self.enable_ee_control = enable_ee


        self.ee_close_threshold = 0.036
        self.left_ee_open = None
        self.right_ee_open = None

        self.initialize_robot_environment()

    def initialize_robot_environment(self):
        print("[Info] Initialize Robot Envrionment")
        print("1. Create subscribe to left arm qpos topic")
        self._initialize_subscriber_to_keyname(keyname="left_arm_qpos")
        print("    Done")
        print("2. Create subscribe to right arm qpos topic")
        self._initialize_subscriber_to_keyname(keyname="right_arm_qpos")
        print("    Done")
        print("3. Create subscribe to left arm pose topic")
        self._initialize_subscriber_to_keyname(keyname="left_arm_pose")
        print("    Done")
        print("4. Create subscribe to right arm pose topic")
        self._initialize_subscriber_to_keyname(keyname="right_arm_pose")
        print("    Done")
        print("5. Create subscribe to left end-effector open width")
        if self.enable_ee_control:
            self._initialize_subscriber_to_keyname(keyname="left_ee")
        else:
            print("[Warning] Skip! ee controller is not enabled")
        print("    Done")
        print("6. Create subscribe to right end-effector open width")
        if self.enable_ee_control:
            self._initialize_subscriber_to_keyname(keyname="right_ee")
        else:
            print("[Warning] Skip! ee controller is not enabled")
        print("    Done")
        print("7. Create command sender to arms")
        self._initialize_arm_command_sender()
        print("    Done")
        print("8. Create command sender to arms")
        if self.enable_ee_control:
            self._initialize_ee_command_sender()
        else:
            print("ee controller is not enabled")
        print("    Done")

    def _initialize_subscriber_to_keyname(self, keyname):
        topic_name = self.robot_state_config[keyname]
        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_arm_command_sender(self):        
        self.arm_sender_msg_type_dict = {
            "left": self.get_msg_type_from_topic_name(self.robot_control_config["left_arm"]),
            "right": self.get_msg_type_from_topic_name(self.robot_control_config["right_arm"])
        }
        self.arm_sender_dict = {
            "left": rospy.Publisher(self.robot_control_config["left_arm"], self.arm_sender_msg_type_dict["left"], queue_size=1),
            "right": rospy.Publisher(self.robot_control_config["right_arm"], self.arm_sender_msg_type_dict["right"], queue_size=1)
        }
    
    def _initialize_ee_command_sender(self):
        if self.ee_type == "gripper":
            self.ee_sender_dict = {
                "left": rospy.ServiceProxy(self.robot_control_config["left_ee"], ExecuteFrankaGripperGrasp),
                "right": rospy.ServiceProxy(self.robot_control_config["right_ee"], ExecuteFrankaGripperGrasp)
            }
        else:
            self.ee_sender_dict = {
                "left": rospy.Publisher(self.robot_control_config["left_ee"], JointTrajectory, queue_size=1),
                "right": rospy.Publisher(self.robot_control_config["right_ee"], JointTrajectory, queue_size=1)
            }


    def run_subscriber(self, keyname, topic_name, topic_msg_type, callback):
        rospy.Subscriber(topic_name, topic_msg_type, callback, callback_args=keyname)

    def callback(self, msg, keyname):
        self._bimanual_state_dict[keyname] = self.parsing_msg_to_action(msg)

    def get_msg_type_from_topic_name(self, topic_name):
        return rostopic.get_topic_class(topic_name, blocking=True)[0]

    def parsing_msg_to_action(self, msg):
        if isinstance(msg, JointState):
            a = np.array(msg.position, dtype=np.float32)
        elif isinstance(msg, JointTrajectory):
            a = np.array(msg.points[-1].positions, dtype=np.float32)
        elif isinstance(msg, Float64):
            a = np.array([msg.data/2], dtype=np.float32)
        elif isinstance(msg, Pose):
            a = np.array([msg.position.x, msg.position.y, msg.position.z, msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w], dtype=np.float32)
        elif isinstance(msg, PoseStamped):
            a = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w], dtype=np.float32)
        
        else:
            raise NotImplementedError(f"NOT support for msg of type {type(msg)}")

        return a
        

    def _send_bimanual_arm_command(self, arm_commands, interpolate=False, debug=False):
        if not interpolate:
            left_arm_command_list = [arm_commands["left"]]
            right_arm_command_list = [arm_commands["right"]]
            N_interpolation = 1
        else:
            if self.arm_qpos_control:
                left_arm_command_list, N_left = self.interpolation_qpos(q_curr=self._bimanual_state_dict["left_arm_qpos"], q_target=arm_commands["left"])
                right_arm_command_list, N_right = self.interpolation_qpos(q_curr=self._bimanual_state_dict["right_arm_qpos"], q_target=arm_commands["right"])
            else:
                left_arm_command_list, N_left = self.interpolation_pose7d(pose7d_curr=self._bimanual_state_dict["left_arm_pose"], pose7d_target=arm_commands["left"])
                right_arm_command_list, N_right = self.interpolation_pose7d(pose7d_curr=self._bimanual_state_dict["right_arm_pose"], pose7d_target=arm_commands["right"])

            N_interpolation = max(N_left, N_right)
            left_arm_command_list = left_arm_command_list + [left_arm_command_list[-1]] * (N_interpolation-N_left)
            right_arm_command_list = right_arm_command_list + [right_arm_command_list[-1]] * (N_interpolation-N_right)

        for cnt, (left_arm_command, right_arm_command) in enumerate(zip(left_arm_command_list, right_arm_command_list)):
            if self.arm_qpos_control:
                left_arm_msg = self.create_joint_msg(left_arm_command)
                right_arm_msg = self.create_joint_msg(right_arm_command)
                # print(right_arm_command)
            
            else:
                left_T = transformation_matrix_from_pose7d(left_arm_command)
                right_T = transformation_matrix_from_pose7d(right_arm_command)
                
                if isinstance(self.arm_sender_msg_type_dict["left"](), Pose):
                    left_arm_msg = common.to_ros_pose(left_T)
                    right_arm_msg = common.to_ros_pose(right_T)
                elif isinstance(self.arm_sender_msg_type_dict["left"](), PoseStamped):
                    left_arm_msg = common.to_ros_pose_stamped(left_T)
                    right_arm_msg = common.to_ros_pose_stamped(right_T)
                else:
                    raise NotImplementedError(f"No support for arm sender msg type {self.arm_sender_msg_type_dict['left']}")
 
            if debug:
                flag = input(f"\t{cnt+1}/{N_interpolation} Next point? input 'q' to exit...")
                if flag != 'q':
                    self.arm_sender_dict["left"].publish(left_arm_msg)
                    self.arm_sender_dict["right"].publish(right_arm_msg)
                else:
                    exit()
            else:
                self.arm_sender_dict["left"].publish(left_arm_msg)
                self.arm_sender_dict["right"].publish(right_arm_msg)
                


    def _send_bimanual_gripper_command(self, ee_commands):
        left_ee_q_command = ee_commands["left"]
        right_arm_q_command = ee_commands["right"]
        
        left_close = left_ee_q_command < self.ee_close_threshold
        left_close_width = 1. if left_close else 0.
        right_close = right_arm_q_command < self.ee_close_threshold
        right_close_width = 1. if right_close else 0.

        if (self.left_ee_open and left_close) or (not self.left_ee_open and not left_close):
            if self.ee_type == "gripper":
                req = ExecuteFrankaGripperGraspRequest(close_width_percentage=left_close_width, speed_percentage=1, force_percentage=1)
                self.ee_sender_dict["left"].call(req)
                self.left_ee_open = not self.left_ee_open
            elif self.ee_type == "softhand":
                raise NotImplementedError("To be implemented")
            else:
                raise NotImplementedError(f"ee_type {self.ee_type} is not supported")
            

        if (self.right_ee_open and right_close) or (not self.right_ee_open and not right_close):
            if self.ee_type == "gripper":
                req = ExecuteFrankaGripperGraspRequest(close_width_percentage=right_close_width, speed_percentage=1, force_percentage=1)
                self.ee_sender_dict["right"].call(req)
                self.right_ee_open = not self.right_ee_open
            elif self.ee_type == "softhand":
                raise NotImplementedError("To be implemented")
            else:
                raise NotImplementedError(f"ee_type {self.ee_type} is not supported")
            

    def fk(self, q):
        data = self.arm_model.createData()
        pin.forwardKinematics(self.arm_model, data, q)

        # all poses are related to the base frame
        # oMi[0] pose of link0 (base), (joint1) oMi[1] link1, (joint2) oMi[2] link2, ..., (last joint) oMi[-1] last actuated joint connected to the link 
        return data.oMi[-1].translation, data.oMi[-1].rotation

    def create_joint_msg(self, q):

        joint_names = ["panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4", "panda_joint5", "panda_joint6", "panda_joint7"]
        _joint_msg = JointState()
        _joint_msg.name = joint_names
        _joint_msg.position = q
        return _joint_msg


class RealEnvironment(Envrironment, RobotInterface, CameraInterface):
    def __init__(self, 
                 # Environment
                 ctrl_fq,
                 env_max_reward,
                 norm_stats, 
                 extra_timesteps, 
                 state_representation,
                 action_representation,

                 # RobotInterface
                 arm_qpos_control,
                 ee_type,
                 enable_ee,
                 robot_state_config,
                 robot_control_config,
                 # CameraInterface
                 camera_names,
                 img_height, 
                 img_width, 
                 ):
        Envrironment.__init__(self, ctrl_fq, env_max_reward, norm_stats, extra_timesteps, state_representation, action_representation)
        RobotInterface.__init__(self, arm_qpos_control, ee_type, enable_ee, robot_state_config, robot_control_config)
        CameraInterface.__init__(self, img_height, img_width)
        self.camera_names = camera_names

    def replay_record_action(self, filepath):
        with open(filepath, "rb") as f:
            episode = pickle.load(f)


        # left_pose_name = "left_pose"
        # right_pose_name = "right_pose"
        left_pose_name = "left_expected_pose"
        right_pose_name = "right_expected_pose"
        self.start_configuration["left_arm_qpos"] = episode[0]["left"][:-1]
        self.start_configuration["right_arm_qpos"] = episode[0]["right"][:-1]
        self.start_configuration["left_arm_pose"] = episode[0][left_pose_name][:-1]
        self.start_configuration["right_arm_pose"] = episode[0][right_pose_name][:-1]


        self.left_ee_open = episode[0]["left"][-1] >= self.ee_close_threshold
        self.right_ee_open = episode[0]["right"][-1] >= self.ee_close_threshold

        
        self.move_to_start_configuration()
        while True:
            flag = input("Ready to replay this episode? input 'q' to exit...")
            if flag != 'q':
                break

        episode_len = len(episode)
        for ind in range(episode_len):
            print(f"Moving to step {ind}/{episode_len}")
            data = episode[ind]

            if self.arm_qpos_control:
                arm_commands = {
                    "left": data["left"][:7],
                    "right": data["right"][:7],
                }

                self._send_bimanual_arm_command(arm_commands, interpolate=True)
            else:
                arm_commands = {
                    "left": data[left_pose_name][:7],
                    "right": data[right_pose_name][:7],
                }


            self._send_bimanual_arm_command(arm_commands, interpolate=False, debug=False)


            if self.enable_ee_control:

                ee_commands = {
                    "left": data["left"][-1],
                    "right": data["right"][-1],
                }

                self._send_bimanual_gripper_command(ee_commands)

            self.rate.sleep()


    def replay_demonstration(self, episode_root, save_episode=False, debug=True):

        episode_len = len(glob.glob(os.path.join(episode_root, f"obs_*.pkl")))
        self.start_configuration = dict()
        with open(os.path.join(episode_root, f"obs_0.pkl"), "rb") as f:
            data = pickle.load(f)
        
        # left_pose_name = "left_pose"
        # right_pose_name = "right_pose"
        left_pose_name = "left_expected_pose"
        right_pose_name = "right_expected_pose"
        self.start_configuration["left_arm_qpos"] = data["bimanual"]["left"][:-1]
        self.start_configuration["right_arm_qpos"] = data["bimanual"]["right"][:-1]
        self.start_configuration["left_arm_pose"] = data["bimanual"][left_pose_name][:-1]
        self.start_configuration["right_arm_pose"] = data["bimanual"][right_pose_name][:-1]
        self.start_configuration["right_ee"] = 1
        self.start_configuration["left_ee"] = 1

        self.left_ee_open = data["bimanual"]["left"][-1] >= self.ee_close_threshold
        self.right_ee_open = data["bimanual"]["right"][-1] >= self.ee_close_threshold

        
        self.move_to_start_configuration()
        while True:
            flag = input("Ready to replay this episode? input 'q' to exit...")
            if flag != 'q':
                break
        
        if save_episode:
            replay_save_root = os.path.join(os.path.dirname(os.path.dirname(self.stats_filepath)), "videos", os.path.basename(self.stats_filepath).split(".")[0], os.path.basename(episode_root), "replay")

            if not os.path.exists(replay_save_root):
                os.mkdir(replay_save_root)
            # 初始化视频写入器
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # 编码格式（MP4）
            left_eye_video_writer = cv2.VideoWriter(os.path.join(replay_save_root, "camLeftEye.mp4"), fourcc, 15, (640, 480))
            right_eye_video_writer = cv2.VideoWriter(os.path.join(replay_save_root, "camRightEye.mp4"), fourcc, 15, (640, 480))
            left_hand_video_writer = cv2.VideoWriter(os.path.join(replay_save_root, "camLeftHand.mp4"), fourcc, 15, (640, 480))
            right_hand_video_writer = cv2.VideoWriter(os.path.join(replay_save_root, "camRightHand.mp4"), fourcc, 15, (640, 480))
            all_video_writer = cv2.VideoWriter(os.path.join(replay_save_root, "camAll.mp4"), fourcc, 15, (640*4, 480))


        for step_ind in range(episode_len):
            print(f"Moving to step {step_ind}/{episode_len}")

            with open(os.path.join(episode_root, f"obs_{step_ind}.pkl"), "rb") as f:
                data = pickle.load(f)


            if save_episode:
                mv_cam_images = self._get_captured_images()

                anotation_text = str(step_ind)
                left_eye_video_writer.write(self._put_text_annotation_in_frame(mv_cam_images[0], anotation_text))
                right_eye_video_writer.write(self._put_text_annotation_in_frame(mv_cam_images[1], anotation_text))
                left_hand_video_writer.write(self._put_text_annotation_in_frame(mv_cam_images[2], anotation_text))
                right_hand_video_writer.write(self._put_text_annotation_in_frame(mv_cam_images[3], anotation_text))
                all_video_writer.write(self._put_text_annotation_in_frame(np.concatenate((mv_cam_images[0],mv_cam_images[1],mv_cam_images[2],mv_cam_images[3]), axis=1), anotation_text))
            
            if self.arm_qpos_control:
                arm_commands = {
                    "left": data["bimanual"]["left"][:7],
                    "right": data["bimanual"]["right"][:7],
                }

                self._send_bimanual_arm_command(arm_commands, interpolate=True)
            else:
                arm_commands = {
                    "left": data["bimanual"][left_pose_name][:7],
                    "right": data["bimanual"][right_pose_name][:7],
                }


            if debug:
                self._send_bimanual_arm_command(arm_commands, interpolate=True, debug=True)
            else:
                self._send_bimanual_arm_command(arm_commands, interpolate=False, debug=False)


            if self.enable_ee_control:

                ee_commands = {
                    "left": data["bimanual"]["left"][-1],
                    "right": data["bimanual"]["right"][-1],
                }

                self._send_bimanual_gripper_command(ee_commands)

            self.rate.sleep()
        
        if save_episode:
            left_eye_video_writer.release()
            right_eye_video_writer.release()
            left_hand_video_writer.release()
            right_hand_video_writer.release()


    def _put_text_annotation_in_frame(self, frame, text):
        font = cv2.FONT_HERSHEY_SIMPLEX  # 字体样式
        font_size = 2
        font_color = (255, 255, 255)  # rgb
        font_bold = 2
        cv2.putText(
            frame,
            text,
            (30, 60),
            font,
            font_size,
            font_color,
            font_bold,
            cv2.LINE_AA
        )

        return frame
    



    def reset(self):
        # return obs
        self.step_ind = 0
        self._prev_arm_commands = None
        if self.enable_ee_control:
            self.left_ee_open = self._bimanual_state_dict["left_ee"] >= self.ee_close_threshold
            self.right_ee_open = self._bimanual_state_dict["right_ee"] >= self.ee_close_threshold
        self.move_to_start_configuration()
        obs = self.get_obs()

        return obs

    def step(self, action, debug=False):
        # observation, reward, done, info
        self.step_ind += 1
        
        raw_action = self.action_post_process(action.squeeze().detach().cpu().numpy())
        arm_commands = {
            "left": raw_action[:7],
            "right": raw_action[8:15]
        }
        # print(arm_commands)

        if debug:
            self._send_bimanual_arm_command(arm_commands, interpolate=True, debug=True)
        else:
            self._send_bimanual_arm_command(arm_commands, interpolate=False, debug=False)

        if self.enable_ee_control:
            ee_commands = {
                "left": raw_action[7],
                "right": raw_action[-1]
            }
            self._send_bimanual_gripper_command(ee_commands)

        time.sleep(1./self.ctrl_fq)


        obs = self.get_obs()
        done = self.is_done(arm_commands)

        reward = 0
        self._prev_arm_commands = arm_commands
        info = None

        return obs, reward, done, info

    def _get_captured_images(self):
        self.capture_zed_images()
        self.capture_realsense_images()

        # retrieve camera observations: bgr
        mv_cam_images = []
        # while True:
        #     for cam_name, image in self._multiview_camera_dict.items():
        #         print(cam_name)
        #         cv2.imshow(cam_name, image)
        #         cv2.waitKey(1)


        for cam_name in self.camera_names:
            mv_cam_images.append(self._multiview_camera_dict[cam_name])
            # cv2.imshow(cam_name, self._multiview_camera_dict[cam_name])
            # print(self._multiview_camera_dict[cam_name])

        mv_cam_images = np.stack(mv_cam_images, axis=0)


        return mv_cam_images



    def get_obs(self):

        mv_cam_images = self._get_captured_images()
        

        # retrieve qpos observations: qpos
        robot_state = np.array([])

        for state_name in self.state_representation:
            # print(self._bimanual_state_dict[f'left_arm_{state_name}'])
            # print(self._bimanual_state_dict['left_ee'])
            # print(self._bimanual_state_dict[f'right_arm_{state_name}'])
            # print(self._bimanual_state_dict['right_ee'])
            state_block = np.concatenate((self._bimanual_state_dict[f'left_arm_{state_name}'], self._bimanual_state_dict['left_ee'], self._bimanual_state_dict[f'right_arm_{state_name}'], self._bimanual_state_dict['right_ee']))
            robot_state = np.concatenate((robot_state, state_block))

        
        # construct observations
        image_data = torch.from_numpy(mv_cam_images)
        image_data = torch.einsum('k h w c -> k c h w', image_data)
        
        # normalize image and change dtype to float
        image_data = image_data / 255.0
        
        robot_data = torch.from_numpy(robot_state).float()
        robot_data = self.state_pre_process(robot_data).float()


        return image_data, robot_data
    


    def move_to_start_configuration(self):

        if self.arm_qpos_control:
            arm_commands = {
                "left": self.start_configuration["left_arm_qpos"],
                "right": self.start_configuration["right_arm_qpos"]
            }
        else:
            arm_commands = {
                "left": self.start_configuration["left_arm_pose"],
                "right": self.start_configuration["right_arm_pose"]
            }
        # arm_commands = {
        #     "left": self._bimanual_state_dict["left_arm"],
        #     "right": np.array([0.1220556, -0.354089, -0.465182, -1.98767, -1.83308, 2.92834, 1.685548])
        # }


        self._send_bimanual_arm_command(arm_commands, interpolate=True, debug=True)

        if self.enable_ee_control:

            ee_commands = {
                "left": self.start_configuration["left_ee"],
                "right": self.start_configuration["right_ee"]
            }

            self._send_bimanual_gripper_command(ee_commands)


    def render(self):
        pass
     
    def is_done(self, arm_commands):
        too_small_movements = False
        if self._prev_arm_commands is not None:
            if np.linalg.norm(arm_commands["left"]-self._prev_arm_commands["left"]) < 1e-3 or np.linalg.norm(arm_commands["right"]-self._prev_arm_commands["right"]) < 1e-3:
                too_small_movements = True
        return too_small_movements or self.step_ind >= self.max_timesteps

    def reward_function(self, done):
        if done:
            flag = input("Episode is done, if failed, input q, otherwise, please input other keys")
            if flag == 'q':
                return 0
            else:
                return self.env_max_reward
        else:
            return 0

    def stop(self):
        
        self.shutdown_cameras()



def make_env():
    pass





        # robot_state_config = {
        #     "left_arm": left_arm_joint_msg_param,
        #     "right_arm": right_arm_joint_msg_param,
        #     "left_ee": left_ee_open_width_topic,
        #     "right_ee": right_ee_open_width_topic
        # }