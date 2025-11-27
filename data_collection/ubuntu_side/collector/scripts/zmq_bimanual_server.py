#!/usr/bin/python3.8
import pickle
import threading
from typing import Any, Dict
import numpy as np
import time
import copy
import zmq
import rospy
import rostopic
from geometry_msgs.msg import PoseStamped, PoseArray, Pose
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from trajectory_msgs.msg import JointTrajectory

from utility import common

from configs import *


class BimanualActionParser:
    def __init__(self):
        rospy.init_node("BimanualZMQServer")

        self._bimanual_state_dict = {
            "left_arm_qpos": None,
            "right_arm_qpos": None,
            "left_arm_pose": None,
            "right_arm_pose": None,
            "left_arm_expected_pose": None,
            "right_arm_expected_pose": None,
            "left_ee": None,
            "right_ee": None
        }

    def initialize_bimanual_zmq_server(self):
        print("[Info] Initialize Robot ZMQ Server Running Conditions")
        print("1. Create subscribe to left arm joint topic")
        self._initialize_left_arm_joint_subscribe()
        print("    Done")
        print("2. Create subscribe to right arm joint topic")
        self._initialize_right_arm_joint_subscribe()
        print("    Done")

        print("3. Create subscribe to left arm pose topic")
        self._initialize_left_arm_pose_subscribe()
        print("    Done")
        print("4. Create subscribe to right arm pose topic")
        self._initialize_right_arm_pose_subscribe()
        print("    Done")

        print("5. Create subscribe to left arm expected pose topic")
        self._initialize_left_arm_expected_pose_subscribe()
        print("    Done")
        print("6. Create subscribe to right arm expected pose topic")
        self._initialize_right_arm_expected_pose_subscribe()
        print("    Done")

        print("7. Create subscribe to left end-effector open width")
        self._initialize_left_ee_open_width_subscribe()
        print("    Done")
        print("8. Create subscribe to right end-effector open width")
        self._initialize_right_ee_open_width_subscribe()
        print("    Done")

    def _initialize_left_arm_joint_subscribe(self):
        # robot left franka arm joint
        keyname = "left_arm_qpos"
        topic_name = common.get_param(Default_Robot_Left_Arm_joint_Msg_Param)

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_right_arm_joint_subscribe(self):
        # robot right franka arm joint
        keyname = "right_arm_qpos"
        topic_name = common.get_param(Default_Robot_Right_Arm_joint_Msg_Param)

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()
            
        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

            
    def _initialize_left_arm_pose_subscribe(self):
        # robot left franka arm joint
        keyname = "left_arm_pose"
        topic_name = Default_Robot_Left_Arm_Pose_Topic

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_right_arm_pose_subscribe(self):
        # robot right franka arm joint
        keyname = "right_arm_pose"
        topic_name = Default_Robot_Right_Arm_Pose_Topic

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()
            
        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()


    def _initialize_left_arm_expected_pose_subscribe(self):
        # robot left franka arm joint
        keyname = "left_arm_expected_pose"
        topic_name = Default_Robot_Left_Arm_Expected_Pose_Topic

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_right_arm_expected_pose_subscribe(self):
        # robot right franka arm joint
        keyname = "right_arm_expected_pose"
        topic_name = Default_Robot_Right_Arm_Expected_Pose_Topic

        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()
            
        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_left_ee_open_width_subscribe(self):
        keyname = "left_ee"
        topic_name = Default_EE_Left_Open_Width_Topic
        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()
            
    def _initialize_right_ee_open_width_subscribe(self):
        keyname = "right_ee"
        topic_name = Default_EE_Right_Open_Width_Topic
        if topic_name is None:
            print(f"Failed: ros parameter {topic_name} does not exist")
            exit()

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)

        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self._bimanual_state_dict[keyname] is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def run_subscriber(self, keyname, topic_name, topic_msg_type, callback):
        rospy.Subscriber(topic_name, topic_msg_type, callback, callback_args=keyname)

    def callback(self, msg, keyname):
        if "arm" in keyname:
            self._bimanual_state_dict[keyname] = self.parsing_msg_to_action(msg)
        elif "ee" in keyname:
            self._bimanual_state_dict[keyname] = self.parsing_msg_to_action(msg)
        else: 
            raise NotImplementedError(f"keyname {keyname} is not supported")

    def get_msg_type_from_topic_name(self, topic_name):
        return rostopic.get_topic_class(topic_name, blocking=True)[0]

    def parsing_msg_to_action(self, msg):
        if isinstance(msg, JointState):
            a = np.array(msg.position, dtype=np.float32)
        elif isinstance(msg, JointTrajectory):
            a = np.array(msg.points[-1].positions, dtype=np.float32)
        elif isinstance(msg, Pose):
            a = np.array(np.array([msg.position.x, msg.position.y, msg.position.z, msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w]), dtype=np.float32)
        elif isinstance(msg, PoseStamped):
                    a = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w], dtype=np.float32)
                
        elif isinstance(msg, Float64):
            a = np.array([msg.data/2], dtype=np.float32)
        else:
            raise NotImplementedError(f"NOT support for msg of type {type(msg)}")

        return a
        

class BimanualZMQServer(BimanualActionParser):
    def __init__(self, ip=None, port=6000, timeout_ms=1000):
        super().__init__()
        if ip is None:
            import socket
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()

        self.initialize_bimanual_zmq_server()

        # ZMQ environment
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REP)
        addr = f"tcp://{ip}:{port}"
        
        self._socket.bind(addr)
        print(f"BimanualZMQServer binding to {addr}")

        self._stop_event = threading.Event()
        self._timout_message = f"[Warning] Receive request timeout in RobotZMQServer"
        self.timeout_ms = timeout_ms


    def serve(self) -> None:
        """Serve the robot bimanual proprioceptive states over ZMQ."""
        self._socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)  # Set timeout to 300 (default) ms
        while not self._stop_event.is_set():
            try:
                # Wait for next request from client
                message = self._socket.recv()
                print("BimanualZMQServer receiving request")
                request = pickle.loads(message)

                # Call the corresponding method based on the request
                method = request.get("method")
                # args = request.get("args", {})
                result: dict
                if method == "robot_bimanual_motion_states":
                    result = self._get_robot_bimanual_motion_states()
                elif method == "all_motion_states":
                    result = self._get_all_motion_states()
                else:
                    raise NotImplementedError(
                        f"Invalid method: {method}"
                    )
                # print(self._bimanual_state_dict["right_ee"], "  ", self._bimanual_state_dict["left_ee"])
                result.update({"timestep": time.time()})
                self._socket.send(pickle.dumps(result))
            except zmq.Again:
                print(self._timout_message, end='\r')
                # Timeout occurred, check if the stop event is set
            except Exception as e:
                print((f"Interrupt by {e}"))
                self.stop()

    def stop(self) -> None:
        """Signal the server to stop serving."""
        self._stop_event.set()
        


    def _get_robot_bimanual_motion_states(self):
        bimanual_state = copy.deepcopy(self._bimanual_state_dict)
        # print(bimanual_state)
        curr_obs = {
            "left": np.concatenate((bimanual_state["left_arm_qpos"], bimanual_state["left_ee"])),
            "right": np.concatenate((bimanual_state["right_arm_qpos"], bimanual_state["right_ee"])),
            "left_pose": np.concatenate((bimanual_state["left_arm_pose"], bimanual_state["left_ee"])),
            "right_pose": np.concatenate((bimanual_state["right_arm_pose"], bimanual_state["right_ee"])),
            "left_expected_pose": np.concatenate((bimanual_state["left_arm_expected_pose"], bimanual_state["left_ee"])),
            "right_expected_pose": np.concatenate((bimanual_state["right_arm_expected_pose"], bimanual_state["right_ee"])),
        }
        return curr_obs


    def _get_all_motion_states(self):
        curr_obs = dict()

        curr_obs.update(self._get_robot_bimanual_motion_states())
        return curr_obs



def launch_bimanual_zmq_server(host):

    server = BimanualZMQServer(ip=host["ip"], port=host["port"])
    print(f"Starting RobotZMQServer {host['ip']} on port {host['port']}")
    try:
        server.serve()
    except KeyboardInterrupt:
        print("Ctrl+C pressed, shutting down...")
        server.stop()



if __name__ == "__main__":
    host = Robot_ZMQ_Hosts["bimanual"]
    launch_bimanual_zmq_server(host)