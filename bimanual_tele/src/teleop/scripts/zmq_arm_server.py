#!/usr/bin/python3.8
import pickle
import threading
from typing import Any, Dict
import numpy as np
import time
import math
import json
import zmq
import rospy
import rostopic
from geometry_msgs.msg import PoseStamped, PoseArray, Pose
from sensor_msgs.msg import JointState

from trajectory_msgs.msg import JointTrajectory

from utility import common

from zmq_configs import *


class ArmATransformParser:
    def __init__(self):
        rospy.init_node("ArmZMQServer")

        self._arm_tcp_position_dict = {
            "left": None,
            "right": None
        }
        self._left_tcp_position = None
        self._right_tcp_position = None

    def initialize_arm_zmq_server(self):
        print("[Info] Initialize Arm ZMQ Server Running Conditions")
        print("1. Create subscribe to left arm Cartesian topic")
        self._initialize_left_arm_Cartesian_subscribe()
        print("    Done")
        print("2. Create subscribe to right arm Cartesian topic")
        self._initialize_right_arm_Cartesian_subscribe()
        print("    Done")

    def _initialize_left_arm_Cartesian_subscribe(self):
        # robot left franka arm joint
        keyname = "left"
        topic_name = Default_Robot_Left_Arm_Pose_Topic

        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self.left_tcp_position is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def _initialize_right_arm_Cartesian_subscribe(self):
        # robot right franka arm joint
        keyname = "right"
        topic_name = Default_Robot_Right_Arm_Pose_Topic
            
        topic_msg_type = self.get_msg_type_from_topic_name(topic_name)


        self.run_subscriber(keyname, topic_name, topic_msg_type, self.callback)
        time.sleep(1)

        if self.right_tcp_position is None:
            print(f"Failed: No message recived from ros topic {topic_name}")
            exit()

    def run_subscriber(self, keyname, topic_name, topic_msg_type, callback):
        rospy.Subscriber(topic_name, topic_msg_type, callback, callback_args=keyname)

    def callback(self, msg, keyname):
        if keyname == "left":
            self._left_tcp_position = self.parsing_msg_to_position(msg, keyname)
        elif keyname == "right":
            self._right_tcp_position = self.parsing_msg_to_position(msg, keyname)
        else:
            raise NotImplementedError(f"Error: {keyname}")

    def get_msg_type_from_topic_name(self, topic_name):
        return rostopic.get_topic_class(topic_name, blocking=True)[0]

    def parsing_msg_to_position(self, msg, keyname):
        if isinstance(msg, Pose):
            T_tcp2armbase = common.sd_pose(msg)
            T_tcp2torso = np.matmul(self.armbase2torsoend[keyname], T_tcp2armbase)

        else:
            raise NotImplementedError(f"NOT support for msg of type {type(msg)}")

        return T_tcp2torso[:3, 3]
        
    @property
    def left_tcp_position(self):
        return self._left_tcp_position
    
    @property
    def right_tcp_position(self):
        return self._right_tcp_position
    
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
    
    

class ArmZMQServer(ArmATransformParser):
    def __init__(self, ip=None, port=6000, timeout_ms=1000):
        super().__init__()
        if ip is None:
            import socket
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()

        self.initialize_arm_zmq_server()

        # ZMQ environment
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REP)
        addr = f"tcp://{ip}:{port}"
        
        self._socket.bind(addr)
        print(f"ArmZMQServer binding to {addr}")

        self._stop_event = threading.Event()
        self._timout_message = f"[Warning] Receive request timeout in ArmZMQServer"
        self.timeout_ms = timeout_ms


    def serve(self) -> None:
        """Serve the robot proprioceptive states over ZMQ."""
        self._socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)  # Set timeout to 300 (default) ms
        while not self._stop_event.is_set():
            try:
                # Wait for next request from client
                message = self._socket.recv_string()
                print("ArmZMQQServer receiving request")
                
                result: dict
                result = self._get_arm_states()
                
                # result.update({"timestep": time.time()})
                self._socket.send_string(json.dumps(result))
            except zmq.Again:
                print(self._timout_message, end='\r')
                # pass
                # Timeout occurred, check if the stop event is set
            except Exception as e:
                print((f"Interrupt by {e}"))
                self.stop()

    def stop(self) -> None:
        """Signal the server to stop serving."""
        self._stop_event.set()
        


    def _get_arm_states(self):
        curr_obs = {
            "left": self.left_tcp_position.tolist(),
            "right": self.right_tcp_position.tolist()
        }
        return curr_obs
    



def launch_arm_zmq_server(host):

    server = ArmZMQServer(ip=host["ip"], port=host["port"])
    print(f"Starting ArmZMQServer {host['ip']} on port {host['port']}")
    try:
        server.serve()
    except KeyboardInterrupt:
        print("Ctrl+C pressed, shutting down...")
        server.stop()



if __name__ == "__main__":
    host = Robot_ZMQ_Hosts["arm"]
    launch_arm_zmq_server(host)