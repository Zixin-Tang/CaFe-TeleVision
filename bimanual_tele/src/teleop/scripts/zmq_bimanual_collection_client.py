#!/usr/bin/python3.8
import zmq
import pickle
import os
import time
import glob
import threading
import socket
import rospy
import struct
import threading
import copy
import numpy as np
from zmq_robot_server import RobotActionParser
from zmq_configs import Demonstration_ZMQ_Hosts, Save_Folder, Task_Name, Save_fq


class ZMQClient:
    def __init__(self, zmq_server_hosts):
        self.zmq_server_hosts = zmq_server_hosts
        
        
        self._context = zmq.Context()
        self.req_socket = dict()
        self.vrControllerState = dict()
        
        for type, host in zmq_server_hosts.items():
            if host is not None:
                addr = f"tcp://{host['ip']}:{host['port']}"
                
                new_socket = self._context.socket(zmq.REQ)
                new_socket.connect(addr)
                new_socket.setsockopt(zmq.RCVTIMEO, 5000)

                self.req_socket[type] = new_socket
                print(f"Successfullt create {type} zmq client")

        print("Demonstration ZMQ Client connected.")
        self.timeout_message = f"Receive reply timeout in Demonstration ZMQ Client"

    def update_timestamp(self):
        client = self.req_socket["time"]
        _rate = rospy.Rate(60)

        while not rospy.is_shutdown():
            try:
                client.send_string("request")
                response = client.recv()
                self.timestamp = struct.unpack("!d", response)[0]
                # return timestamp
                _rate.sleep()
            except zmq.Again:
                print(f"[Warning] TimeZMQClient {self.timeout_message}")


    def start_vr_controller_state_thread(self):
        t = threading.Thread(target=self.update_vr_controllor_state)
        t.start()


    def start_time_client_thread(self):
        t = threading.Thread(target=self.update_timestamp)
        t.start()
    
    
    def update_vr_controllor_state(self):
        client = self.req_socket["vrController"]
        method = self.zmq_server_hosts["vrController"]["method"]
        
        _rate = rospy.Rate(30)

        while not rospy.is_shutdown():
            try:
                client.send_string("request")
                if method == "json":
                    response = client.recv_json()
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
                    

                elif method == "bytes":
                    response = client.recv()
                    leftHandTrigger, leftIndexTrigger, leftButtonX, leftButtonY, leftThumbStickX, leftThumbStickY, rightHandTrigger, rightIndexTrigger, rightButtonA, rightButtonB, rightThumbStickX, rightThumbStickY = struct.unpack("???ff???ff", response)
                else:
                    self.shut_down()
                    raise NotImplementedError("[Error] zmq_message_type Error, exit...")
                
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

                # print(self.vrControllerState)
                _rate.sleep()

            except zmq.Again:
                print(f"[Warning] VRZMQClient {self.timeout_message}")

            # _rate.sleep()
            
            

    def shut_down(self):
        for sock in self.req_socket.values():
            sock.close()





class BimanualCollector(RobotActionParser, ZMQClient):
    def __init__(self, 
                 save_folder,
                 task_name, 
                 save_fq,
                 zmq_server_hosts):
        assert "vrController" in zmq_server_hosts.keys(), "Must set 'vrController' host in zmq_server_hosts"
        RobotActionParser.__init__(self)
        self.initialize_robot_zmq_server()
        ZMQClient.__init__(self, zmq_server_hosts)
        self.start_vr_controller_state_thread()


        self.dataset_dir = os.path.join(save_folder, task_name)
        if not os.path.exists(self.dataset_dir):
            os.makedirs(self.dataset_dir)

        # t = threading.Thread(target=self.start_time_client)
        # t.start()
        
        # self.start_time_client()
        self.start_time_client_thread()


    def start_time_client(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('192.168.10.8', 4000))
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256)



        
        # while True:
        #     try:
        #         data, addr = self.sock.recvfrom(8)
        #         self.timestamp = struct.unpack('!d', data)[0]
        #         print(self.timestamp)
        #     except KeyboardInterrupt:
        #         exit()



        #     try:
        #         data, addr = self.sock.recvfrom(8, socket.MSG_DONTWAIT)
        #         timestamp = struct.unpack('!d', data)[0]  # float
        #         print(int(timestamp*1000))
        #     except BlockingIOError:
        #         # print("empty buffer")
        #         pass
        #     except KeyboardInterrupt:
        #         exit()

    def collect(self):
        collection_finished = False
    
        episode_list = []
        
        _rate = rospy.Rate(30)
        while not collection_finished:
            curr_obs = self._get_robot_bimanual_motion_states()
            episode_list.append(curr_obs) 
            _rate.sleep()           
            collection_finished = self.stop_collection()

        print(f"[Info] Episode colletion done.")
        time.sleep(1)
        
        if self.save_signal:
            episode_ind = len(glob.glob(os.path.join(self.dataset_dir, "*_bimanual_state*.pkl")))
            save_filepath = os.path.join(self.dataset_dir, f"episode_{episode_ind}_bimanual_state_{int(episode_list[0]['timestamp'] * 1000)}.pkl")
            with open(save_filepath, "wb") as f:
                pickle.dump(episode_list, f)
            print("[Info] Episode saved.")
            self.save_signal = False

        


    def _get_robot_bimanual_motion_states(self):
        bimanual_state = copy.deepcopy(self._bimanual_state_dict)
        # print(bimanual_state)
        # data, addr = self.sock.recvfrom(256)
        # timestamp = struct.unpack('!d', data[-8:])[0]

        timestamp = self.timestamp
        # print(timestamp)
        curr_obs = {
            "left": np.concatenate((bimanual_state["left_arm_qpos"], bimanual_state["left_ee"])),
            "right": np.concatenate((bimanual_state["right_arm_qpos"], bimanual_state["right_ee"])),
            "left_pose": np.concatenate((bimanual_state["left_arm_pose"], bimanual_state["left_ee"])),
            "right_pose": np.concatenate((bimanual_state["right_arm_pose"], bimanual_state["right_ee"])),
            "left_expected_pose": np.concatenate((bimanual_state["left_arm_expected_pose"], bimanual_state["left_ee"])),
            "right_expected_pose": np.concatenate((bimanual_state["right_arm_expected_pose"], bimanual_state["right_ee"])),
            "timestamp": timestamp
        }
        return curr_obs

    
    def start_collection(self):
        print("[Info] Waiting for signal to start demonstration collection (press right buttonB)...")
        while True:
            try:
                # print(self.vrControllerState["right"]["buttonTop"])
                # print(self.vrControllerState)
                if self.vrControllerState["right"]["buttonTop"]:
                    break
            except KeyboardInterrupt:
                exit()
        time.sleep(1)
        print("[Info] Ready to start!")            
        return True

    def stop_collection(self):
        self.save_signal = self.vrControllerState["right"]["buttonTop"]
        return self.save_signal or self.vrControllerState["left"]["buttonTop"]





def launch_collector():
    collector = BimanualCollector(
        save_folder=Save_Folder, 
        task_name=Task_Name, 
        save_fq=Save_fq, 
        zmq_server_hosts=Demonstration_ZMQ_Hosts
    )
    
    print(f"[Info] Bimanual collector is ready.")

    try:
        time.sleep(3)
        while not rospy.is_shutdown():
            ready = collector.start_collection()
            if ready:
                collector.collect()
    except KeyboardInterrupt:
        collector.shut_down()
        


if __name__ == "__main__":
    # rospy.init_node("bimanual collector")

    launch_collector()
