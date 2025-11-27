
import os
import pygame
import pickle
import time
import numpy as np
import glob

from vision_zmq_server import CameraInterface
from tactile_zmq_server import DigitInterface
from zmq_client import ZMQClient

from configs import *



class Rate:
    def __init__(self, rate: float):
        self.last = time.time()
        self.rate = rate

    def sleep(self) -> None:
        if self.last + 1.0 / self.rate < time.time():
            print("Collection Timeout between the last step and current step")

        while self.last + 1.0 / self.rate > time.time():
            time.sleep(0.0001)
        self.last = time.time()


class Collector:
    def __init__(self, 
                 audio_folder,
                 dataset_folder, 
                 episode_length, 
                 save_fq):
        self.dataset_folder = dataset_folder
        self.audio_folder = audio_folder
        self.episode_length = episode_length
        self.save_fq = save_fq

    def collect(self):
        raise NotImplementedError(f"The base class does not implement this function")

    def play_sound(self, type):
        if type=="start":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "start.wav"))
            pygame.mixer.music.play()
        elif type == "three":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "three.wav"))
            pygame.mixer.music.play()
        elif type == "two":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "two.wav"))
            pygame.mixer.music.play()
        elif type == "one":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "one.wav"))
            pygame.mixer.music.play()

        elif type == "finish":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "finish.wav"))
            pygame.mixer.music.play()
        elif type == "done":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "done.wav"))
            pygame.mixer.music.play()
        elif type == "error":
            pygame.mixer.music.load(os.path.join(self.audio_folder, "error.wav"))
            pygame.mixer.music.play()
        else:
            raise ValueError(f"play_sound does not support {type}")
        
    def save_episode(self, episode):
        
        if not os.path.exists(self.save_path):
            os.mkdir(self.save_path)

        step = 0
        for obs in episode:
            self.save_frame(curr_step=step, obs=obs)
            step += 1

        if step == len(episode):
            print("Save episode Done.")
            self.play_sound("done")
            return True
        else:
            return False



    def save_frame(self, curr_step, obs):


        recorded_file = os.path.join(self.save_path, f"obs_{curr_step}.pkl")
        
        print(f"Saving {recorded_file}")
        with open(recorded_file, "wb") as f:
            f.write(pickle.dumps(obs))



class ZMQCollector(Collector, ZMQClient):
    def __init__(self, 
                 audio_folder,
                 dataset_folder, 
                 episode_length, 
                 save_fq,
                 zmq_server_hosts):
        assert "vrController" in zmq_server_hosts.keys(), "Must set 'vrController' host in zmq_server_hosts"
        Collector.__init__(self, audio_folder, dataset_folder, episode_length, save_fq)
        ZMQClient.__init__(self, zmq_server_hosts)
        self.start_vr_controller_state_thread()
        pygame.mixer.init()

    def collect(self):
        self.save_path = os.path.join(self.dataset_folder, f"episode_{len(os.listdir(self.dataset_folder))}")

        episode = []
        _rate = Rate(self.save_fq)
        t0 = time.time()

        collection_finished = False
        

        vis_left_hand_view = False
        vis_right_hand_view = False
        prev_left_buttonBottom = self.vrControllerState["left"]["buttonBottom"]
        prev_right_buttonBottom = self.vrControllerState["right"]["buttonBottom"]

        step = 0
        self.play_sound("start")
        while not collection_finished:
            step += 1
            complete, obs = self.get_zmq_observation()
            if not complete:
                err = f"Observation in step {step} of the episode is not complete, exit."
                print(err)
                self.play_sound("error")
                exit()

            if prev_left_buttonBottom != self.vrControllerState["left"]["buttonBottom"]:
                vis_left_hand_view = not vis_left_hand_view
            if prev_right_buttonBottom != self.vrControllerState["right"]["buttonBottom"]:
                vis_right_hand_view = not vis_right_hand_view
            hand_view = {
               "hand_view": {
                    "left": vis_left_hand_view,
                    "right": vis_right_hand_view
               }
            }
            obs.update(hand_view)
            prev_left_buttonBottom = self.vrControllerState["left"]["buttonBottom"]
            prev_right_buttonBottom = self.vrControllerState["right"]["buttonBottom"]


            episode.append(obs)

            t1 = time.time()
            print(f"Get step {step} observation, t={t1-t0}")
            t0 = t1
            
            _rate.sleep()           
            collection_finished = self.stop_collection()


        print(f"[Info] Episode colletion done, total {step} steps need to be saved.")
        
        self.play_sound("three")
        time.sleep(1)
        self.play_sound("two")
        time.sleep(1)
        self.play_sound("one")
        time.sleep(1)
        self.play_sound("finish")

        if self.save_signal:
            self.save_episode(episode)

    


    def start_collection(self):
        print("[Info] Waiting for signal to start demonstration collection (press right buttonB)...")
        while True:
            try:
                # print(self.vrControllerState["right"]["buttonTop"])
                if self.vrControllerState["right"]["buttonTop"]:
                    break
            except Exception as e:
                pass
        print("[Info] Ready to start!")
        
        
        self.play_sound("three")
        time.sleep(1)
        self.play_sound("two")
        time.sleep(1)
        self.play_sound("one")
        time.sleep(1)
        return True

    def stop_collection(self):
        self.save_signal = self.vrControllerState["right"]["buttonTop"]
        return self.save_signal or self.vrControllerState["left"]["buttonTop"]




"""
    Vision part: direct invoke (more efficient than ZMQ scheme)
    Motion part: ZMQ (cross-platform)
"""

class EfficientCollector(ZMQCollector):
    def __init__(self, 
                 audio_folder,
                 dataset_folder, 
                 episode_length, 
                 save_fq,
                 zmq_server_hosts=None):
        
        assert "vrController" in zmq_server_hosts.keys(), "Must set 'vrController' host in zmq_server_hosts"
        
        ZMQCollector.__init__(self, audio_folder, dataset_folder, episode_length, save_fq, zmq_server_hosts)



    def collect(self):
        _rate = Rate(self.save_fq)

        vis_left_hand_view = False
        vis_right_hand_view = False
        prev_left_buttonBottom = self.vrControllerState["left"]["buttonBottom"]
        prev_right_buttonBottom = self.vrControllerState["right"]["buttonBottom"]
        self.play_sound("start")
        # time.sleep(1)
        # self.play_sound("ding")

        collection_finished = False

        start_time = time.time()
        hand_view_list = []
        while not collection_finished:
            if prev_left_buttonBottom != self.vrControllerState["left"]["buttonBottom"]:
                vis_left_hand_view = not vis_left_hand_view
            if prev_right_buttonBottom != self.vrControllerState["right"]["buttonBottom"]:
                vis_right_hand_view = not vis_right_hand_view
            hand_view = {
                "left": vis_left_hand_view,
                "right": vis_right_hand_view,
                "timestamp": time.time()
            }
            hand_view_list.append(hand_view)
            
            _rate.sleep()
            collection_finished = self.stop_collection()

        end_time = time.time()

        vr_state = {
            "start_time": start_time,
            "end_time": end_time,
            "hand_view": hand_view_list
        }

        print(f"[Info] Episode colletion done.")
        self.play_sound("three")
        time.sleep(1)
        self.play_sound("two")
        time.sleep(1)
        self.play_sound("one")
        time.sleep(1)

        if self.save_signal:
            episode_ind = len(glob.glob(os.path.join(self.dataset_folder, "*.pkl")))
            timestamp_save_path = os.path.join(self.dataset_folder, f"episode_{episode_ind}_vr_state_{int(vr_state['start_time'] * 1000)}.pkl")
            with open(timestamp_save_path, "wb") as f:
                pickle.dump(vr_state, f)
            
            self.play_sound("done")
        else:
            episode_ind = len(glob.glob(os.path.join(self.dataset_folder, "*.pkl")))
            remove_files = glob.glob(os.path.join(self.dataset_folder, f"episode_{episode_ind}*"))
            print(remove_files)
            for file in remove_files:
                os.remove(file)
            self.play_sound("finish")







def launch_collector(collector_type, zmq_server_hosts):
    if collector_type == "ZMQ":
        collector = ZMQCollector(
            audio_folder=Audio_Root, 
            dataset_folder=Dataset_Folder, 
            episode_length=Episode_Length, 
            save_fq=Save_fq, 
            zmq_server_hosts=zmq_server_hosts
        )
        
        print(f"[Info] {collector_type} collector is ready.")

        
        try:
            while True:
                ready = collector.start_collection()
                if ready:
                    collector.collect()
        except KeyboardInterrupt:
            collector.shut_down()
    elif collector_type == "efficient":
        collector = EfficientCollector(
            audio_folder=Audio_Root,
            dataset_folder=Dataset_Folder,
            episode_length=Episode_Length,
            save_fq=Save_fq,
            zmq_server_hosts=zmq_server_hosts   # Motion_ZMQ_Hosts
        )
        
        print(f"[Info] {collector_type} collector is ready.")

        try:
            while True:
                ready = collector.start_collection()
                if ready:
                    collector.collect()
        except KeyboardInterrupt:
            collector.shut_down()
    else:
        raise ValueError(f"collector type {collector_type} is not supported.")
    



def visualize_vision(episode_path):
    import cv2

    def put_text(image, text):
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_scale = 2.0
        color = (0, 255, 0)
        thickness = 2
        line_type = cv2.LINE_AA
        (text_width, text_height), _ = cv2.getTextSize(text, font, font_scale, thickness)
        margin = 10
        cv2.putText(image, text, (margin+text_width, margin+text_height), font, font_scale, color, thickness, line_type)

        return image

    files = os.listdir(episode_path)
    sorted_files = sorted(files, key=lambda x: int(x.split('.')[0]))


    fourcc = cv2.VideoWriter_fourcc(*'mp4v')

    fps = 30

    
    # get image shape
    filepath = os.path.join(episode_path, sorted_files[0])
    # print(filepath)
    with open(filepath, "rb") as f:
        data = pickle.load(f)
    tmpEye = data["vrLeftEye"]
    height, width, _ = tmpEye.shape
    leftEye_writer = cv2.VideoWriter(os.path.join(episode_path, "videoLeftEye.mp4"), fourcc, fps, (width, height))
    rightEye_writer = cv2.VideoWriter(os.path.join(episode_path, "videoRightEye.mp4"), fourcc, fps, (width, height))
    tmpHand = data["vrLeftHand"]
    height, width, _ = tmpHand.shape
    leftHand_writer = cv2.VideoWriter(os.path.join(episode_path, "videoLeftHand.mp4"), fourcc, fps, (width, height))
    rightHand_writer = cv2.VideoWriter(os.path.join(episode_path, "videoRightHand.mp4"), fourcc, fps, (width, height))
    

    for step, filename in enumerate(sorted_files):
        filepath = os.path.join(episode_path, filename)
        # print(filepath)
        with open(filepath, "rb") as f:
            data = pickle.load(f)

        # print( data["vrLeftEye"].shape)
        leftEye_writer.write(put_text(data["vrLeftEye"], str(step)))
        rightEye_writer.write(put_text(data["vrRightEye"], str(step)))
        leftHand_writer.write(put_text(data["vrLeftHand"], str(step)))
        rightHand_writer.write(put_text(data["vrRightHand"], str(step)))
        
        # if cv2.waitKey(1) & 0xFF == ord('q'):
        #     break
    leftEye_writer.release()
    rightEye_writer.release()
    leftHand_writer.release()
    rightHand_writer.release()

def visualize_tactile(episode_path):
    import cv2


    files = os.listdir(episode_path)
    sorted_files = sorted(files, key=lambda x: int(x.split('.')[0]))

    
    for step, filename in enumerate(sorted_files):
        filepath = os.path.join(episode_path, filename)
        # print(filepath)
        with open(filepath, "rb") as f:
            data = pickle.load(f)

        sn_set = list(data["tactile"].keys())
        sn_set.remove("timestep")

        for sn in sn_set:
            print(f"DIGIT {sn}: {data['tactile'][sn]['flag']}")
        print("---------------------")

    # while True:

        #     cv2.imshow(f"zed_front_left", data["tactile"]["zed_front"]["left_bgr"])
        #     # cv2.imshow(f"zed_front_right", data["vision"]["zed_front"]["right_bgr"])
        #     if cv2.waitKey(1) & 0xFF == ord('q'):
        #         break
        # if cv2.waitKey(1) & 0xFF == ord('q'):
        #     break

def visualize_motion(episode_path):
    from pprint import pprint

    files = os.listdir(episode_path)
    sorted_files = sorted(files, key=lambda x: int(x.split('.')[0]))

    for filename in sorted_files:
        filepath = os.path.join(episode_path, filename)
        with open(filepath, "rb") as f:
            data = pickle.load(f)
        # pprint(data["bimanual"])
        # break
        print(data['bimanual']['left_ee'])


if __name__ == "__main__":
    """
        1. play unity app
        2. python tactile_zmq_server.py (cz PC, if necessary)
        3. python collect_with_vr.py
    """
    # launch_collector(collector_type="ZMQ", zmq_server_hosts=Vision_ZMQ_Hosts)
    # launch_collector(collector_type="ZMQ", zmq_server_hosts=Tactile_ZMQ_Hosts)
    # launch_collector(collector_type="ZMQ", zmq_server_hosts=Demonstration_ZMQ_Hosts)

    """
        (check vision_method parameter)
        If zmq_server_hosts is None:
            1. python collect.py
        If zmq_server_hosts is Motion_ZMQ_Hosts
            1. roslaunch xsens run_xsens.launch
            2. roslaunch armteleop run_
            3. roslaunch eeteleop run_eeteleop.launch
            4. roslaunch zmq run_zmq_server.launch  (mh PC)

            5. python collect.py
    """
    # launch_collector(collector_type="efficient", zmq_server_hosts=None)
    # launch_collector(collector_type="efficient", zmq_server_hosts=Motion_ZMQ_Hosts)
    launch_collector(collector_type="efficient", zmq_server_hosts=EfficientDemonstration_ZMQ_Hosts)



    # visualize_vision(episode_path="C:\\zx\\teleoperation\\zmq\\vr\\assets\\demonstrations\\pick_and_place\\1747066655.7548904")
    # visualize_motion(episode_path="C:\\zx\\teleoperation\\zmq\\vr\\assets\\demonstrations\\pick_and_place\\1747066655.7548904")
    # visualize_tactile(episode_path="C:\\zx\\teleoperation\\zmq\\assets\\demonstrations\\human\\w.o constraints\\tactile_test\\1744958242.7631283")
