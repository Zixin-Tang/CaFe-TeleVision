import cv2
import pickle
import os
import numpy as np
import glob
import shutil
import pyzed.sl as sl
from scipy.spatial.transform import Rotation as RT

ZED_RESOLUSION = "720"

class DemonstrationParser:
    def __init__(self, demonstration_root):
        self.demonstration_root = demonstration_root


    def pre_processing(self, task_name):
        """
        Pre-process
            recordings
            - task_name
                - episode_0_zed_timestamp.svo2
                - episode_0_rs_left_timestamp.mp4
                - episode_0_rs_right_timestamp.mp4
                - episode_0_bimanual_state.pkl
                - ...


        To
            processed
            - task_name
                - episode_0
                    - obs_0.pkl
                    - obs_1.pkl
                    - ...
                - episode_1
                - ...
        """
        print("="*20 + f" Pre-processing {task_name} " + "="*20)
        self.task_name = task_name
        self.recordings_dir = os.path.join(self.
        demonstration_root, "recordings", task_name)
        if not os.path.exists(self.recordings_dir):
            print(f"[Error] {task_name} is not in the demonstration direcotory")
            return
        self.dataset_dir = os.path.join(self.
        demonstration_root, "processed", task_name)
        if not os.path.exists(self.dataset_dir):
            os.makedirs(self.dataset_dir)

        self.episode_num = len(glob.glob(os.path.join(self.recordings_dir, "*.svo2")))

        for episode_ind in range(0, self.episode_num):
            print(f"*** Episode {episode_ind} ***")
            
            zed_svo_filepath = glob.glob(os.path.join(self.recordings_dir, f"episode_{episode_ind}_zed*.svo2"))[0]
            rs_left_filepath = glob.glob(os.path.join(self.recordings_dir, f"episode_{episode_ind}_rs_left*.mp4"))[0]
            rs_right_filepath = glob.glob(os.path.join(self.recordings_dir, f"episode_{episode_ind}_rs_right*.mp4"))[0]
            bimanual_state_filepath = glob.glob(os.path.join(self.recordings_dir, f"episode_{episode_ind}_bimanual_state*.pkl"))[0]
            vr_state_filepath = glob.glob(os.path.join(self.recordings_dir, f"episode_{episode_ind}_vr_state*.pkl"))[0]

            trigger_dict, hand_view_dict = self._load_vr_state(vr_state_filepath)
            bimanual_state_dict = self._load_bimanual_state(bimanual_state_filepath)

            eye_dict = self._load_svo(zed_svo_filepath, target_height=480, target_width=640, raw=ZED_RESOLUSION)
            left_hand_dict = self._load_mp4(rs_left_filepath)
            right_hand_dict = self._load_mp4(rs_right_filepath)

            # print("start_ms: ", trigger_dict["start_ms"])
            # print("bimanual_state_dict: ", bimanual_state_dict["timestamps_ms"][:10])
            # print("eye_dict: ", eye_dict["timestamps_ms"][:10])
            # print("left_hand_dict: ", left_hand_dict["timestamps_ms"][:10])
            # print("right_hand_dict: ", right_hand_dict["timestamps_ms"][:10])
            # exit()


            self.time_alignment(episode_ind, trigger_dict, hand_view_dict, bimanual_state_dict, eye_dict, left_hand_dict, right_hand_dict)
            


    def _load_vr_state(self, input_file):
        with open(input_file, "rb") as f:
            vr_state_dict = pickle.load(f)

        trigger_dict = dict()
        trigger_dict["start_ms"] = int(vr_state_dict.pop("start_time") * 1000)
        trigger_dict["end_ms"] = int(vr_state_dict.pop("end_time") * 1000)


        ns = len(vr_state_dict["hand_view"])
        left = np.zeros((ns,), dtype=np.bool_)
        right = np.zeros((ns,), dtype=np.bool_)
        timestamps_ms = np.zeros((ns,), dtype=np.int64)
        for ind in range(ns):
            hand_view_state = vr_state_dict["hand_view"][ind]
            left[ind] = hand_view_state["left"]
            right[ind] = hand_view_state["right"]
            timestamps_ms[ind] = int(hand_view_state["timestamp"] * 1000)
        res = {
            "left": left,
            "right": right,
            "timestamps_ms": timestamps_ms
        }
        return trigger_dict, res
            
    def _load_bimanual_state(self, input_file):
        with open(input_file, "rb") as f:
            bimanual_state_list = pickle.load(f)
        
        ns = len(bimanual_state_list)

        left = np.zeros((ns, 8), dtype=np.float32)
        right = np.zeros((ns, 8), dtype=np.float32)
        left_pose = np.zeros((ns, 8), dtype=np.float32)
        right_pose = np.zeros((ns, 8), dtype=np.float32)
        left_expected_pose = np.zeros((ns, 8), dtype=np.float32)
        right_expected_pose = np.zeros((ns, 8), dtype=np.float32)
        timestamps_ms = np.zeros((ns, ), dtype=np.int64)

        for ind in range(ns):
            state = bimanual_state_list[ind]
            # print(state.keys())

            left[ind] = state["left"]
            right[ind] = state["right"]
            left_pose[ind] = state["left_pose"]
            right_pose[ind] = state["right_pose"]
            left_expected_pose[ind] = state["left_expected_pose"]
            right_expected_pose[ind] = state["right_expected_pose"]

            timestamps_ms[ind] = int(state["timestamp"] * 1000) # - 1300
            # print(int(state["timestamp"] * 1000))
            # print(state["timestamp"])

            # if ind > 100:
            #     break

        delta = 1000. / np.diff(timestamps_ms)
        
        print(f"Preprocess {input_file}")
        print("ideal save rate: ", 30)
        print("real save rate mean: ", np.mean(delta))
        print("real save rate std: ", np.std(delta))


        res = {
            "left": left,
            "right": right,
            "left_pose": left_pose,
            "right_pose": right_pose,
            "left_expected_pose": left_expected_pose,
            "right_expected_pose": right_expected_pose,
            "timestamps_ms": timestamps_ms
        }
        return res

    def _load_svo(self, input_file, target_height=480, target_width=640, raw="1080"):
        start_ms = int(input_file.split(".")[0].split("_")[-1])

        init_parameters = sl.InitParameters()
        init_parameters.set_from_svo_file(input_file)

        self.zed = sl.Camera()
        err = self.zed.open(init_parameters)
        left_image = sl.Mat()
        right_image = sl.Mat()

        nb_frames = self.zed.get_svo_number_of_frames()

        if raw == "1080":
            tmp =  400
            
            cropped_img_shape = (tmp, int((1920 - (1080-tmp) * 4. / 3.) / 2.) )
        elif raw == "720":
            tmp = 220
            cropped_img_shape = (tmp, int((1080 - (720-tmp) * 4. / 3.) / 2.) )
            
        left_imgs = np.zeros((nb_frames, target_height, target_width, 3), dtype=np.uint8)
        right_imgs = np.zeros((nb_frames, target_height, target_width, 3), dtype=np.uint8)
        timestamps_ms = np.zeros((nb_frames, ), dtype=np.int64)
        cnt = 0
        while True:
            if self.zed.grab() == sl.ERROR_CODE.SUCCESS:
                self.zed.retrieve_image(left_image, sl.VIEW.LEFT)
                self.zed.retrieve_image(right_image, sl.VIEW.RIGHT)

                timestamps_ms[cnt] = self.zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_milliseconds()
                # print(zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_milliseconds())
                # import ipdb; ipdb.set_trace()
                left_imgs[cnt] = cv2.cvtColor(cv2.resize(left_image.get_data()[cropped_img_shape[0]:, cropped_img_shape[1]:-cropped_img_shape[1]], (640, 480)), cv2.COLOR_BGRA2BGR)
                right_imgs[cnt] = cv2.cvtColor(cv2.resize(right_image.get_data()[cropped_img_shape[0]:, cropped_img_shape[1]:-cropped_img_shape[1]], (640, 480)), cv2.COLOR_BGRA2BGR)
                cnt += 1
                    # plt.imsave(f"left_img_{cnt}.png", left_imgs[cnt-1].transpose(1, 2, 0))
            elif self.zed.grab() == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                break
        # print delta mean and std for img_timstamps
        delta = 1000. / np.diff(timestamps_ms)[:-10]
        # 获取相机信息（包含帧率）
        camera_info = self.zed.get_camera_information()
        fps = camera_info.camera_configuration.fps  # 帧率（float）

        print(f"Preprocess {input_file}")
        print("ideal frame rate: ", fps)
        print("real frame rate mean: ", np.mean(delta))
        print("real frame rate std: ", np.std(delta))

        res = {
            "left_img": left_imgs[:-10],
            "right_img": right_imgs[:-10],
            "timestamps_ms": timestamps_ms[:-10]
        }
        return res

    def _load_mp4(self, input_file):
        start_ms = int(input_file.split(".")[0].split("_")[-1])
        cap = cv2.VideoCapture(input_file)
        if not cap.isOpened():
            raise ValueError(f"Cannot open: {input_file}")


        nb_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        frames = np.zeros((nb_frames, 480, 640, 3), dtype=np.uint8)
        timestamps_ms = np.zeros((nb_frames, ), dtype=np.int64)
        cnt = 0
        
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            
            frames[cnt] = frame
            # 获取当前帧时间戳（毫秒）
            timestamps_ms[cnt] = start_ms + cap.get(cv2.CAP_PROP_POS_MSEC)
            # print(int(start_ms + cap.get(cv2.CAP_PROP_POS_MSEC)))

            # print(timestamps_ms[cnt])
            # if cnt > 100:
            #     exit()
            cnt += 1

        

        cap.release()


        # 检查时间戳连续性（可选）
        # print(timestamps_ms)
        delta = 1000. / np.diff(timestamps_ms)[:-10]
        fps = cap.get(cv2.CAP_PROP_FPS)
        # print(delta)

        print(f"Preprocess {input_file}")
        print("ideal frame rate: ", fps if fps else None)
        print("real frame rate mean: ", np.mean(delta))
        print("real frame rate std: ", np.std(delta))

        res = {
            "img": frames[:-10],
            "timestamps_ms": timestamps_ms[:-10]
        }
        return res

    def time_alignment(self, episode_ind, trigger_dict, hand_view_dict, bimanual_state_dict, eye_dict, left_hand_dict, right_hand_dict, debug=False):
        """
            trigger_dict
                - start_ms
                - end_ms
            bimanual_state_dict
                - left
                - right
                - left_pose
                - right_pose
                - timestamps_ms
            eye_dict
                - left_img
                - right_img
                - timestamps_ms
            left_hand_dict
                - img
                - timestamps_ms
            right_hand_dict
                - img
                - timestamps_ms
        """
        start_ms = trigger_dict["start_ms"]
        start_ms = max(max(max(max(max(start_ms, hand_view_dict["timestamps_ms"][0]), bimanual_state_dict["timestamps_ms"][0]), eye_dict["timestamps_ms"][0]), left_hand_dict["timestamps_ms"][0]), right_hand_dict["timestamps_ms"][0])
        
        hand_view_start_ind = self._get_closest_indice(hand_view_dict["timestamps_ms"], start_ms)
        if not debug:
            bimanual_state_start_ind = self._get_closest_indice(bimanual_state_dict["timestamps_ms"], start_ms)
        eye_start_ind = self._get_closest_indice(eye_dict["timestamps_ms"], start_ms)
        left_hand_start_ind = self._get_closest_indice(left_hand_dict["timestamps_ms"], start_ms)
        right_hand_start_ind = self._get_closest_indice(right_hand_dict["timestamps_ms"], start_ms)

        end_ms = trigger_dict["end_ms"]
        hand_view_end_ind = self._get_closest_indice(hand_view_dict["timestamps_ms"], end_ms)
        if not debug:
            bimanual_state_end_ind = self._get_closest_indice(bimanual_state_dict["timestamps_ms"], end_ms)
        eye_end_ind = self._get_closest_indice(eye_dict["timestamps_ms"], end_ms)
        left_hand_end_ind = self._get_closest_indice(left_hand_dict["timestamps_ms"], end_ms)
        right_hand_end_ind = self._get_closest_indice(right_hand_dict["timestamps_ms"], end_ms)

        # cut and shift the timestamps to 
        print("Using start_ms and end_ms to cut videos")
        hand_view_dict = self._cut_and_shift_preprocessed_dict("hand_view_dict", hand_view_dict, hand_view_start_ind, hand_view_end_ind)
        if not debug:
            bimanual_state_dict = self._cut_and_shift_preprocessed_dict("bimanual_state_dict", bimanual_state_dict, bimanual_state_start_ind, bimanual_state_end_ind)
        eye_dict = self._cut_and_shift_preprocessed_dict("eye_dict", eye_dict, eye_start_ind, eye_end_ind)
        left_hand_dict = self._cut_and_shift_preprocessed_dict("left_hand_dict", left_hand_dict, left_hand_start_ind, left_hand_end_ind)
        right_hand_dict = self._cut_and_shift_preprocessed_dict("right_hand_dict", right_hand_dict, right_hand_start_ind, right_hand_end_ind)


        if debug:
            N_step = min(hand_view_dict["timestamps_ms"].shape[0], min(right_hand_dict["timestamps_ms"].shape[0], min(left_hand_dict["timestamps_ms"].shape[0], eye_dict["timestamps_ms"].shape[0])))
        else:
            N_step = min(hand_view_dict["timestamps_ms"].shape[0], min(right_hand_dict["timestamps_ms"].shape[0], min(left_hand_dict["timestamps_ms"].shape[0], min(bimanual_state_dict["timestamps_ms"].shape[0], eye_dict["timestamps_ms"].shape[0]))))
        # Take eye_dict["timestamps_ms"] as reference, 

        print(f"After alignment, get {N_step} step")
        episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
        if os.path.exists(episode_dir):
            shutil.rmtree(episode_dir)
        os.makedirs(episode_dir)

        for ind in range(N_step):
            obs = dict()

            flag = eye_dict["timestamps_ms"][ind]
            obs["camLeftEye"] = eye_dict["left_img"][ind]
            obs["camRightEye"] = eye_dict["right_img"][ind]


            cloest_ind = self._get_closest_indice(left_hand_dict["timestamps_ms"], flag)
            obs["camLeftHand"] = left_hand_dict["img"][cloest_ind]
            cloest_ind = self._get_closest_indice(right_hand_dict["timestamps_ms"], flag)
            obs["camRightHand"] = right_hand_dict["img"][cloest_ind]


            cloest_ind = self._get_closest_indice(hand_view_dict["timestamps_ms"], flag)
            obs["hand_view"] = {
                "left": hand_view_dict["left"][cloest_ind],
                "right": hand_view_dict["right"][cloest_ind],
            }

            if not debug:
                bimanual = dict()
                cloest_ind = self._get_closest_indice(bimanual_state_dict["timestamps_ms"], flag)
                if bimanual_state_dict["timestamps_ms"][cloest_ind] >= flag:
                    if cloest_ind == 0:
                        tmp_ind1 = tmp_ind2 = cloest_ind
                    else:
                        tmp_ind1 = cloest_ind - 1
                        tmp_ind2 = cloest_ind

                else:
                    if cloest_ind == bimanual_state_dict["timestamps_ms"].shape[0] - 1:
                        tmp_ind1 = tmp_ind2 = cloest_ind
                    else:
                        tmp_ind1 = cloest_ind
                        tmp_ind2 = cloest_ind + 1
                if tmp_ind1 == tmp_ind2:
                    ratio = 0.

                else: 
                    ratio = 1.0 * (flag - bimanual_state_dict["timestamps_ms"][tmp_ind1]) / (bimanual_state_dict["timestamps_ms"][tmp_ind2] - bimanual_state_dict["timestamps_ms"][tmp_ind1])
                
                bimanual["left"] = (1-ratio) * bimanual_state_dict["left"][tmp_ind1] + ratio * bimanual_state_dict["left"][tmp_ind2]
                bimanual["right"] = (1-ratio) * bimanual_state_dict["right"][tmp_ind1] + ratio * bimanual_state_dict["right"][tmp_ind2]

                bimanual["left_pose"] = (1-ratio) * bimanual_state_dict["left_pose"][tmp_ind1] + ratio * bimanual_state_dict["left_pose"][tmp_ind2]
                bimanual["left_pose"][3:7] = self._interpolate_q(bimanual_state_dict["left_pose"][tmp_ind1][3:7], bimanual_state_dict["left_pose"][tmp_ind2][3:7], ratio)

                bimanual["right_pose"] = (1-ratio) * bimanual_state_dict["right_pose"][tmp_ind1] + ratio * bimanual_state_dict["right_pose"][tmp_ind2]
                bimanual["right_pose"][3:7] = self._interpolate_q(bimanual_state_dict["right_pose"][tmp_ind1][3:7], bimanual_state_dict["right_pose"][tmp_ind2][3:7], ratio)

                bimanual["left_expected_pose"] = (1-ratio) * bimanual_state_dict["left_expected_pose"][tmp_ind1] + ratio * bimanual_state_dict["left_expected_pose"][tmp_ind2]
                bimanual["left_expected_pose"][3:7] = self._interpolate_q(bimanual_state_dict["left_expected_pose"][tmp_ind1][3:7], bimanual_state_dict["left_expected_pose"][tmp_ind2][3:7], ratio)

                bimanual["right_expected_pose"] = (1-ratio) * bimanual_state_dict["right_expected_pose"][tmp_ind1] + ratio * bimanual_state_dict["right_expected_pose"][tmp_ind2]
                bimanual["right_expected_pose"][3:7] = self._interpolate_q(bimanual_state_dict["right_expected_pose"][tmp_ind1][3:7], bimanual_state_dict["right_expected_pose"][tmp_ind2][3:7], ratio)


                obs["bimanual"] = bimanual

            with open(os.path.join(episode_dir, f"obs_{ind}.pkl"), "wb") as f:
                pickle.dump(obs, f)
            


    def _get_closest_indice(self, candidate_list, flag):
        """
            return:: the indice where candidate_list[indice] is the closest value to flag
        """
       
        # candidate_list[idx] is the first one >= flag
        idx = np.searchsorted(candidate_list, flag, side="left")
        if idx > 0 and (idx == len(candidate_list) or np.fabs(flag - candidate_list[idx-1]) < np.fabs(flag - candidate_list[idx])):
            return idx-1
        else:
            return idx

    def _cut_and_shift_preprocessed_dict(self, entity_name, res_dict, start_ind, end_ind):
        announced = False
        for key, value in res_dict.items():
            if not announced:
                print(f"\tCut and shift {entity_name} from {value.shape[0]} to {start_ind}-{end_ind}")
                announced = True
            res_dict[key] = value[start_ind:end_ind+1]

        # res_dict["timestamps_ms"] -= res_dict["timestamps_ms"][0]

        return res_dict

    def _interpolate_q(self, q1, q2, ratio):
        if ratio == 0:
            return q1
        if ratio == 1.:
            return q2
        if np.linalg.norm(q1-q2) == 0:
            return q1
        
        r1 = RT.from_quat(q1)
        r2 = RT.from_quat(q2)
        axis_angle_rel = (r1.inv() * r2).as_rotvec()
        angle = np.linalg.norm(axis_angle_rel)
        axis = axis_angle_rel / angle

        interpolated_q = (r1 * RT.from_rotvec(angle*ratio*axis)).as_quat()

        return interpolated_q



    def post_processing(self, task_name):
        print("="*20 + f" Post-processing {task_name} " + "="*20)
        self.task_name = task_name
        self.dataset_dir = os.path.join(self.
        demonstration_root, "processed", task_name)
        if not os.path.exists(self.dataset_dir):
            print(f"[Error] {task_name} is not in the demonstration direcotory")
            return


        self.video_dir = os.path.join(self.demonstration_root, "videos", task_name)
        self.stats_dir = os.path.join(self.demonstration_root, "stats")
        self.stats_filename = os.path.join(self.stats_dir, f"{task_name}.pkl")

        self.episode_num = len(os.listdir(self.dataset_dir))

        if not os.path.exists(self.video_dir):
            os.makedirs(self.video_dir)
        if not os.path.exists(self.stats_dir):
            os.makedirs(self.stats_dir)

        self.parse_to_camera_videos()
        self.parse_to_actions()
        self.parse_to_stats()

            
    def rename_files(self, task_name):
        print("="*20 + f" {task_name} " + "="*20)
        self.task_name = task_name
        self.dataset_dir = os.path.join(self.
        demonstration_root, "recordings", task_name)
        self.episode_num = len(os.listdir(self.dataset_dir))
        if not os.path.exists(self.dataset_dir):
            print(f"[Error] {task_name} is not in the demonstration direcotory")
            return
        for episode_ind in range(self.episode_num):
            self._rename_file(episode_ind)
            

    def _rename_file(self, episode_ind):
        episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
        episode_len = len(os.listdir(episode_dir))


        for step in range(1, episode_len+1):
            filepath = os.path.join(episode_dir, f"obs_{step}.pkl")
            new_filepath = os.path.join(episode_dir, f"obs_{step-1}.pkl")

            os.rename(filepath, new_filepath)

            
    def rename_keynames(self, task_name):
        print("="*20 + f" {task_name} " + "="*20)
        self.task_name = task_name
        self.dataset_dir = os.path.join(self.
        demonstration_root, "recordings", task_name)
        self.episode_num = len(os.listdir(self.dataset_dir))
        if not os.path.exists(self.dataset_dir):
            print(f"[Error] {task_name} is not in the demonstration direcotory")
            return
        for episode_ind in range(self.episode_num):
            self._rename_keynames(episode_ind)
            

    def _rename_keynames(self, episode_ind):
        episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
        episode_len = len(os.listdir(episode_dir))


        for step in range(episode_len):
            filepath = os.path.join(episode_dir, f"obs_{step}.pkl")

            with open(filepath, "rb") as f:
                data = pickle.load(f)


            data["bimanual"]["left_pose"] = data["bimanual"].pop("left_ee")
            data["bimanual"]["right_pose"] = data["bimanual"].pop("right_ee")

            print(data["bimanual"].keys())

            with open(filepath, "wb") as f:
                pickle.dump(data, f)

    def _get_relative_pose7d(self, curr2base_pose7d, target2base_pose7d):
        curr2base_T = np.eye(4)
        curr2base_T[:3, 3] = curr2base_pose7d[:3]
        curr2base_T[:3, :3] = RT.from_quat(curr2base_pose7d[3:]).as_matrix()

        target2base_T = np.eye(4)
        target2base_T[:3, 3] = target2base_pose7d[:3]
        target2base_T[:3, :3] = RT.from_quat(target2base_pose7d[3:]).as_matrix()

        target2curr_T = np.matmul(np.linalg.inv(curr2base_T), target2base_T)

        p = target2curr_T[:3, 3]
        q = RT.from_matrix(target2curr_T[:3, :3]).as_quat()

        pose7d = np.concatenate((p, q)).astype(np.float32)

        return pose7d




    def parse_to_actions(self):
        for episode_ind in range(self.episode_num):

            print(f"Saving action of episode_{episode_ind} to .pkl file")
            episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
            episode_len = len(glob.glob(os.path.join(episode_dir, "obs_*.pkl")))


            action_qpos = []
            action_pose = []
            prev_left_pose = None
            prev_right_pose = None
            for step in range(episode_len):
                filepath = os.path.join(episode_dir, f"obs_{step}.pkl")

                with open(filepath, 'rb') as f:
                    data = pickle.load(f)

                
                if step:
                    action_qpos.append(np.concatenate((data["bimanual"]["left"], data['bimanual']['right'])))

                    action_left_pose = self._get_relative_pose7d(curr2base_pose7d=prev_left_pose, target2base_pose7d=data["bimanual"]["left_pose"][:-1])
                    action_right_pose = self._get_relative_pose7d(curr2base_pose7d=prev_right_pose, target2base_pose7d=data["bimanual"]["right_pose"][:-1])

                    action_pose.append(np.concatenate((action_left_pose, action_right_pose)))

                prev_left_pose = data["bimanual"]["left_pose"][:-1]
                prev_right_pose = data["bimanual"]["right_pose"][:-1]




            action_qpos = np.stack(action_qpos, axis=0).astype(np.float32)
            action_pose = np.stack(action_pose, axis=0).astype(np.float32)
            

            with open(os.path.join(episode_dir, "action_qpos.pkl"), 'wb') as f:
                pickle.dump(action_qpos, f)
        

            with open(os.path.join(episode_dir, "action_pose.pkl"), 'wb') as f:
                pickle.dump(action_pose, f)
        

    def parse_to_stats(self):
        start_qpos_list = []
        start_pose_list = []
        all_qpos_list = []
        all_pose_list = []
        all_action_qpos_list = []
        all_action_pose_list = []
        all_episode_len = []

        print(f"Saving statistics of {self.task_name} to .pkl file")
        for episode_ind in range(self.episode_num):
            episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
            episode_len = len(glob.glob(os.path.join(episode_dir, "obs_*.pkl")))

            all_episode_len.append(episode_len)


            action_qpos_filepath = os.path.join(episode_dir, f"action_qpos.pkl")

            with open(action_qpos_filepath, 'rb') as f:
                action = pickle.load(f)
                all_action_qpos_list.append(action)


            action_pose_filepath = os.path.join(episode_dir, f"action_pose.pkl")

            with open(action_pose_filepath, 'rb') as f:
                action = pickle.load(f)
                all_action_pose_list.append(action)


            for step in range(episode_len):
                filepath = os.path.join(episode_dir, f"obs_{step}.pkl")

                with open(filepath, 'rb') as f:
                    data = pickle.load(f)

                    if step == 0:
                        start_qpos_list.append(np.concatenate((data["bimanual"]["left"], data['bimanual']['right'])))
                        start_pose_list.append(np.concatenate((data["bimanual"]["left_pose"], data['bimanual']['right_pose'])))
                    all_qpos_list.append(np.concatenate((data["bimanual"]["left"], data['bimanual']['right'])))
                    all_pose_list.append(np.concatenate((data["bimanual"]["left_pose"], data['bimanual']['right_pose'])))
        
        # (episode_num, action_dim)
        start_qpos_array = np.stack(start_qpos_list, axis=0)
        start_pose_array = np.stack(start_pose_list, axis=0)
        # (N1, action_dim)
        all_qpos_array = np.stack(all_qpos_list, axis=0)
        all_pose_array = np.stack(all_pose_list, axis=0)
        # (N2, action_dim)
        all_action_qpos_array = np.concatenate(all_action_qpos_list, axis=0)
        all_action_pose_array = np.concatenate(all_action_pose_list, axis=0)

        start_qpos_mean = np.mean(start_qpos_array, axis=0)
        start_qpos_std = np.std(start_qpos_array, axis=0)
        start_qpos_std = np.clip(start_qpos_std, 1e-2, np.inf) # clipping
        start_pose_mean = np.mean(start_pose_array, axis=0)
        start_pose_std = np.std(start_pose_array, axis=0)
        start_pose_std = np.clip(start_pose_std, 1e-2, np.inf) # clipping


        qpos_mean = np.mean(all_qpos_array, axis=0)
        qpos_std = np.std(start_qpos_array, axis=0)
        qpos_std = np.clip(qpos_std, 1e-2, np.inf) # clipping

        pose_mean = np.mean(all_pose_array, axis=0)
        pose_std = np.std(all_pose_array, axis=0)
        pose_std = np.clip(pose_std, 1e-2, np.inf) # clipping


        action_qpos_mean = np.mean(all_action_qpos_array, axis=0)
        action_qpos_std = np.std(all_action_qpos_array, axis=0)
        action_qpos_std = np.clip(action_qpos_std, 1e-2, np.inf) # clipping

        action_pose_mean = np.mean(all_action_pose_array, axis=0)
        action_pose_std = np.std(all_action_pose_array, axis=0)
        action_pose_std = np.clip(action_pose_std, 1e-2, np.inf) # clipping


        episode_lens = np.array(all_episode_len)


        """
            - start_qpos_mean
            - start_qpos_std
            - start_pose_mean
            - start_pose_std
            - action_qpos_mean
            - action_qpos_std
            - action_pose_mean
            - action_pose_std
            - qpos_mean
            - qpos_std
            - pose_mean
            - pose_std
            - episode_lens
        """
        stats = {"start_qpos_mean": start_qpos_mean, "start_qpos_std": start_qpos_std,
                 "start_pose_mean": start_pose_mean, "start_pose_std": start_pose_std,
                "action_qpos_mean": action_qpos_mean, "action_qpos_std": action_qpos_std,
                "action_pose_mean": action_pose_mean, "action_pose_std": action_pose_std,
                "qpos_mean": qpos_mean, "qpos_std": qpos_std,
                "pose_mean": pose_mean, "pose_std": pose_std,
                "episode_lens": episode_lens}
        
        with open(self.stats_filename, "wb") as f:
            pickle.dump(stats, f)


    def parse_to_camera_videos(self):
        for episode_ind in range(self.episode_num):
            # if episode_ind < 19:
            #     continue

            print(f"Saving camera observations of episode_{episode_ind} to video")
            episode_dir = os.path.join(self.dataset_dir, f"episode_{episode_ind}")
            episode_len = len(glob.glob(os.path.join(episode_dir, "obs_*.pkl")))


            episode_save_dir = os.path.join(self.video_dir, f"episode_{episode_ind}")
            if not os.path.exists(episode_save_dir):
                os.mkdir(episode_save_dir)

            # 初始化视频写入器
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # 编码格式（MP4）
            left_eye_video_writer = cv2.VideoWriter(os.path.join(episode_save_dir, "camLeftEye.mp4"), fourcc, 15, (640, 480))
            right_eye_video_writer = cv2.VideoWriter(os.path.join(episode_save_dir, "camRightEye.mp4"), fourcc, 15, (640, 480))
            left_hand_video_writer = cv2.VideoWriter(os.path.join(episode_save_dir, "camLeftHand.mp4"), fourcc, 15, (640, 480))
            right_hand_video_writer = cv2.VideoWriter(os.path.join(episode_save_dir, "camRightHand.mp4"), fourcc, 15, (640, 480))
            all_video_writer = cv2.VideoWriter(os.path.join(episode_save_dir, "camAll.mp4"), fourcc, 15, (640*4, 480))


            for step in range(episode_len):
                filepath = os.path.join(episode_dir, f"obs_{step}.pkl")

                with open(filepath, 'rb') as f:
                    data = pickle.load(f)
                    anotation_text = str(step)
                    left_eye_video_writer.write(self._put_text_annotation_in_frame(data["camLeftEye"], anotation_text))
                    right_eye_video_writer.write(self._put_text_annotation_in_frame(data["camRightEye"], anotation_text))
                    left_hand_video_writer.write(self._put_text_annotation_in_frame(data["camLeftHand"], anotation_text))
                    right_hand_video_writer.write(self._put_text_annotation_in_frame(data["camRightHand"], anotation_text))

                    # print(data["camLeftEye"].shape)
                    # print(data["camRightEye"].shape)
                    # print(data["camLeftHand"].shape)
                    # print(data["camRightHand"].shape)
                    all_video_writer.write(self._put_text_annotation_in_frame(np.concatenate((data["camLeftEye"],data["camRightEye"],data["camLeftHand"],data["camRightHand"]), axis=1), anotation_text))
            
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
    



if __name__ == "__main__":


    # dataset_dir = os.path.join("/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/demonstrations/processed/pick_and_place/episode_0")
    # N_step = len(glob.glob(os.path.join(dataset_dir, "obs_*")))

    # for ind in range(N_step):
    #     obs_filepath = os.path.join(dataset_dir, f"obs_{ind}.pkl")
    #     with open(obs_filepath, "rb") as f:
    #         data = pickle.load(f)
        
    #     print(ind, ":  ", data["bimanual"]["right"][-1], "    ", data["bimanual"]["left"][-1])

    #     if ind > 1000:
    #         break

    # exit()


    demonstration_root = "/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/demonstrations"

    task_name = "zhihao"
    
    parser = DemonstrationParser(demonstration_root)

    # parser.rename_files(task_name)
    # parser.rename_keynames(task_name)

    # parser.parse_to_actions()

    parser.pre_processing(task_name)


    parser.post_processing(task_name)


