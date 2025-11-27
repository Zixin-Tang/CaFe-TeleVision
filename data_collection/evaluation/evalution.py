#!/usr/bin/python3.8
import os
import sys
import torch
import os
import numpy as np
import pickle
import matplotlib.pyplot as plt
import argparse
import rospy
import cv2
# from bc_act import ACTPolicy
# from bc_cnnmlp import CNNMLPPolicy
from environment import RealEnvironment


# def make_policy(policy_class, policy_config):
#     if policy_class == 'ACT':
#         policy = ACTPolicy(policy_config)
#     elif policy_class == 'CNNMLP':
#         policy = CNNMLPPolicy(policy_config)
#     else:
#         raise NotImplementedError
#     return policy



def test_gpu_cost(policy):

    while True:
        image_data = torch.rand((1, 4, 3, 480, 640), device='cuda')
        qpos_data = torch.rand((1, 16), device='cuda')
        policy(qpos_data, image_data)




def make_policy(ckpt_dir, ckpt_name):
    ckpt_path = os.path.join(ckpt_dir, ckpt_name)
    policy = torch.jit.load(ckpt_path)
    print(f'Loaded: {ckpt_path}')
    return policy


def make_env(env_class, env_config):
    if env_class == "Real":
        env = RealEnvironment(**env_config)
    else:
        raise NotImplementedError
    return env



def eval_act(config, save_episode):
    task_name = config["task_name"]
    ckpt_dir = config['ckpt_dir']
    ckpt_name = config['ckpt_name']
    env_class = config['env_class']
    env_config = config['env_config']
    policy_config = config['policy_config']
    camera_names = config['camera_names']
    action_dim = config['action_dim']
    temporal_agg = config['temporal_agg']

    env = make_env(env_class, env_config)
    # load policy and stats
    policy = make_policy(ckpt_dir, ckpt_name)
    policy.cuda()
    policy.eval()


    query_frequency = policy_config['num_queries']
    if temporal_agg:
        query_frequency = 1
        num_queries = policy_config['num_queries']


    num_rollouts = config["eval_num"]
    success_cnt = 0
    

    print("="*20 + f"Evaluation of {task_name} ({num_rollouts} rollouts)" + "="*20)
    for rollout_id in range(num_rollouts):
        while True:
            flag = input(f"Ready for {rollout_id+1}/{num_rollouts} evaluation? input 'y' to continue...")
            if flag == 'y':
                break

        episode_save_dir = os.path.join(ckpt_dir, "evaluation", f"{ckpt_name}/rollout{rollout_id}")
        if not os.path.exists(episode_save_dir):
            os.makedirs(episode_save_dir)
        if save_episode:
            # 初始化视频写入器
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # 编码格式（MP4）
            video_writer_dict = dict()

            for cam_name in camera_names:
                video_writer_dict[cam_name] = cv2.VideoWriter(os.path.join(episode_save_dir, f"{cam_name}.mp4"), fourcc, env_config["ctrl_fq"], (640, 480))
            
            video_writer_dict["camAll"] = cv2.VideoWriter(os.path.join(episode_save_dir, "camAll.mp4"), fourcc, env_config["ctrl_fq"], (640*len(camera_names), 480))

        ### evaluation loop
        rewards = []
        
        if temporal_agg:
            all_time_actions = torch.zeros([env.max_timesteps, env.max_timesteps+num_queries, action_dim]).cuda()

        with torch.inference_mode():

            done = False
            obs = env.reset()
            while not done:
                image_data, qpos_data = obs
                image_data = image_data.cuda().unsqueeze(0)
                qpos_data = qpos_data.cuda().unsqueeze(0)

                ### query policy
                if env.step_ind % query_frequency == 0:
                    action_chunk = policy(qpos_data, image_data)  # (1, num_queries, action_dim)


                if temporal_agg:
                    all_time_actions[[env.step_ind], env.step_ind:env.step_ind+num_queries] = action_chunk
                    actions_for_curr_step = all_time_actions[:, env.step_ind]
                    actions_populated = torch.all(actions_for_curr_step != 0, axis=1)
                    actions_for_curr_step = actions_for_curr_step[actions_populated]
                    k = 0.01
                    exp_weights = np.exp(-k * np.arange(len(actions_for_curr_step)))
                    exp_weights = exp_weights / exp_weights.sum()
                    exp_weights = torch.from_numpy(exp_weights).cuda().unsqueeze(dim=1)
                    action = (actions_for_curr_step * exp_weights).sum(dim=0, keepdim=True)
                else:
                    action = action_chunk[:, env.step_ind % query_frequency]

                ### step the environment
                obs, reward, done, info = env.step(action, debug=True)
                rewards.append(reward)

                ### for visualization
                if save_episode:
                    frame_list = []
                    for cam_id, cam_name in enumerate(camera_names):
                        frame_list.append((obs[0][cam_id].permute(1, 2, 0).numpy() * 255).astype(np.uint8))
                        video_writer_dict[cam_name].write(frame_list[-1])
                    all_frame = np.concatenate(frame_list, axis=1, dtype=np.uint8)
                    video_writer_dict["allCame"].write(all_frame)

                    for writer in video_writer_dict.values():
                        writer.release()
        success = rewards[-1] == env.env_max_reward
        success_cnt += success

    success_rate = success_cnt * 1. / num_rollouts
    print("Evaluation done!")
    summary_str = f'\nSuccess rate: {success_rate}'
    print(summary_str)
    
    return success_rate



def eval_cnnmlp(config, save_episode):
    task_name = config["task_name"]
    ckpt_dir = config['ckpt_dir']
    ckpt_name = config['ckpt_name']
    # real_robot = config['real_robot']
    env_class = config['env_class']
    env_config = config['env_config']
    camera_names = config['camera_names']

    env = make_env(env_class, env_config)
    # load policy and stats
    policy = make_policy(ckpt_dir, ckpt_name)
    policy.cuda()
    policy.eval()
    
    
    num_rollouts = config["eval_num"]
    success_cnt = 0
    print("="*20 + f"Evaluation of {task_name} ({num_rollouts} rollouts)" + "="*20)
    for rollout_id in range(num_rollouts):
        while True:
            flag = input(f"Ready for {rollout_id+1}/{num_rollouts} evaluation? input 'y' to continue, 'q' to exit...")
            if flag == 'y':
                break
            if flag == 'q':
                exit()

        episode_save_dir = os.path.join(ckpt_dir, "evaluation", f"{ckpt_name}/rollout{rollout_id}")
        if not os.path.exists(episode_save_dir):
            os.makedirs(episode_save_dir)
        if save_episode:
            # 初始化视频写入器
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # 编码格式（MP4）
            video_writer_dict = dict()

            for cam_name in camera_names:
                video_writer_dict[cam_name] = cv2.VideoWriter(os.path.join(episode_save_dir, f"{cam_name}.mp4"), fourcc, env.ctrl_fq, (env.img_width, env.img_height))
            
            video_writer_dict["camAll"] = cv2.VideoWriter(os.path.join(episode_save_dir, "camAll.mp4"), fourcc, env.ctrl_fq, (env.img_width*len(camera_names), env.img_height))

        ### evaluation loop
        rewards = []

        with torch.inference_mode():
            done = False
            obs = env.reset()
            while not done:
                image_data, qpos_data = obs
                image_data = image_data.cuda().unsqueeze(0)
                qpos_data = qpos_data.cuda().unsqueeze(0)

                ### query policy
                action = policy(qpos_data, image_data)  # (1, action_dim)

                ### step the environment
                obs, reward, done, info = env.step(action)
                rewards.append(reward)

                ### for visualization
                if save_episode:
                    frame_list = []
                    for cam_id, cam_name in enumerate(camera_names):
                        frame_list.append((obs[0][cam_id].permute(1, 2, 0).numpy() * 255).astype(np.uint8))
                        video_writer_dict[cam_name].write(frame_list[-1])
                    all_frame = np.concatenate(frame_list, axis=1, dtype=np.uint8)
                    video_writer_dict["allCame"].write(all_frame)

                    for writer in video_writer_dict.values():
                        writer.release()
        success = rewards[-1] == env.env_max_reward
        success_cnt += success

    success_rate = success_cnt * 1. / num_rollouts
    print("Evaluation done!")
    summary_str = f'\nSuccess rate: {success_rate}'
    print(summary_str)
    
    return success_rate

def evaluate(config, save_episode=False):
    policy_class = config["policy_class"]
    if policy_class == "ACT":
        eval_act(config, save_episode)
    elif policy_class == "CNNMLP":
        eval_cnnmlp(config, save_episode)
    else:
        raise NotImplementedError


def replay_demonstration(episode_root, save_episode):
    # tt
    if controller_owner == "tt":
        robot_state_config = {
            "left_arm_qpos": "/panda_left/joint_states",
            "right_arm_qpos": "/panda_right/joint_states",
            "left_arm_pose": "/panda_left/cartesian_states",
            "right_arm_pose": "/panda_right/cartesian_states",
            "left_ee": "/panda_left/gripper_states",
            "right_ee": "/panda_right/gripper_states"
        }

        robot_control_config = {
            "left_arm": "/panda_left/cartesian_command_tele",
            "right_arm": "/panda_right/cartesian_command_tele",
            "left_ee": "/panda_left/execute_franka_gripper_grasp",
            "right_ee": "/panda_right/execute_franka_gripper_grasp"
        }
    else:
    # ym
        robot_state_config = {
            "left_arm_qpos": "/curi_franka_joint_states_left",
            "right_arm_qpos": "/curi_franka_joint_states_right",
            "left_arm_pose": "/curi_franka_end_effector_pose_left",
            "right_arm_pose": "/curi_franka_end_effector_pose_right",
            "left_ee": "/panda_left/gripper_states",
            "right_ee": "/panda_right/gripper_states"
        }

        robot_control_config = {
            "left_arm": "/curi_dual_arm_joint_imp/curi_franka_joint_command_left",
            "right_arm": "/curi_dual_arm_joint_imp/curi_franka_joint_command_right",
            # "left_ee": "/panda_left/execute_franka_gripper_grasp",
            # "right_ee": "/panda_right/execute_franka_gripper_grasp"
        }

    camera_names = ['camLeftEye', 'camRightEye', 'camLeftHand', 'camRightHand']
    task_name = os.path.basename(os.path.dirname(episode_root))

    env_class = "Real"
    env_config = {
        "ctrl_fq": 15, 
        "env_max_reward": 1,
        "norm_stats": None, 
        "extra_timesteps": 200,
        "state_representation": None,  # not used
        "action_representation": None,  # not used
        # RobotInterface
        "arm_qpos_control": controller_owner == "ym",  #TODO hard code
        "ee_type": "gripper",
        "enable_ee": controller_owner != "ym", #TODO hard code
        "robot_state_config": robot_state_config,
        "robot_control_config": robot_control_config,
        # CameraInterface
        "camera_names": camera_names,
        "img_height": 480,
        "img_width": 640
    }

    env = make_env(env_class, env_config)
    env.replay_demonstration(episode_root, save_episode, debug=False)

    # env.replay_record_action(filepath="/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/demonstrations/recordings/pick_and_place/episode_1_bimanual_state.pkl")
    


def make_config(args):

    ckpt_dir = os.path.join(LOG_DIR, args["task_name"], args["resumeid"])
    with open(os.path.join(ckpt_dir, "policy_config.pkl"), "rb") as f:
        policy_config = pickle.load(f)

    with open(os.path.join(ckpt_dir, "dataset_stats.pkl"), "rb") as f:
        norm_stats = pickle.load(f)

    camera_names = ['camLeftEye', 'camRightEye', 'camLeftHand', 'camRightHand']

    config = {
        "task_name": args["task_name"],
        "eval_num": args["eval_num"],
        "ckpt_dir": ckpt_dir,
        "ckpt_name": args["resume_ckpt_name"],
        "env_class": args["env_class"],
        "policy_class": args["policy_class"],
        "policy_config": policy_config,
        "camera_names": camera_names
    }

    if config["env_class"] == "Real":
        # tt
        if controller_owner == "tt":
            robot_state_config = {
                "left_arm_qpos": "/panda_left/joint_states",
                "right_arm_qpos": "/panda_right/joint_states",
                "left_arm_pose": "/panda_left/cartesian_states",
                "right_arm_pose": "/panda_right/cartesian_states",
                "left_ee": "/panda_left/gripper_states",
                "right_ee": "/panda_right/gripper_states"
            }

            robot_control_config = {
                "left_arm": "/panda_left/cartesian_command_tele",
                "right_arm": "/panda_right/cartesian_command_tele",
                "left_ee": "/panda_left/execute_franka_gripper_grasp",
                "right_ee": "/panda_right/execute_franka_gripper_grasp"
            }
        else:
        # ym
            robot_state_config = {
                "left_arm_qpos": "/curi_franka_joint_states_left",
                "right_arm_qpos": "/curi_franka_joint_states_right",
                "left_arm_pose": "/curi_franka_end_effector_pose_left",
                "right_arm_pose": "/curi_franka_end_effector_pose_right",
                # "left_ee": "/panda_left/gripper_states",
                # "right_ee": "/panda_right/gripper_states"
            }

            robot_control_config = {
                "left_arm": "/curi_dual_arm_joint_imp/curi_franka_joint_command_left",
                "right_arm": "/curi_dual_arm_joint_imp/curi_franka_joint_command_right",
                # "left_ee": "/panda_left/execute_franka_gripper_grasp",
                # "right_ee": "/panda_right/execute_franka_gripper_grasp"
            }


        config['env_config'] = {
            "ctrl_fq": 30,
            "env_max_reward": 1,
            "norm_stats": norm_stats, 
            "extra_timesteps": 200,
            "state_representation": policy_config["state_representation"].split("-"),
            "action_representation": policy_config["action_representation"],
            # RobotInterface
            "arm_qpos_control": controller_owner == "ym",  #TODO hard code
            "ee_type": "gripper",
            "enable_ee": controller_owner != "ym", #TODO hard code
            "robot_state_config": robot_state_config,
            "robot_control_config": robot_control_config,
            # CameraInterface
            "camera_names": camera_names,
            "img_height": 480,
            "img_width": 640
        }
    else:
        raise NotImplementedError


    if config["policy_class"] == "ACT":
        config["action_dim"] = policy_config["action_dim"]
        # TODO: hard code
        config['temporal_agg'] = False
    elif config["policy_class"] == "CNNMLP":
        pass
    else:
        raise NotImplementedError
    

    return config


if __name__ == "__main__":
    rospy.init_node("eval_policy")
    parser = argparse.ArgumentParser()
    parser.add_argument('--task_name', action='store', type=str, help='task id', required=False, default="test")
    parser.add_argument('--env_class', action='store', type=str, help='env_class', required=False, default="Real")
    parser.add_argument('--policy_class', action='store', type=str, help='policy_class', required=False, default="ACT")
    parser.add_argument('--eval_num', action='store', type=int, help='required by env_class=Real', required=False, default="10")
    parser.add_argument('--resumeid', action='store', default="actpolicy1", type=str, help='resume experiment id', required=False)
    parser.add_argument('--resume_ckpt_name', action='store', default="traced_jit_27.pt", type=str, help='resume experiment traced jit file', required=False)

    
    args = vars(parser.parse_args())

    assert args["policy_class"].lower() in args["resumeid"], f"policy_class {args['policy_class']} does not match with resumeid {args['resumeid']}"

    # TODO: hard code
    LOG_DIR = "/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/data/logs"



    controller_owner = "tt"  #TODO: hard code
    try:
        # config = make_config(args)
        # evaluate(config, save_episode=True)
        
        replay_demonstration(episode_root="/home/clover/CURI-Bimanual-Teleoperation/src/evalpolicy/assets/demonstrations/processed/test/episode_11", save_episode=False)
    except KeyboardInterrupt:
        sys.exit()


