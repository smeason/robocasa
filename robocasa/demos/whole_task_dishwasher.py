import argparse
import json
import time
from copy import deepcopy
from collections import OrderedDict

import numpy as np
import pickle
import print_robot_info
import mujoco
import robosuite
from robocasa.utils import camera_utils
from robosuite.controllers.parts.controller_factory import load_part_controller_config
from robosuite.robots import ROBOT_CLASS_MAPPING
from robosuite.utils.camera_utils import (
    get_real_depth_map,
    get_camera_intrinsic_matrix,
    get_camera_extrinsic_matrix,
    transform_from_pixels_to_world,
)
from robosuite.utils.sim_utils import check_contact
import open3d as o3d
from robosuite.controllers import load_composite_controller_config
from robosuite.utils.robot_composition_utils import create_composite_robot
from robosuite.wrappers import VisualizationWrapper
from robosuite.controllers.composite.composite_controller import IKSolver, WholeBodyIK
from termcolor import colored

from robocasa.models.scenes.scene_registry import LayoutType, StyleType
from robocasa.scripts.collect_demos import collect_human_trajectory
import cv2
import os
import pandas as pd
from scipy.spatial.transform import Rotation as R
import redis
import matplotlib.pyplot as plt

from logging_config import setup_logging

logger = setup_logging()

logger.info("Hello from demo_Dishwasher.py")

np.set_printoptions(precision=3, suppress=True)

CAMERA_TOP_RACK_KEY = "dishwasher_top_rack_view"
CAMERA_MID_RACK_KEY = "dishwasher_mid_rack_view"
CAMERA_BOT_RACK_KEY = "dishwasher_bot_rack_view"
obs = None
DEFAULT_Q_ANGLES = np.array([0.0, -1.061, -0.026, -2.243, 0.05, 1.527, 0.68, 0, 0, 0, 0, 0])

def set_object_downward_velocity(env, downward_velocity, objects=['plate']):
    print(f"setting {objects} with downward velocity {downward_velocity}")

    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                # print("object root body", obj.root_body)
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                # For rigid bodies, find the DOF index from body_id
                # body_jntadr points to the start index of joints for this body
                # body_dofadr points to the start index of DOFs for this body
                dof_start = env.sim.model.body_dofadr[body_id]
                dof_count = env.sim.model.body_dofnum[body_id]
                
                # print(f"body_id: {body_id}, dof_start: {dof_start}, dof_count: {dof_count}")
                # print(f"qvel shape: {env.sim.data.qvel.shape}")
                
                if dof_count > 0 and dof_start + 2 < len(env.sim.data.qvel):
                    # Set z-velocity (index 2 in the DOF)
                    env.sim.data.qvel[dof_start: dof_start + 3] = [0, 0, downward_velocity]
                    # print(f"Successfully set velocity for {name}")
                else:
                    print(f"DOF range out of qvel bounds for {name}")
        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()

def remove_object_outside_mid_rack(env, objects):
    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                # For rigid bodies, find the DOF index from body_id
                dof_start = env.sim.model.body_dofadr[body_id]
                dof_count = env.sim.model.body_dofnum[body_id]

                pos = env.sim.data.body_xpos[body_id]
                z = float(pos[2])
                # print(f"{name} height: {z:.4f}")
                # print(f"{name} position {pos}")

                if z > 0.685 or z < 0.6:
                    print(f"removing {name} due to out of bounds, height: {z:.4f}")
                    logger.info(f"removing {name} due to out of bounds, height: {z:.4f}")
                    # Only write qpos if the DOF layout supports position (at least 3 DOFs)
                    if dof_count >= 3 and dof_start + 3 <= len(env.sim.data.qpos):
                        env.sim.data.qpos[dof_start: dof_start+3] = [10.0, 10.0, 0.6]
                    else:
                        print(f"Cannot set qpos for {name}; dof_count={dof_count}, dof_start={dof_start}")

                # if dof_count > 0 and dof_start + 2 < len(env.sim.data.qpos):
                #     # qpos indices: [x, y, z, ...] for free bodies
                #     # Set z-pos (index 2)
                #     print(f"{name} height: {env.sim.data.qpos[dof_start + 2]}")
                #     if env.sim.data.qpos[dof_start + 2] > env.mid_rack_height:
                #         print(f"removing {name} due to out of bounds.")
                #         env.sim.data.qpos[dof_start: dof_start+2] = [5.0, -2.0, 1.0]
                # else:
                #     print(f"DOF range out of qvel bounds for {name}")
                env.sim.forward()                 
        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()

def hide_object(env, z_pos, objects=['plate']):
    print(f"setting {objects} to z-position {z_pos}")
    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                # For rigid bodies, find the DOF index from body_id
                dof_start = env.sim.model.body_dofadr[body_id]
                dof_count = env.sim.model.body_dofnum[body_id]

                if dof_count > 0 and dof_start + 2 < len(env.sim.data.qpos):
                    # qpos indices: [x, y, z, ...] for free bodies
                    # Set z-pos (index 2)
                    env.sim.data.qpos[dof_start + 2] += z_pos
                else:
                    print(f"DOF range out of qvel bounds for {name}")
                env.sim.forward()                 
        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()

def get_body_id_from_object_group(env, object_group):
    body_ids = []
    for name, obj in env.objects.items():
        if any(obj_ty in name for obj_ty in object_group):
            body_ids.append(env.sim.model.body_name2id(obj.root_body))
    return body_ids

def get_body_name_from_object_group(env, object_group):
    body_names = []
    for name, obj in env.objects.items():
        if any(obj_ty in name for obj_ty in object_group):
            body_names.append(obj.root_body)
    return body_names

def get_object_position(env, objects=['plate']):
    # returns z_heights of all objects
    z_heights = []
    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                # print(f"getting {name} position")
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                pos = env.sim.data.body_xpos[body_id]
                quat = env.sim.data.body_xquat[body_id]

                z_heights.append(pos[2])

        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()
        
    return z_heights

def object_group_has_settled(env, body_names, lin_thresh=2e-2, ang_thresh=5e-2):
    lin_v = 0
    ang_v = 0
    for name in body_names:
        # print(env.sim.data.get_body_xvelp("fork_0_main"))
        lin_v = max(np.linalg.norm(env.sim.data.get_body_xvelp(name)), lin_v)
        ang_v = max(np.linalg.norm(env.sim.data.get_body_xvelr(name)), ang_v)
    
    # print("lin_v", lin_v, "ang_v", ang_v)
    return (lin_v < lin_thresh and ang_v < ang_thresh)

def object_group_has_made_contact(env, body_names, lin_thresh=2e-2):
    max_lin_v = 0
    for name in body_names:
        print("name velocity", env.sim.data.get_body_xvelp(name))
        max_lin_v = max(abs(env.sim.data.get_body_xvelp(name)[2]), max_lin_v)
    
    print("lin_v", max_lin_v)
    return (max_lin_v < lin_thresh)

def randomize_camera_pos(env, camera_name = "dishwasher_top_rack_view"):
    cam_id = env.sim.model.camera_name2id(camera_name)

    if camera_name not in env._cam_configs:
        print("non-existent camera_name", camera_name)
        return
    
    camera = env._cam_configs[camera_name]
    range_x = camera["range_x"]
    range_y = camera["range_y"]
    range_z = camera["range_z"]
    
    new_x = np.random.uniform(*range_x)
    new_y = np.random.uniform(*range_y)
    new_z = np.random.uniform(*range_z)

    # print(f"camera quaternion before {env.sim.model.cam_quat[cam_id]}")
    env.sim.model.cam_pos[cam_id] = [new_x, new_y, new_z]
    env.sim.forward()   # update states
    # logger.info(f"new quat: {env.sim.model.cam_quat[cam_id]}")
    print(f"camera set to {new_x:.2f} {new_y:.2f} {new_z:.2f}")
    # print(f"camera quaternion after {env.sim.model.cam_quat[cam_id]}")
    # Get rack pose relative to camera (or vice versa)

def randomize_camera_pos_with_sideview(env, camera_name = "dishwasher_bot_rack_view"):
    cam_id = env.sim.model.camera_name2id(camera_name)

    if camera_name not in env._cam_configs:
        print("non-existent camera_name", camera_name)
        return
    
    camera = env._cam_configs[camera_name]
    range_x = camera["range_x"]
    range_y = camera["range_y"]
    range_z = camera["range_z"]
    range_x_side = camera["range_x"]
    range_y_side = camera["range_y"]
    threshold = camera["range_y_threshold"]
    range_z_side = camera["range_z"]
    
    y = np.random.uniform(*range_y)

    if abs(y) >= threshold:
        # sample side camera positions higher
        x = np.random.uniform(*range_x_side)
        if y < 0:
            y = np.random.uniform(range_y_side[0], -threshold)
        else:
            y = np.random.uniform(threshold, range_y_side[1])
        z = np.random.uniform(*range_z_side)
    else:
        x = np.random.uniform(*range_x)
        y = np.random.uniform(*range_y)
        z = np.random.uniform(*range_z)

    env.sim.model.cam_pos[cam_id] = [x, y, z]
    env.sim.forward()
    # logger.info(f"new quat: {env.sim.model.cam_quat[cam_id]}")
    obs, _, _, _ = env.step(np.zeros(env.action_dim))
    print(f"camera set to {x:.2f} {y:.2f} {z:.2f}")

def camera_pose_relative_to_body(env, camera_name, rack):
    from numpy.linalg import inv
    """Returns Pose of Rack relative to world, and Pose of camera relative to world, Pose of rack relative to camera"""
    cam_id = env.sim.model.camera_name2id(camera_name)
    # body_id = model.body(body_name).id

    cam_pos = env.sim.data.cam_xpos[cam_id]
    # cam_pos = env.sim.model.cam_xpos[cam_id]
    cam_R = env.sim.data.cam_xmat[cam_id].reshape(3, 3) # T_world_cam?
    cam_R_scipy = R.from_matrix(cam_R)
    cam_quat = cam_R_scipy.as_quat()
    cam_quat_wxyz = [cam_quat[3], cam_quat[0], cam_quat[1], cam_quat[2]]
    T_world_cam = np.eye(4)
    T_world_cam[:3,:3] = cam_R
    T_world_cam[:3, 3] = cam_pos

    if rack == 'bot':
        rack_pos, rack_quat = env.dishwasher.get_bot_rack_pose(env)
    elif rack == 'mid':
        rack_pos, rack_quat = env.dishwasher.get_mid_rack_pose(env)
    elif rack == 'top':
        rack_pos, rack_quat = env.dishwasher.get_top_rack_pose(env)
    else:
        raise ValueError("invalid rack string [bot, mid, top] are possible options")
    rack_R_scipy = R.from_quat([rack_quat[1], rack_quat[2], rack_quat[3], rack_quat[0]]) # mujoco uses w, x, y, z order
    T_world_rack = np.eye(4)
    T_world_rack[:3,:3] = rack_R_scipy.as_matrix()
    T_world_rack[:3, 3] = rack_pos

    T_cam_rack = inv(T_world_cam) @ T_world_rack
    R_cam_rack = T_cam_rack[:3,:3]
    R_cam_rack_scipy = R.from_matrix(R_cam_rack)
    quat_cam_rack = R_cam_rack_scipy.as_quat()
    quat_cam_rack_wxyz = [quat_cam_rack[3], quat_cam_rack[0], quat_cam_rack[1], quat_cam_rack[2]]
    t_cam_rack = T_cam_rack[:3,3]

    # print(f'cam_pos {cam_pos} cam_quat {cam_quat}, rack_pos {rack_pos} rack_quat {rack_quat}, quat_cam_rack {quat_cam_rack}, t_cam_rack {t_cam_rack}')
    
    # body_pos = data.xpos[body_id]
    # body_quat = data.xquat[body_id]

    # body_R = np.zeros((3, 3))
    # mujoco.mju_quat2Mat(body_R.ravel(), body_quat)

    # R_rel = body_R.T @ cam_R
    # t_rel = body_R.T @ (cam_pos - body_pos)
    # print("types", type(rack_pos), type(rack_quat), type(cam_pos), type(cam_quat), type(quat_cam_rack), type(t_cam_rack))
    return rack_pos, rack_quat, cam_pos.tolist(), cam_quat_wxyz, t_cam_rack.tolist(), quat_cam_rack_wxyz

def print_body_names(env):
    print("Available bodies:")
    for i, body_name in enumerate(env.sim.model.body_names):
        print(f"  [{i}] {body_name}")

def add_camera_noise(env, cam_id, camera_name, enable_pos_noise=True, pos_scale=0.05, 
                     enable_rot_noise=True, rot_scale=3):
                     
    if enable_pos_noise:
        pos_noise = env.rng.normal(loc=0, scale=pos_scale, size=(1, 3))[0]

        old_pos = env.sim.model.cam_pos[cam_id] # env._cam_configs[camera]["pos"]
        new_pos = [pos + n for pos, n in zip(old_pos, pos_noise)]
        env.sim.model.cam_pos[cam_id] = list(new_pos)
        # env._cam_configs[camera]["pos"] = list(new_pos)

    if enable_rot_noise:
        # Read current real orientation
        R_matrix = env.sim.data.cam_xmat[cam_id].reshape(3, 3)
        logger.info(f'real orientation matrix {R}')
        old_euler = R.from_quat(env.sim.model.cam_quat[cam_id]).as_euler(
            "xyz", degrees=True
        )   ##### Need to change quat to xyzw format for scipy
        logger.info(f'old euler {old_euler}')

        # Disable tracking
        env.sim.model.cam_mode[cam_id] = 0
        # env.sim.model.cam_targetbodyid[cam_id] = -1
        euler_noise = env.rng.normal(loc=0, scale=rot_scale, size=(1, 3))[0]
        logger.info(f"euler noise: {euler_noise}")

        
        # Apply rotation noise
        R_noise = R.from_euler(
            'xyz', euler_noise, degrees=True
        ).as_matrix()

        R_new = R_noise @ R_matrix

        # Write back as quaternion
        env.sim.model.cam_quat[cam_id] = R.from_matrix(
            R_new
        ).as_quat()

        #####

        # old_euler = Rotation.from_quat(env.sim.model.cam_quat[cam_id]).as_euler(
        #     "xyz", degrees=True
        # )
        # # old_euler = Rotation.from_quat(env._cam_configs[camera]["quat"]).as_euler(
        # #     "xyz", degrees=True
        # # )
        # logger.info(f"old quat: {env.sim.model.cam_quat[cam_id]}")
        # logger.info(f"old quat from cam_configs: {env._cam_configs[camera_name]['quat']}")

        # new_euler = [eul + n for eul, n in zip(old_euler, euler_noise)]
        # # logger.info(f"new euler: {new_euler}")
        # new_quat = Rotation.from_euler("xyz", new_euler, degrees=True).as_quat()
        # env.sim.model.cam_quat[cam_id] = list(new_quat)
        # # env._cam_configs[camera]["quat"] = list(new_quat)

def take_pictures(env, camera_key, num_pictures=10, rack='bot'):
    for i in range(0, num_pictures):
        # Run environment step
        # obs, _, _, info = env.step(zero_action)
        if rack == 'bot':
            randomize_camera_pos_with_sideview(env, camera_key)
        else:
            randomize_camera_pos(env, camera_key)
        obs, _, _, _ = env.step(np.zeros(env.action_dim))

        img_file_name = f'{env.dataset_folder_full}{camera_key}_{i}_image.png'
        depth_file_name = f'{env.dataset_folder_full}{camera_key}_{i}_depth.png'
        img = np.flipud(obs[f"{camera_key}_image"])
        cv2.imwrite(img_file_name, img)
        print(f"saved image to {img_file_name}")
        depth_img = np.flipud(obs[f"{camera_key}_depth"])
        # depth_img = depth_img.astype(np.float32)
        # np.save(depth_file_name.replace('.png', '.npy'), depth_img)
        # depth_min = min(depth_img)
        # depth_max = max(depth_img)
        # depth_img = cv2.normalize(depth_img, None, 0, 255, cv2.NORM_MINMAX)
        # depth_img = depth_img.astype(np.uint8)
        depth_img = (depth_img * 10000).astype(np.uint16)  # scale to mm, store as 16-bit
        cv2.imwrite(depth_file_name, depth_img)
        print(f"saved depth image to {depth_file_name}")

        env.df.loc[len(env.df)] = [env.curr_sample_id, rack, i, env.dataset_folder_full]

        rack_pos, rack_quat, cam_pos, cam_quat, t_cam_rack, quat_cam_rack = camera_pose_relative_to_body(env, camera_key, rack)
        # each rack view is separate
        json_data = deepcopy(env.json_template)
        json_data["image"] = img_file_name
        json_data["depth"] = depth_file_name
        # print("TYPES:", type(cam_pos), type(cam_quat), type(quat_cam_rack), type(t_cam_rack))
        json_data["T_world_cam"]["trans"] = cam_pos
        json_data["T_world_cam"]["quat"] = cam_quat
        json_data["T_cam_rack"]["trans"] = t_cam_rack
        json_data["T_cam_rack"]["quat"] = quat_cam_rack

        # json_data["depth_min"] = depth_min
        # json_data["depth_max"] = depth_max
        # json_data["object_type"] = ?
        env.json_data[rack].append(json_data)

def simulate_until_settle_by_step(env, obs, object_group, body_names, step_limit=100, max_fr=60):
    step_count = 0
    avg_fr_time = 0
    start_t = time.time()
    neutral_action = get_current_joint_angles(obs, print_info=False)
    neutral_action = np.append(neutral_action, [0, 0, 0, 0, 0])
    while True:
        start = time.time()
        obs, _, _, _ = env.step(neutral_action)
        # if render:
        #     env.render()
        if max_fr is not None:    # simulate at 60 fps
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            avg_fr_time -= diff
            if diff > 0:
                time.sleep(diff)
        elapsed_t = time.time() - start_t
        step_count += 1
        # print("step count", step_count, "elapsed_t", elapsed_t)
        if step_count > step_limit:
            print(f"objects simulated for {step_limit} steps in {elapsed_t:.2f} seconds")
            set_object_downward_velocity(env, downward_velocity=0,
                                            objects=object_group if isinstance(object_group, list) else [object_group])
            avg_fr_time /= step_count
            print("avg_fr_time", avg_fr_time)
            return obs
            break

def simulate_until_settle(env, obs, object_group, body_names, step_limit=100, max_fr=60):
    step_count = 0
    settle_count = 0
    avg_fr_time = 0
    start_t = time.time()
    neutral_action = get_current_joint_angles(obs, print_info=False)
    neutral_action = np.append(neutral_action, [0, 0, 0, 0, 0])
    while True:
        start = time.time()
        obs, _, _, _ = env.step(neutral_action)
        # if render:
        #     env.render()
        if max_fr is not None:    # simulate at 60 fps
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            avg_fr_time -= diff
            if diff > 0:
                time.sleep(diff)
        elapsed_t = time.time() - start_t
        step_count += 1
        # print("step count", step_count, "elapsed_t", elapsed_t)
        if (elapsed_t > 0.5 and object_group_has_settled(env, body_names, lin_thresh=1e-1, ang_thresh=1e-1)) or step_count > step_limit:
            settle_count += 1
            if settle_count >= 4: # wait until 30 timesteps to confirm stable settling
                print(f"objects have settled in {elapsed_t:.2f} seconds")
                set_object_downward_velocity(env, downward_velocity=0,
                                                objects=object_group if isinstance(object_group, list) else [object_group])
                avg_fr_time /= step_count
                print("avg_fr_time", avg_fr_time)
                return obs
                break
        # time.sleep(0.5)

def simulate_by_time(env, obs, step_limit=100, max_fr=60):
    step_count = 0
    neutral_action = get_current_joint_angles(obs, print_info=False)
    neutral_action = np.append(neutral_action, [0, 0, 0, 0, 0])
    while True:
        start = time.time()
        obs, _, _, _ = env.step(neutral_action)
        # if render:
        #     env.render()
        if max_fr is not None:    # simulate at 60 fps
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            if diff > 0:
                time.sleep(diff)
        step_count += 1
        if step_count > step_limit:
            return obs
            break

def simulate_by_time_with_interrupt(env, obs, max_time: int = 200, base_actions = [0, 0, 0, 0, 0], close_env: bool = True):
    print(f"simulating for max of {max_time}s. Press (Ctrl+C) to stop early")
    curr_joint_angles = get_current_joint_angles(obs, print_info=True)
    all_joint_angles = np.append(curr_joint_angles, base_actions)
    sim_start_t = time.time()
    try:
        while True:
            start = time.time()
            # Run environment step
            obs, _, _, _ = env.step(all_joint_angles)

            if render:
                env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)

            if time.time() - sim_start_t > max_time:
                return obs
                break
    except KeyboardInterrupt:
        print("Interrupted (Ctrl+C)")
    finally:
        if close_env:
            # cleanup for end
            print("Closing environment")
            env.close()
    return obs

def save_object_poses(env, objects, rack):
    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                # # For rigid bodies, find the DOF index from body_id
                # dof_start = env.sim.model.body_dofadr[body_id]
                # dof_count = env.sim.model.body_dofnum[body_id]

                pos = env.sim.data.body_xpos[body_id]
                env.json_data[f'{rack}_meta']['object_poses'][f'{name}'] = {}
                env.json_data[f'{rack}_meta']['object_poses'][f'{name}']['trans'] = pos.tolist()
                # print(f"{name} pos")
                quat = env.sim.data.body_xquat[body_id] # w, x, y, z order
                env.json_data[f'{rack}_meta']['object_poses'][f'{name}']['rot'] = quat.tolist()
                # print(f"{name} quat")
                env.sim.forward()                 
        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()

def rgbd_to_pointcloud(color_np, depth_np, intrinsic, extrinsic=np.eye(4), trunc=2.0):
    """
    Convert a single RGBD image pair to a point cloud.
    
    extrinsic: 4x4 transform from camera frame to world frame
    """
    color = o3d.geometry.Image(np.ascontiguousarray(color_np))
    # color = o3d.geometry.Image(np.ascontiguousarray(color_np).astype(np.uint8))
    # depth = o3d.geometry.Image(np.ascontiguousarray(depth_np).astype(np.float32))
    depth = o3d.geometry.Image(np.ascontiguousarray(depth_np))

    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color,
        depth,
        depth_scale=1.0,      # if depth is in mm; use 1.0 if already in meters
        depth_trunc=trunc,         # max depth in meters
        convert_rgb_to_intensity=False,
    )

    pcd = o3d.geometry.PointCloud.create_from_rgbd_image(
        rgbd,
        intrinsic,
        extrinsic=extrinsic,# np.linalg.inv(extrinsic),  # o3d expects camera-from-world
    )
    return pcd

def combine_rgbd_to_pointcloud(
    color1, depth1,
    color2, depth2,
    intrinsic,
    T_cam1_world,   # 4x4: transform of cam1 in world frame
    T_cam2_world,   # 4x4: transform of cam2 in world frame (= T_cam1_world @ T_cam1_to_cam2)
    trunc=2.0
):
    pcd1 = rgbd_to_pointcloud(color1, depth1, intrinsic, extrinsic=T_cam1_world, trunc=trunc)
    pcd2 = rgbd_to_pointcloud(color2, depth2, intrinsic, extrinsic=T_cam2_world, trunc=trunc)

    # Merge both point clouds
    combined = pcd1 + pcd2
    return combined

def is_collision(env, q, geoms_1=['mobilebase0_g0_col', 'mobilebase0_g1_col', 'mobilebase0_g2_col', 
         'robot0_link0_collision', 'robot0_link1_collision',
         'robot0_link2_collision', 'robot0_link3_collision',
         'robot0_link4_collision', 'robot0_link5_collision',
         'robot0_link6_collision', 'robot0_link8_collision', 
            'mobilebase0_pedestal_feet_col']):
    from robosuite.utils.sim_utils import check_contact
    # return False
    # Set the state
    env.sim.data.qpos[env.robots[0]._ref_joint_pos_indexes] = q
    env.sim.forward()
    
    # check_contacts() returns True if any collision exists 
    # that isn't specifically excluded in the XML
    return check_contact(env.sim, geoms_1)

def rrt(env, q_start, q_goal, n_iter=1500, step_size=0.1, goal_bias=0.1, joint_limits=[[-2,2], [-2,2], [-2,2], [-2,2], [-2,2], [-2,2], [-2,2]]):
    nodes = [q_start]
    parents = {0: None}

    for it in range(n_iter):
        if np.random.rand() < goal_bias:
            q_rand = q_goal
        else:
            q_rand = np.random.uniform(joint_limits[:,0], joint_limits[:,1])

        # Find nearest node
        dists = np.linalg.norm(np.array(nodes) - q_rand, axis=1)
        nearest_idx = np.argmin(dists)
        q_near = nodes[nearest_idx]

        # Move step_size toward q_rand
        direction = q_rand - q_near
        norm = np.linalg.norm(direction)
        if norm > step_size:
            direction = direction / norm * step_size
        q_new = q_near + direction

        # Collision Check
        if not is_collision(env, q_new):
            nodes.append(q_new)
            new_idx = len(nodes) - 1
            parents[new_idx] = nearest_idx

            # Check if close to goal
            if np.linalg.norm(q_new - q_goal) < step_size:
                # build path
                path = [q_goal]
                curr = new_idx
                while curr is not None:
                    path.append(nodes[curr])
                    curr = parents[curr]
                print(f"Goal reached in {it} iterations!")
                return path[::-1] 
                
    return None

def rrt_star(env, q_start, q_goal, n_iter=1000, step_size=0.05, goal_bias=0.1, search_radius=0.3):
    # Use actual robot limits (ensure these are np.arrays)
    robot = env.robots[0]
    joint_limits = env.sim.model.jnt_range[robot._ref_joint_pos_indexes]
    
    nodes = [q_start]
    parents = {0: None}
    costs = [0.0]  # Cost from start to each node
    
    best_goal_idx = None
    min_goal_cost = np.inf

    for it in range(n_iter):
        # 1. Sample with Goal Bias
        if np.random.rand() < goal_bias:
            q_rand = q_goal
        else:
            q_rand = np.random.uniform(joint_limits[:, 0], joint_limits[:, 1])

        # 2. Find nearest node to expand tree
        nodes_np = np.array(nodes)
        dists = np.linalg.norm(nodes_np - q_rand, axis=1)
        nearest_idx = np.argmin(dists)
        q_near = nodes[nearest_idx]

        # 3. Steer toward q_rand
        direction = q_rand - q_near
        dist = np.linalg.norm(direction)
        if dist > step_size:
            q_new = q_near + (direction / dist) * step_size
        else:
            q_new = q_rand

        # 4. Collision Check for q_new
        if not is_collision(env, q_new):
            # --- RRT* START: FIND BEST PARENT ---
            new_idx = len(nodes)
            
            # Find all nodes within search_radius
            dists_to_new = np.linalg.norm(nodes_np - q_new, axis=1)
            near_indices = np.where(dists_to_new <= search_radius)[0]
            
            # Default parent is the nearest one
            best_parent_idx = nearest_idx
            min_cost = costs[nearest_idx] + np.linalg.norm(q_new - q_near)
            
            # Look for a better parent in the neighborhood
            for neighbor_idx in near_indices:
                new_cost = costs[neighbor_idx] + np.linalg.norm(q_new - nodes[neighbor_idx])
                if new_cost < min_cost:
                    # Check if the path between neighbor and q_new is clear
                    if not is_path_collision(env, nodes[neighbor_idx], q_new):
                        best_parent_idx = neighbor_idx
                        min_cost = new_cost
            
            # Add node to tree
            nodes.append(q_new)
            parents[new_idx] = best_parent_idx
            costs.append(min_cost)
            
            # --- RRT* REWIRE: IMPROVE NEIGHBORS ---
            for neighbor_idx in near_indices:
                cost_via_new = costs[new_idx] + np.linalg.norm(nodes[neighbor_idx] - q_new)
                if cost_via_new < costs[neighbor_idx]:
                    if not is_path_collision(env, q_new, nodes[neighbor_idx]):
                        parents[neighbor_idx] = new_idx
                        costs[neighbor_idx] = cost_via_new
            # --- RRT* END ---

            # 5. Check for goal
            dist_to_goal = np.linalg.norm(q_new - q_goal)
            if dist_to_goal < step_size:
                current_total_cost = costs[new_idx] + dist_to_goal
                if current_total_cost < min_goal_cost:
                    min_goal_cost = current_total_cost
                    best_goal_idx = new_idx

    # Build the best path found
    if best_goal_idx is not None:
        path = [q_goal]
        curr = best_goal_idx
        while curr is not None:
            path.append(nodes[curr])
            curr = parents[curr]
        return path[::-1]
        
    return None

def is_path_collision(env, q1, q2, steps=5):
    """Helper to check if the straight line between two nodes is clear."""
    for i in range(1, steps + 1):
        q_check = q1 + (q2 - q1) * (i / steps)
        if is_collision(env, q_check):
            return True
    return False


def interpolate_path(path, num_samples=100):
    from scipy.interpolate import CubicSpline
    """
    path: np.array of shape (N, num_joints)
    num_samples: how many points you want in the smooth path
    """
    # 1. Create a normalized time vector for the original waypoints
    # (e.g., if you have 5 waypoints, t is [0, 1, 2, 3, 4])
    t_original = np.linspace(0, 1, len(path))
    
    # 2. Fit the spline (bc_type='clamped' ensures zero velocity at start/end)
    cs = CubicSpline(t_original, path, axis=0, bc_type='clamped')
    
    # 3. Create a denser time vector for the smooth output
    t_smooth = np.linspace(0, 1, num_samples)
    smooth_path = cs(t_smooth)
    
    return smooth_path

def setup_device(control_device: str):
    # initialize device
    from robosuite.devices import Keyboard
    device = Keyboard(env=env, pos_sensitivity=4.0, rot_sensitivity=4.0)
    return device

def initialize_dataset(env, config):
    # Grab reference to controller config and convert it to json-encoded string
    env_info = json.dumps(config)

    env.dataset_root_path = '../../datasets/dishwasher/'
    env.dataset_csv_path = f'{env.dataset_root_path}overview.csv'

    # Load the data into a DataFrame
    env.df = pd.read_csv(env.dataset_csv_path)
    
    latest_sample_id = int(env.df['sample_id'].max())
    env.curr_sample_id = latest_sample_id + 1

    env.dataset_folder = f"sample_{env.curr_sample_id}/"
    env.dataset_folder_full = f'{env.dataset_root_path}{env.dataset_folder}'
    env.json_path_full = f'{env.dataset_root_path}{env.dataset_folder}sample_{env.curr_sample_id}.json'
    logger.info(f"dataset_folder {env.dataset_folder}")
    
    env.json_template = {
        "image": "",
        "depth": "",
        "mask": "",
        "cam_intrinsics": {},
        "T_world_cam": {"trans": [], "quat": [] },
        "T_cam_rack": {"trans": [], "quat": [] },
        "gravity_vector": [],
    }

    # create folder if doesn't exist
    os.makedirs(env.dataset_folder_full, exist_ok=True)

def setup_dishwasher_rack_with_objects(env, obs):
    print("Opening bottom rack")
    env.dishwasher.open_bot_rack(env=env, frac=1.0)
    
    print("Placing bottom rack objects-----------------")
    env.sim.model.opt.gravity[:] = [0, 0, 0]
    env.sim.model.opt.density = 0
    env.sim.model.opt.viscosity = 0
    env.sim.forward()

    # print("Setting gravity to 0")
    # BOT_RACK_OBJECT_GROUPS = ["medium_plate"]
    # set_object_downward_velocity(env, downward_velocity=-0.3, objects=BOT_RACK_OBJECT_GROUPS)
    # set_object_downward_velocity(env, downward_velocity=0, objects=["small_plate", "cup", "mug", "spoon", "fork"])
    # # hide_object(env, 3, objects=["small_plate", "cup", "mug", "spoon", "fork"])
    # print("Let bottom rack objects settle")
    # top_rack_body_names = get_body_name_from_object_group(env, BOT_RACK_OBJECT_GROUPS)
    # obs = simulate_until_settle(env, obs, BOT_RACK_OBJECT_GROUPS, top_rack_body_names, 10)


    print("Placing middle rack objects-----------------")
    print("Opening middle rack")
    MID_RACK_OBJECT_GROUPS = ["glass_cup", "small_cup", "mug"]
    env.dishwasher.open_mid_rack(env=env, frac=1.0)
    # hide_object(env, -3, objects=["small_plate", "cup", "mug", "spoon", "fork"])
    set_object_downward_velocity(env, downward_velocity=-0.3, objects=MID_RACK_OBJECT_GROUPS)
    print("Let middle rack objects settle")
    mid_rack_body_names = get_body_name_from_object_group(env, MID_RACK_OBJECT_GROUPS)
    print("mid_rack_body_names", mid_rack_body_names)
    obs = simulate_until_settle(env, obs, MID_RACK_OBJECT_GROUPS, mid_rack_body_names, 15)
    
    MID_RACK_OBJECT_GROUPS = ["small_plate"]
    set_object_downward_velocity(env, downward_velocity=-0.6, objects=MID_RACK_OBJECT_GROUPS)
    mid_rack_body_names = get_body_name_from_object_group(env, MID_RACK_OBJECT_GROUPS)
    print("mid_rack_body_names (glass_cup)", mid_rack_body_names)
    # simulate_until_settle_by_step(env, MID_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=4)
    set_object_downward_velocity(env, downward_velocity=-0.3, objects=MID_RACK_OBJECT_GROUPS)
    obs = simulate_until_settle(env, obs, MID_RACK_OBJECT_GROUPS, mid_rack_body_names, 13)
    obs = simulate_by_time(env, obs, step_limit=8)

    # # need a failsafe to remove any objects that are stuck and will obstruct the top rack from opening
    # # can do push pull on the middle rack to settle the objects
    # MID_RACK_OBJECT_GROUPS = ["glass_cup", "small_cup", "mug", "small_plate"]
    # remove_object_outside_mid_rack(env, MID_RACK_OBJECT_GROUPS)
    
    # env.dishwasher.move_mid_rack_force(env, duration=0.3, force_magnitude=4.0, max_fr=60)
    # env.dishwasher.move_mid_rack_force(env, duration=0.3, force_magnitude=-4.0, max_fr=60)

    # print("Placing top rack objects-----------------")
    # print("Opening top rack")
    # TOP_RACK_OBJECT_GROUPS = ["spoon", "fork"]
    # env.dishwasher.open_top_rack(env=env, frac=1.0)
    # set_object_downward_velocity(env, downward_velocity=-3.0, objects=TOP_RACK_OBJECT_GROUPS)
    # print("Let top rack objects settle")
    # top_rack_body_names = get_body_name_from_object_group(env, TOP_RACK_OBJECT_GROUPS)
    # obs = simulate_until_settle_by_step(env, TOP_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=5)
    # set_object_downward_velocity(env, downward_velocity=-0.4, objects=TOP_RACK_OBJECT_GROUPS)
    # obs = simulate_until_settle(env, obs, TOP_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=6)
    ## set_object_downward_velocity(env, downward_velocity=0, objects=TOP_RACK_OBJECT_GROUPS)

    # print("original gravity type", type(original_gravity))
    env.sim.model.opt.gravity[:] = original_gravity/5
    env.sim.model.opt.density = original_density
    env.sim.model.opt.viscosity = original_viscosity
    env.sim.forward()

    sim_start_t = time.time()
    step_count = 0
    while True:
        start = time.time()
        # Run environment step
        obs, _, _, _ = env.step(DEFAULT_Q_ANGLES) # zero_action
        # if render:
        #     env.render()

        if max_fr is not None:
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            if diff > 0:
                time.sleep(diff)

        if step_count > 5:
            break
        step_count += 1

    env.sim.model.opt.gravity[:] = original_gravity

    print("total initialization time of tableware in rack", (time.time() - total_elapsed_t))
    logger.info(f'total initialization time of tableware in rack {(time.time() - total_elapsed_t):.2f}')
    return obs

def take_pictures_all_racks_and_save(MID_RACK_OBJECT_GROUPS, BOT_RACK_OBJECT_GROUPS):
    # Take pictures of mid rack
    print("Taking pictures of middle rack")
    env.dishwasher.move_top_rack_force(env, duration=0.7, force_magnitude=6.0, max_fr=60)
    env.dishwasher.move_mid_rack_force(env, duration=0.7, force_magnitude=-6.0, max_fr=60)
    env.dishwasher.move_mid_rack_force(env, duration=0.3, force_magnitude=2.5, max_fr=60)
    simulate_by_time(env, step_limit=10)
    save_object_poses(env, MID_RACK_OBJECT_GROUPS, 'mid')

    # Take pictures of bot rack
    print("Taking pictures of bottom rack")
    env.dishwasher.move_mid_rack_force(env, duration=0.7, force_magnitude=6.0, max_fr=60)
    env.dishwasher.move_bot_rack_force(env, duration=0.7, force_magnitude=-6.0, max_fr=60)
    env.dishwasher.move_bot_rack_force(env, duration=0.3, force_magnitude=2.5, max_fr=60)
    simulate_by_time(env, step_limit=10)
    save_object_poses(env, BOT_RACK_OBJECT_GROUPS, 'bot')

    # save dataframe
    env.df.to_csv(env.dataset_csv_path, index=False)

    # save json dataset
    print(env.json_data)
    with open(env.json_path_full, 'w', encoding='utf-8') as f:
        json.dump(env.json_data, f, indent=4)

def get_current_joint_angles(obs, print_info=False):
    """Returns joint angles as np.array of shape [6,1]"""
    cos_vals = obs['robot0_joint_pos_cos']
    sin_vals = obs['robot0_joint_pos_sin']
    joint_angles = np.arctan2(sin_vals, cos_vals)
    if print_info:
        print(f"Joint Positions: {joint_angles}")
    return joint_angles

def solve_goal_q_with_ik(env, robot, robot_config, ik_solver, goal_pos, goal_pose_posquat):
    goal_pos = goal_pose_posquat[:3]    
    goal_quat = goal_pose_posquat[3:]   # wxyz
    print(f"solving for goal q with ik. goal_pose {goal_pose_posquat}")
    for i in range(200):
        # Get the next joint positions
        q_goal = ik_solver.solve(target_action=goal_pose_posquat)
        # print(f"i: {i}, q_goal: {q_goal}")
        
        # IMPORTANT: Update the underlying sim data so the NEXT 
        # solve() call knows where the robot is now
        env.sim.data.qpos[robot._ref_joint_pos_indexes] = q_goal # wxyz
        env.sim.forward() # Update kinematics
        
        # # Optional: Check convergence
        # current_eef_pos = env.sim.data.site_xpos[env.sim.model.site_name2id(robot_config["end_effector_sites"][0])]
        # error = np.linalg.norm(goal_pos - current_eef_pos)
        # if error < 1e-4:
        #     break
        
        # Position error
        current_eef_pos = env.sim.data.site_xpos[env.sim.model.site_name2id(robot_config["end_effector_sites"][0])]
        pos_error = np.linalg.norm(goal_pos - current_eef_pos)

        # Orientation error — get rotation matrix and convert to quaternion
        site_id = env.sim.model.site_name2id(robot_config["end_effector_sites"][0])
        xmat = env.sim.data.site_xmat[site_id].reshape(3, 3)
        current_quat = robosuite.utils.transform_utils.mat2quat(xmat)  # returns xyzw
        current_quat = np.roll(current_quat, 1) # convert xyzw to wxyz
        if i < 10:
            print("Current_quat", current_quat)

        # Quaternion distance: q and -q represent the same rotation, so take min
        quat_error = min(
            np.linalg.norm(goal_quat - current_quat),
            np.linalg.norm(goal_quat + current_quat)
        )

        # print(f"pos_error: {pos_error:.6f}, quat_error: {quat_error:.6f}")

        if pos_error < 1e-4 and quat_error < 1e-4:
            break

    if pos_error > 1e-4 or quat_error > 1e-4:
        print(f"COULD NOT CONVERGE TO FIND SOLUTION. pos_error: {pos_error:.6f}, quat_error: {quat_error:.6f}")
    return q_goal

def visualize_goal_position_test(env, q_goal):
    input("TEST GOAL")
    env.sim.data.qpos[env.robots[0]._ref_joint_pos_indexes] = q_goal
    env.sim.forward()
    action = np.append(q_goal, [0, 0, 0, 0, 0])
    for _ in range(1):
        obs, _, _, _ = env.step(action)
    cos_vals = obs['robot0_joint_pos_cos']
    sin_vals = obs['robot0_joint_pos_sin']
    joint_angles = np.arctan2(sin_vals, cos_vals)
    print("goal joint angles:", joint_angles)
    print("expected joint an:", q_goal)
    return obs

def find_trajectory(q_start, q_goal, joint_limits, algorithm: str = "RRTStar",
                    traj_length: int = 30):
    """
    Returns: an interpolated path in joint space with length "traj_length"
        using the algorithm provided
    """
    from rrt_algorithms.rrt.rrt_connect import RRTConnect
    from rrt_algorithms.rrt.rrt_star import RRTStar
    from rrt_algorithms.search_space.search_space import SearchSpace
    from rrt_algorithms.utilities.obstacle_generation import generate_random_obstacles
    from rrt_algorithms.utilities.plotting import Plot

    # X_dimensions = np.array([(0, 100), (0, 100)])  # dimensions of Search Space
    print(f"RRT\nq_start: {q_start}\nq_goal:{q_goal}")
    x_init = tuple(q_start)  # starting location
    x_goal = tuple(q_goal)  # goal location

    q = 0.05  # length of tree edges
    r = 0.03  # length of smallest edge to check for intersection with obstacles
    max_samples = 1024  # max number of samples to take before timing out
    prc = 0.1  # probability of checking for a connection to goal

    # create search space
    print("JOINT LIMITS", joint_limits)
    X = SearchSpace(joint_limits)

    # create rrt_search
    if algorithm.lower() == "rrtstar":
        rrt = RRTStar(X, q, x_init, x_goal, max_samples, r, prc, rewire_count=32)
        path = rrt.rrt_star()
    elif algorithm.lower() == "rrtconnect":
        rrt_connect = RRTConnect(X, q, x_init, x_goal, max_samples, r, prc)
        path = rrt_connect.rrt_connect()

    path_array = []
    if path:
        for step in path:
            path_array.append(list(step))
            print("path:", np.array(list(step)))
    else:
        raise RuntimeError(f'Could not find a path for robot between {q_start} and {q_goal}')
    
    
    inter_path = interpolate_path(path_array, num_samples=traj_length)
    # for step in inter_path:
    #     print("inter path:", step)

    return inter_path

def get_free_joint_name(env, body_name):
    all_joint_names = [env.sim.model.joint_id2name(i) for i in range(env.sim.model.njnt)]
    joint_name = next((s for s in all_joint_names if body_name in s), None)
    print("free joint name", joint_name)
    return joint_name

def rot_x(theta):
    """Rotation matrix around X-axis"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [1,  0,  0],
        [0,  c, -s],
        [0,  s,  c]
    ])

def rot_y(theta):
    """Rotation matrix around Y-axis"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [ c, 0,  s],
        [ 0, 1,  0],
        [-s, 0,  c]
    ])

def rot_z(theta):
    """Rotation matrix around Z-axis"""
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])

def check_grasp_collision(env, gripper="PandaGripper"):
    if gripper == "PandaGripper":
        finger1_contact = check_contact(env.sim, geoms_1=['finger1_pad_collision'])
        finger2_contact = check_contact(env.sim, geoms_1=['finger2_pad_collision'])
        # gripper._important_geoms
        return finger1_contact and finger2_contact
    elif gripper == "JacoThreeFingerGripper":
        thumb_contact = check_contact(env.sim, geoms_1=['gripper0_right_thumb_pad_collision'])
        index_contact = check_contact(env.sim, geoms_1=['gripper0_right_index_pad_collision'])
        pinky_contact = check_contact(env.sim, geoms_1=['gripper0_right_pinky_pad_collision'])
        # print(obs["robot0_gripper_qpos"])
        # touch_thumb = env.sim.data.sensor('gripper0_right_touch_thumb').data[0]   # scalar
        # touch_index = env.sim.data.sensor('gripper0_right_touch_index').data[0]
        # touch_pinky = env.sim.data.sensor('gripper0_right_touch_pinky').data[0]
        # print("touch_thumb", touch_thumb, "touch_index", touch_index, "touch_pinky", touch_pinky)
        # touch_thumb = robot.get_sensor_measurement("gripper0_right_touch_thumb")
        # touch_index = robot.get_sensor_measurement("gripper0_right_touch_index")
        # touch_pinky = robot.get_sensor_measurement("gripper0_right_touch_pinky")
        # print("touch_thumb", touch_thumb, "touch_index", touch_index, "touch_pinky", touch_pinky)
        return thumb_contact and index_contact and pinky_contact

def quat_to_yaw(quat):
    """Convert quaternion [x, y, z, w] to yaw angle."""
    x, y, z, w = quat
    return np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))

def make_scene_static(env, obs):
    env.sim.model.opt.gravity[:] = [0, 0, 0]
    env.sim.model.opt.density = 0
    env.sim.model.opt.viscosity = 0
    env.sim.forward()
    print("make scene static")
    obs = simulate_by_time_with_interrupt(env, obs, 0.05, close_env=False)
    return obs


def make_scene_dynamic(env, obs, original_gravity, original_density, original_viscosity):
    env.sim.model.opt.gravity[:] = original_gravity
    env.sim.model.opt.density = original_density
    env.sim.model.opt.viscosity = original_viscosity
    env.sim.forward()
    obs = simulate_by_time_with_interrupt(env, obs, 0.05, close_env=False)
    return obs

def set_gripper_position(env, obs, grip_pos: float = 0):
    GRIPPER_ACTION_IDX = 7
    curr_joint_angles = get_current_joint_angles(obs, print_info=False)
    curr_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    close_gripper_action = np.zeros(env.action_dim)
    close_gripper_action[GRIPPER_ACTION_IDX] = grip_pos # idx 7 is gripper (+ve is close, -ve is open)
    curr_close_gripper_action = curr_joint_angles + close_gripper_action
    num_steps = 20
    confirm_grasp_counter = 0
    confirm_grasp_steps = 5

    for _ in range(num_steps):
        start = time.time()
        obs, _, _, _ = env.step(curr_close_gripper_action)
        # if render:
        #     env.render()
        elapsed = time.time() - start
        diff = 1 / max_fr*2 - elapsed
        if diff > 0:
            time.sleep(diff)

        # grasp and hold for extra steps
        if check_grasp_collision(env, gripper=args.grippers):
            confirm_grasp_counter += 1

        if confirm_grasp_counter >= confirm_grasp_steps:
            break
    
    # reset to zero if gripper is using velocity control
    # curr_close_gripper_action[7] = 0
    # obs, _, _, _ = env.step(curr_close_gripper_action)
    return obs

def close_gripper(env, obs, final_grip_pos: float, num_steps = 20):
    GRIPPER_ACTION_IDX = 7
    curr_joint_angles = get_current_joint_angles(obs, print_info=False)
    curr_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    close_gripper_action = np.zeros(env.action_dim)
    close_gripper_action[GRIPPER_ACTION_IDX] = final_grip_pos # idx 7 is gripper (+ve is close, -ve is open)
    curr_close_gripper_action = curr_joint_angles + close_gripper_action
    confirm_grasp_counter = 0
    confirm_grasp_steps = 5

    for i in range(num_steps):
        print(f"Closing gripper, step {i+1}/{num_steps}")
        start = time.time()
        obs, _, _, _ = env.step(curr_close_gripper_action)
        # if render:
        #     env.render()
        elapsed = time.time() - start
        diff = 1 / max_fr*2 - elapsed
        if diff > 0:
            time.sleep(diff)

        # grasp and hold for extra steps
        if check_grasp_collision(env, gripper=args.grippers):
            confirm_grasp_counter += 1
            if confirm_grasp_counter >= confirm_grasp_steps:
                break
    
    # reset to zero if gripper is using velocity control
    # curr_close_gripper_action[7] = 0
    # obs, _, _, _ = env.step(curr_close_gripper_action)
    return obs

def open_gripper(env, obs, final_grip_pos: float, num_steps = 20):
    GRIPPER_ACTION_IDX = 7
    curr_joint_angles = get_current_joint_angles(obs, print_info=False)
    curr_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    close_gripper_action = np.zeros(env.action_dim)
    close_gripper_action[GRIPPER_ACTION_IDX] = final_grip_pos # idx 7 is gripper (+ve is close, -ve is open)
    curr_close_gripper_action = curr_joint_angles + close_gripper_action

    for _ in range(num_steps):
        start = time.time()
        obs, _, _, _ = env.step(curr_close_gripper_action)
        # if render:
        #     env.render()
        elapsed = time.time() - start
        diff = 1 / max_fr*2 - elapsed
        if diff > 0:
            time.sleep(diff)
    
    # reset to zero if gripper is using velocity control
    # curr_close_gripper_action[7] = 0
    # obs, _, _, _ = env.step(curr_close_gripper_action)
    return obs

def turn_base_by_angle(env, obs, angle=np.pi/2, max_speed=1.0, min_speed=0.4):
        """
        angle: positive is CCW, negative is CW
        min_speed: should be below 0.4 to prevent oscillation
        """
        curr_joint_angles = get_current_joint_angles(obs, print_info=True)
        all_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
        sim_start_t = time.time()
        start_yaw = quat_to_yaw(obs["robot0_base_quat"])  # Note: obs["robot0_base_quat"] is xyzw order
        goal_yaw = quat_to_yaw(obs["robot0_base_quat"]) + angle
        TURN_ACTION_INDEX = 10
        
        # max_diff = goal_yaw - start_yaw
        max_diff = (goal_yaw - start_yaw + np.pi) % (2 * np.pi) - np.pi
        while True:
            start = time.time()
            # Run environment step
            obs, _, _, _ = env.step(all_joint_angles)
            print(obs["robot0_base_quat"])

            if render:
                env.render()
            
            current_yaw = quat_to_yaw(obs["robot0_base_quat"])  # Note: obs["robot0_base_quat"] is xyzw order
            yaw_diff = goal_yaw - current_yaw
            yaw_diff = (yaw_diff + np.pi) % (2 * np.pi) - np.pi  # normalize
            if abs(yaw_diff) <= 1e-2:
                break
            
            raw = yaw_diff / abs(max_diff) * max_speed  # proportional control speed
            control = np.sign(raw) * max(abs(raw), min_speed)
            all_joint_angles[TURN_ACTION_INDEX] = np.clip(control, -max_speed, max_speed) # yaw_diff / max_diff * speed

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)

            if time.time() - sim_start_t > 30:
                break
        return obs

def move_base_by_dist(env, obs, dist=1.0, max_speed=1.0, min_speed=0.4, slow_zone=0.2):
    """
    dist: in metres  (positive for forward, negative for backward)
    min_speed: should be below 0.4 to prevent oscillation
    """
    def get_forward_vector(quat):
        """Get robot's forward direction in world frame from xyzw quaternion."""
        x, y, z, w = quat
        # Rotate unit forward vector [0, -1, 0] by quaternion
        fwd_x = (1 - 2*(y**2 + z**2))
        fwd_y = (2*(x*y + w*z))
        # fwd_x = -(2*(x*y - w*z))
        # fwd_y = -(1 - 2*(x**2 + z**2))
        return np.array([fwd_x, fwd_y])

    def get_projected_progress(start_xy, current_xy, forward_vec):
        """Project displacement onto robot's forward axis."""
        displacement = current_xy - start_xy
        return np.dot(displacement, forward_vec)

    curr_joint_angles = get_current_joint_angles(obs, print_info=True)
    all_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    sim_start_t = time.time()

    start_xy = obs["robot0_base_pos"][:2]
    forward_vec = get_forward_vector(obs["robot0_base_quat"])
    print("forward_vec", forward_vec)
    # start_pos = obs["robot0_base_pos"][0]  # Note: obs["robot0_base_quat"] is xyzw order
    # goal_pos = obs["robot0_base_pos"][0] + dist
    FOR_BACK_ACTION_INDEX = 8
    # max_speed *= -1
    # min_speed *= -1
    
    max_diff = dist
    while True:
        start = time.time()
        
        # Project current displacement onto forward axis
        current_xy = obs["robot0_base_pos"][:2]
        progress = get_projected_progress(start_xy, current_xy, forward_vec)
        pos_diff = dist - progress  # remaining distance (signed)

        print(f"Progress: {progress:.3f}m, Remaining: {pos_diff:.3f}m")

        if abs(pos_diff) <= 1e-2:
            break
        elif abs(pos_diff) > slow_zone:
            control = np.sign(pos_diff) * max_speed
            all_joint_angles[FOR_BACK_ACTION_INDEX] = np.clip(control, -max_speed, max_speed)
        else:
            # proportional control with min_speed
            raw = pos_diff / abs(max_diff) * max_speed
            control = np.sign(raw) * max(abs(raw), min_speed)
            all_joint_angles[FOR_BACK_ACTION_INDEX] = np.clip(control, -max_speed, max_speed)

        obs, _, _, _ = env.step(all_joint_angles)
        print(obs["robot0_base_pos"][:2])

        if render:
            env.render()

        if max_fr is not None:
            elapsed = time.time() - start
            sleep_time = 1 / max_fr - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

        if time.time() - sim_start_t > 30:
            print("Timeout!")
            break
    return obs

def rotate_object(env, obs, object_name="small_plate_1_place"):
    """Manually rotate object using keyboard input for testing"""
    curr_joint_angles = get_current_joint_angles(obs, print_info=True)
    all_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    sim_start_t = time.time()
    while True:
        try:
            while True:
                start = time.time()
                # Run environment step
                obs, _, _, _ = env.step(all_joint_angles)

                if render:
                    env.render()

                if max_fr is not None:
                    elapsed = time.time() - start
                    diff = 1 / max_fr - elapsed
                    if diff > 0:
                        time.sleep(diff)

                if time.time() - sim_start_t > 30:
                    break
        except KeyboardInterrupt:
            print("Interrupted (Ctrl+C)")
        
        rotation_axis = input("enter rotation")
        if rotation_axis == "q":
            break

        try:
            rotation_angle = float(input("enter angle (degrees): "))
            theta = np.deg2rad(rotation_angle)
        except ValueError:
            print("Invalid number")
            continue

        if rotation_axis.lower() == "x":
            R_matrix = rot_x(theta)
        elif rotation_axis.lower() == "y":
            R_matrix = rot_y(theta)
        elif rotation_axis.lower() == "z":
            R_matrix = rot_z(theta)
        else:
            print("Invalid axis, choose x, y, or z")
            continue

        pose[:3, :3] = pose[:3, :3] @ R_matrix
        spawn_object(env, body_id, object_name, pose)

def get_robot_base_pose(obs, robot_base_name):
    pos = obs[f"{robot_base_name}_pos"]
    quat = obs[f"{robot_base_name}_quat"] # xyzw order
    R_matrix = R.from_quat(quat).as_matrix()    # scipy is scalar last by default
    T = np.eye(4)
    T[:3, 3] = pos
    T[:3, :3] = R_matrix
    return T

def rotate_EE(env, obs, robot, robot_config, ik_solver, initial_pos, initial_quat):
    """Manually rotate object using keyboard input for testing"""
    curr_joint_angles = get_current_joint_angles(obs, print_info=True)
    all_joint_angles = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    sim_start_t = time.time()
    current_quat = initial_quat # wxyz
    while True:
        try:
            while True:
                start = time.time()
                # Run environment step
                obs, _, _, _ = env.step(all_joint_angles)

                if render:
                    env.render()

                if max_fr is not None:
                    elapsed = time.time() - start
                    diff = 1 / max_fr - elapsed
                    if diff > 0:
                        time.sleep(diff)

                if time.time() - sim_start_t > 30:
                    break
        except KeyboardInterrupt:
            print("Interrupted (Ctrl+C)")
        
        rotation_axis = input("enter rotation")
        if rotation_axis == "q":
            return obs
            break

        try:
            rotation_angle = float(input("enter angle (degrees): "))
            theta = np.deg2rad(rotation_angle)
        except ValueError:
            print("Invalid number")
            continue

        if rotation_axis.lower() == "x":
            R_matrix = rot_x(theta)
        elif rotation_axis.lower() == "y":
            R_matrix = rot_y(theta)
        elif rotation_axis.lower() == "z":
            R_matrix = rot_z(theta)
        else:
            print("Invalid axis, choose x, y, or z")
            continue

        new_R = R.from_quat(np.roll(current_quat,-1)).as_matrix() @ R_matrix # scipy assumes xyzw order
        new_quat = np.roll(R.from_matrix(new_R).as_quat(), 1) # convert back to quat (wxyz)
        print("new_quat", new_quat)
        goal_pose_posquat = np.concatenate([initial_pos, new_quat]) # convert back to quat
        q_goal = solve_goal_q_with_ik(env, robot, robot_config, ik_solver, initial_pos, goal_pose_posquat)
        obs = visualize_goal_position_test(env, q_goal)
        obs = simulate_by_time_with_interrupt(env, obs, 1, close_env=False)
        current_quat = new_quat


class TaskCoordinator:
    def __init__(self):
        # Connect to local Redis instance
        self.r = redis.Redis(host='localhost', port=6379, db=0)
        self.pubsub = self.r.pubsub()
        
        # Subscribe to the response channel
        self.pubsub.subscribe('placement_results', 'YOLO_results', 'SAM_results')
        # self.pubsub.subscribe('placement_results')
        # self.pubsub.subscribe('YOLO_results')
        # self.pubsub.subscribe('SAM_results')
        print("Main Program: Connected to Redis. Waiting for worker...")

    def send_point_cloud(self, pcd_array, rack_name, obj_type):
        """Serializes and sends data to the worker environment"""
        data_packet = {
            'pcd': pcd_array,
            'rack': rack_name,
            'object_type': obj_type
        }
        # Serialize dictionary to bytes
        serialized_data = pickle.dumps(data_packet)
        
        print(f"Main: Sending point cloud for {obj_type}...")
        self.r.publish('point_clouds', serialized_data)

    def wait_for_response(self, timeout=10):
        """Blocks until a result is received on the response channel"""
        start_time = time.time()
        while (time.time() - start_time) < timeout:
            message = self.pubsub.get_message(ignore_subscribe_messages=True)
            if message:
                # Deserialize the result
                result = pickle.loads(message['data'])
                print("RECIEVED MESSAGE")
                print(f'wait time: {(time.time() - start_time):.3f}')
                return result
            time.sleep(0.01) # Small sleep to prevent high CPU usage
        
        print('Timeout')
        return None
    
    def send_YOLO_object_rec(self, obj_type):
        """Sends a YOLO object recognition request to the worker environment"""
        data_packet = {
            'object_type': obj_type
        }
        serialized_data = pickle.dumps(data_packet)
        
        print(f"Main: Sending YOLO object recognition request for {obj_type}...")
        self.r.publish('yolo_requests', serialized_data)
    
    

    def close(self):
        self.pubsub.unsubscribe()
        self.r.close()
        print("Main: Closed Redis connection.")

max_fr = 60

if __name__ == "__main__":
    # source C:/Users/samso/miniconda3/Scripts/activate robocasa
    # Arguments
    # setup redis
    coordinator = TaskCoordinator()

    ###### ROBOT SETUP AND CONFIG ######
    parser = argparse.ArgumentParser()
    # parser.add_argument("--task", type=str, default="PnPCounterToCab", help="task")
    parser.add_argument("--layout", type=int, help="kitchen layout (choose number 0-9)")
    parser.add_argument("--style", type=int, help="kitchen style (choose number 0-11)")
    # parser.add_argument("--robot", type=str, help="robot", default="PandaOmron")
    args = parser.parse_args()

    args.task = "PnPDishwasher"
    args.robot='PandaOmron'
    args.grippers='PandaGripper'#'JacoThreeFingerGripper'
    args.base='OmronMobileBaseCustom'
    args.base_types = 'OmronMobileBaseCustom'
    name = f"Custom{args.robot}"

    if args.robot not in ROBOT_CLASS_MAPPING:
        raise ValueError(f"Robot {args.robot} not found in ROBOT_CLASS_MAPPING \n" f"{ROBOT_CLASS_MAPPING.keys()}")

    print("robot name:", name)
    create_composite_robot(name, base=args.base, robot=args.robot, grippers=args.grippers)

    raw_layouts = dict(
        map(lambda item: (item.value, item.name.lower().capitalize()), LayoutType)
    )
    layouts = OrderedDict()
    for k in sorted(raw_layouts.keys()):
        if k < -0:
            continue
        layouts[k] = raw_layouts[k]

    raw_styles = dict(
        map(lambda item: (item.value, item.name.lower().capitalize()), StyleType)
    )
    styles = OrderedDict()
    for k in sorted(raw_styles.keys()):
        if k < 0:
            continue
        styles[k] = raw_styles[k]

    composite_controller_config = load_composite_controller_config(controller="BASIC", robot=name)
    composite_controller_config["body_parts"]["right"]["type"] = "JOINT_POSITION"
    print('composite controller', composite_controller_config["body_parts"]["right"]["output_min"])
    composite_controller_config["body_parts"]["right"]["output_min"] = -1
    composite_controller_config["body_parts"]["right"]["output_max"] = 1
    composite_controller_config["body_parts"]["right"]["input_type"] = "absolute"
    composite_controller_config["body_parts"]["right"]["interpolation"] = "linear"
    # Create argument configuration
    config = {
        "env_name": args.task,
        "robots": args.robot,
        "controller_configs": composite_controller_config, # load_controller_config(default_controller='JOINT_POSITION'),# load_part_controller_config(default_controller='JOINT_POSITION'),#load_composite_controller_config(controller="JOINT_POSITION", robot=name), #controller="BASIC"
        "layout_ids": 1,
        "style_ids": 0,
        "translucent_robot": False,
    }
    SPAWN_OBJECTS = [
        # {"id": 0, "rack": 'mid', "object_grp": 'small_plate_1', "object_type": 'small_plate', 'num': 1, 'n_placed': 0}, 
        # {"id": 1, "rack": 'mid', "object_grp": 'glass_cup_1', "object_type": 'cup', 'num': 1, 'n_placed': 0}, 
        # {"id": 2, "rack": 'mid', "object_grp": 'small_plate_1', "object_type": 'small_plate', 'num': 1, 'n_placed': 0}, 
        # {"id": 3, "rack": 'mid', "object_grp": 'glass_cup_1', "object_type": 'cup', 'num': 1, 'n_placed': 0}, 
        {"id": 0, "rack": 'mid', "object_grp": 'small_cup_1', "object_type": 'teacup', 'num': 1, 'n_placed': 0}, 
        {"id": 1, "rack": 'mid', "object_grp": 'mug_1', "object_type": 'mug', 'num': 1, 'n_placed': 0}, 
    #  {"rack": 'bot', "object_grp": 'medium_plate_1', "object_type": 'large_plate', 'num': 1, 'n_placed': 0},
                     ]
    # SPAWN_OBJECTS = [{"rack": 'mid', "object_grp": 'small_plate_1', "object_type": 'small_plate', 'num': 1, 'n_placed': 0}, 
    #                  {"rack": 'mid', "object_grp": 'glass_cup_1', "object_type": 'cup', 'num': 1, 'n_placed': 0}, 
    #                  {"rack": 'mid', "object_grp": 'small_cup_1', "object_type": 'teacup', 'num': 1, 'n_placed': 0}, 
    #                  {"rack": 'mid', "object_grp": 'mug_1', "object_type": 'mug', 'num': 1, 'n_placed': 0}, 
    #                  {"rack": 'bot', "object_grp": 'medium_plate_1', "object_type": 'large_plate', 'num': 1, 'n_placed': 0},]
    SPAWN_OBJECT_INITIAL_ROTATION = {
    'small_plate': [-90, 0, 0],
    'large_plate': [-90, 0, 0],
    'cup': [0, 0, 0],# sideways:[0, 90, 0],
    'teacup': [0, 10, 90], # sideways:[0, 90, -90],
    'mug': [0, 0, -90], # sideways:[0, 90, -90],
    } # x, y, z in degrees

    SPAWN_OBJECT_INITIAL_OFFSET = {
    'small_plate': np.array([0, 0, 0.04]),
    'large_plate': np.array([0, 0, 0.08]),
    'cup': np.array([0, 0, 0.033]),
    'teacup': np.array([0, 0, -0.01]),
    'mug': np.array([0, 0, 0.026]),
    } # x, y, z in metres, applied after rotation

    # temporary
    GOAL_QUAT = { # robot EE facing downwards
    'small_plate': [0.074, 0.732, -0.676, -0.047],
    'large_plate': [0.074, 0.732, -0.676, -0.047],
    'cup': [0.074, 0.732, -0.676, -0.047], #R.from_euler('xyz', [-75, 90, 0], degrees=True).as_quat(), # xyzw
    'teacup': [0.074, 0.732, -0.676, -0.047],   #R.from_euler('xyz', [0, -60, 0], degrees=True).as_quat(), # xyzw
    'mug': [0.074, 0.732, -0.676, -0.047],     #R.from_euler('xyz', [-90, 90, 0], degrees=True).as_quat(), # xyzw
    }

    args.renderer = "mjviewer"
    ###### ROBOT SETUP AND CONFIG DONE ######--------------------------

    ###### SETUP MUJOCO AND ROBOSUITE ENVIRONMENT ######--------------------------
    print(colored("Initializing environment...", "yellow"))
    total_elapsed_t = time.time()

    env = robosuite.make(
        **config,
        gripper_types=args.grippers,
        base_types=args.base_types,
        has_renderer=True, # True for onscreen-rendering, false for getting camera observations
        has_offscreen_renderer=True, # Needs to be True for image obs
        render_camera=None,
        ignore_done=True,
        use_camera_obs=True,
        # camera_names=["dishwasher_view", "dishwasher_top_rack_view",
        #             "dishwasher_mid_rack_view", "dishwasher_bot_rack_view",
        #             "robot0_agentview_center"],
        camera_names=['robot0_robotview',# 'robot0_agentview_center', 
                    'robot0_agentview_left', 'robot0_agentview_right', 'robot0_frontview', 
                    'robot0_eye_in_hand', 'mobilebase0_base_camera'],
        camera_heights=480,
        camera_widths=480,
        camera_depths=True,
        control_freq=20, #20
        renderer=args.renderer,
        hard_reset=False,
        spawn_objects = SPAWN_OBJECTS,
    )   # ROBOT INITIAL POSITION IS SET IN kitchen_dishwasher.py
    print("Camera names:", env.camera_names)
    print("env.spawn_objects", env.spawn_objects)
    env.viewer.vopt.flags[mujoco.mjtVisFlag.mjVIS_SITE] = 0
    ## Available "camera" names = ('robot0_robotview', 'robot0_agentview_center', 
    # 'robot0_agentview_left', 'robot0_agentview_right', 'robot0_frontview', 
    # 'robot0_eye_in_hand', 'mobilebase0_base_camera', 'dishwasher_view', 
    # 'dishwasher_bot_rack_view', 'dishwasher_mid_rack_view', 'dishwasher_top_rack_view')

    layout = 1
    style = 0

    env.layout_and_style_ids = [[layout, style]]
    print(colored(
            f"Showing configuration:\n    Layout: {layouts[layout]}\n    Style: {styles[style]}",
            "green"))
    print()
    print(colored(
            "Spawning environment...",
            "yellow"))
    render = (args.renderer != "mjviewer")
    # setup_device("keyboard")
    ep_meta = env.get_ep_meta()
    lang = ep_meta.get("lang", None)
    print(colored(f"Instruction: {lang}", "green"))

    original_gravity = env.sim.model.opt.gravity.copy()
    original_density = env.sim.model.opt.density
    original_viscosity = env.sim.model.opt.viscosity
    env.dishwasher.bottom_rack_setup = True

    ###### initialize dataset ######--------------------------
    # initialize_dataset(env, config)

    if render:
        # ID = 2 always corresponds to agentview
        env.render()

    zero_action = np.zeros(env.action_dim)
    for _ in range(1):
        # do a dummy step thru base env to initalize things, but don't record the step
        obs, _, _, _ = env.step(zero_action)
        
    ###### SETUP MUJOCO AND ROBOSUITE ENVIRONMENT DONE ######--------------------------

    obs = setup_dishwasher_rack_with_objects(env, obs)


    default_joints = env.robots[0].init_qpos
    print("DEFAULT POSITION JOINT ANGLES", default_joints)
    
    for _ in range(25):
        start = time.time()
        # do a dummy step thru base env to initalize things, but don't record the step
        obs, _, _, _ = env.step(DEFAULT_Q_ANGLES)
        # if render:
        #     env.render()
        elapsed = time.time() - start
        diff = 1 / max_fr - elapsed
        if diff > 0:
            time.sleep(diff)
    
    print_robot_info.print_robot_model(env)
    print_robot_info.print_ee_pose(env)


    ###### Set active robot ######--------------------------

    #     active_robot = env.robots[device.active_robot]
    #     active_arm = device.active_arm
    
    robot = env.robots[0]
    robot.print_action_info()
    # print_robot_info.print_available_bodies(env)
    joint_ids = env.robots[0]._ref_joint_pos_indexes
    joint_names = [env.sim.model.joint_id2name(i) for i in joint_ids]
    # jnt_range is an (n_joints, 2) array: [min, max]
    joint_limits = env.sim.model.jnt_range[joint_ids]
    for i, (j_min, j_max) in enumerate(joint_limits):
        print(f"Joint {i} ({joint_names[i]}): Min={j_min:.4f}, Max={j_max:.4f}")

    robot_config = { # used for IK solver among other things
        "joint_names": joint_names,
        "end_effector_sites": ['gripper0_right_grip_site'], # e.g. "robot0_right_hand"
        # "end_effector_sites": ['gripper0_right_ee_x', 'gripper0_right_ee_y', 'gripper0_right_ee_z', 
        #                        'gripper0_right_ft_frame', 'gripper0_right_grip_site', 
        #                        'gripper0_right_grip_site_cylinder'], # e.g. "robot0_right_hand"
        "mocap_bodies": [], # Not needed if passing absolute actions
        "nullspace_gains": [1.0] * len(joint_names)
    }
    ik_solver = IKSolver(model=env.sim.model._model, data=env.sim.data._data,
                        robot_config=robot_config, damping=0.05,
                        integration_dt=0.1, max_dq=2.0,
                        input_rotation_repr="quat_wxyz",
                        input_action_repr="absolute")
    print("robotconfig", env.robot_configs)

    print("OBS keys", obs.keys())
    print(obs["robot0_eef_pos"], obs["robot0_eef_quat"])
    print(obs["robot0_base_pos"])
    print(obs["robot0_gripper_qpos"])
    print(obs["robot0_eef_quat_site"])
    print(obs['robot0_proprio-state'])

    # touch_thumb = env.sim.data.sensor('gripper0_right_touch_thumb')#.data[0]   # scalar
    # print("touch_thumb", touch_thumb)
    # touch_index = env.sim.data.sensor('gripper0_right_touch_index').data[0]
    # touch_pinky = env.sim.data.sensor('gripper0_right_touch_pinky').data[0]
    # print("touch_index", touch_index)
    # print("touch_pinky", touch_pinky)
    
    # touch_thumb = robot.get_sensor_measurement("gripper0_right_touch_thumb")
    # touch_index = robot.get_sensor_measurement("gripper0_right_touch_index")
    # touch_pinky = robot.get_sensor_measurement("gripper0_right_touch_pinky")
    # print("touch_thumb", touch_thumb, "touch_index", touch_index, "touch_pinky", touch_pinky)

    # print_robot_info.print_robot_collision_geoms(env)


    ###### SETUP DISHWASHER RACK ######--------------------------
    # take_pictures_all_racks_and_save(env)
    print_robot_info.print_robot_controller_and_action_limits(env)

    
    ###### CLOSE DISHWASHER ######--------------------------



    ###### OBJECT PLACEMENT SETUP ######--------------------------


    ###### NAVIGATE TO DISHWASHER RACK ######
    # curr_joint_angles = get_current_joint_angles(obs, print_info=False)
    # action = np.append(curr_joint_angles, [0, 0, 0, 0, 0])
    # action[8] = -1  # idx 7 is base forward/backward (+ve is forward, -ve is backward)
    # action[9] = 1  # idx 8 is base sideways (+ve is left, -ve is right)
    # action[10] = 0.6     # idx 9 is base turn (+ve is CCW, -ve is CW)
    # # action[11] = 0.3    # idx 10 is vertical column (+ve is up, -ve is down) | 0.4 is pretty fast
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0.4, 0, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[-0.4, 0, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0.4, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, -0.4, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0.4, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, -0.4, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0, 0, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0, 0.4, 0], close_env=False)
    

    obs = turn_base_by_angle(env, obs, angle=-np.pi/2, max_speed=1.5, min_speed=0.4)
    obs = move_base_by_dist(env, obs, dist=0.15, max_speed=1.0, min_speed=0.4)
    env.dishwasher.open_mid_rack(env=env, frac=1.0)
    # simulate_by_time_with_interrupt(env, obs, 1, base_actions=[0, 0, 0, -0.8, 0], close_env=False)
    # simulate_by_time_with_interrupt(env, obs, 100, base_actions=[0, 0, 0, 0, 0], close_env=True)
    # exit(0)

    ### Open dishwasher ###--------------------------



    ### Spawn object between gripper ###--------------------------
    # print('env.OBJECT_PLACEMENT_NAMES', env.OBJECT_PLACEMENT_NAMES)

    for tableware_dict in SPAWN_OBJECTS:
        RACK = tableware_dict["rack"]
        OBJECT_TYPE = tableware_dict["object_type"]
        NUM_OBJECTS = tableware_dict["num"]
        OBJECT_IDX = tableware_dict["n_placed"]
        SIM_NAME = tableware_dict['sim_name']

        print(f"Spawning {NUM_OBJECTS} {OBJECT_TYPE} for placement...")
        obs = open_gripper(env, obs, -1, num_steps=10)

        obs = make_scene_static(env, obs)
        
        # get current end-effector position
        ee_pos = obs['robot0_eef_pos']
        ee_quat = obs['robot0_eef_quat'] # xyzw
        ee_R = R.from_quat(ee_quat).as_matrix()
        
        # gripper0_right_grip_site_cylinder

        # set pose in world frame???
        
        pose = np.eye(4)
        pose[0:3, 3] = ee_pos + np.array([0, 0, 0])
        pose[0:3, 3] = pose[0:3, 3] + ee_R @ SPAWN_OBJECT_INITIAL_OFFSET[OBJECT_TYPE].T #np.array([0, 0, 0.04]).T   # add offset from middle of site
        pose[0:3, :3] = ee_R
        # add initial rotation
        rotation = SPAWN_OBJECT_INITIAL_ROTATION[OBJECT_TYPE]
        R_matrix = rot_x(np.deg2rad(rotation[0])) @ rot_y(np.deg2rad(rotation[1])) @ rot_z(np.deg2rad(rotation[2]))
        # theta = np.deg2rad(90)
        # R_matrix = rot_x(theta)

        pose[:3, :3] = pose[:3, :3] @ R_matrix
        

        def spawn_object(env, body_id, body_name, pose):
            """
            'small_plate_1_place_pos', 'small_plate_1_place_quat', 
            'small_plate_1_place_to_robot0_eef_pos', 'small_plate_1_place_to_robot0_eef_quat'
            """
            # Assumes the object type is already existing in the mujoco environment
            # Unhide the object
            if pose.shape == (4,4):
                obj_pos = pose[0:3,3]
                obj_R = pose[0:3,:3]
                obj_R_scipy = R.from_matrix(obj_R)
                obj_quat = obj_R_scipy.as_quat()
                obj_quat = np.roll(obj_quat, 1)  # convert xyzw to wxyz
                print("obj_pos", obj_pos, " | obj_quat", obj_quat)
            else:
                obj_pos = pose[:3]
                obj_quat = pose[3:]

            # object has free joint - use it to set pose
            # print_robot_info.print_available_joints(env)
            joint_name = get_free_joint_name(env, body_name=body_name)
            print("free joint name", joint_name)
            assert joint_name is not None, 'joint name for spawned object cannot be None'
            # assert obj_pos.shape == (3,) and obj_quat.shape == (4,), f'obj_pos shape is {obj_pos.shape}, and obj_quat shape is {obj_quat.shape}'
            
            # Note, when setting like this, use scalar-first order
            env.sim.data.set_joint_qpos(joint_name, np.concatenate([np.array(obj_pos), np.array(obj_quat)]))
            env.sim.model.opt.gravity[:] = [0, 0, 0]
            env.sim.model.opt.density = 0
            env.sim.model.opt.viscosity = 0
            env.sim.forward()
        print("gravity", env.sim.model.opt.gravity)
        # body_name = "small_plate_1_place_main"
        body_name_root = SIM_NAME #env.OBJECT_PLACEMENT_NAMES[OBJECT_IDX]
        # body_name_root = f"{OBJECT_TYPE}_{OBJECT_IDX}"
        body_name_full = f"{body_name_root}_main"
        body_id = env.sim.model.body_name2id(body_name_full)
        spawn_object(env, body_id, body_name_root, pose)
        print("gravity", env.sim.model.opt.gravity)
        #<camera pos="1.014 -0.976 1.564" xyaxes="-0.567 -0.824 -0.000 0.492 -0.339 0.802"/>

        # rotate_object(env, obs, body_name_root) #"small_plate_1_place"

        # obs = simulate_by_time_with_interrupt(env, obs, 200, close_env=False) ######################### DELAY

        ### Grasp object ###--------------------------
        
        obs = close_gripper(env, obs, 0.097, num_steps=20)

        obs = make_scene_dynamic(env, obs, original_gravity, original_density, original_viscosity)

        # simulate_by_time_with_interrupt(env, obs, 200)
        # exit(0)

        ### Take RGB-D picture(s) of dishwasher rack ###--------------------------
        T_base_world = get_robot_base_pose(obs, 'robot0_base')
        print("T_base_world", T_base_world)

        Left_Camera_Key = 'robot0_agentview_left'
        Right_Camera_Key = 'robot0_agentview_right'

        temp_c = 0
        # Build point cloud/voxel grid of rack
        neutral_joint_angles = np.append(get_current_joint_angles(obs, print_info=False), [0, 0, 0, 0, 0])
        obs, _, _, info = env.step(neutral_joint_angles)
        h, w = 480, 480
        img_left = np.flipud(obs[f"{Left_Camera_Key}_image"])
        depth_left = np.flipud(obs[f"{Left_Camera_Key}_depth"]) # depth normalized to [0, 1]
        real_depth_left = get_real_depth_map(env.sim, depth_left) # real depth in metres

        img_right = np.flipud(obs[f"{Right_Camera_Key}_image"])
        depth_right = np.flipud(obs[f"{Right_Camera_Key}_depth"]) # depth normalized to [0, 1]
        real_depth_right = get_real_depth_map(env.sim, depth_right) # real depth in metres

        print("depth_left shape:", real_depth_left.shape)

        # Get camera matrices TODO: Change to get extrinsic matrix relative to robot base
        K_left = get_camera_intrinsic_matrix(env.sim, Left_Camera_Key, h, w)
        T_camL_world = get_camera_extrinsic_matrix(env.sim, Left_Camera_Key)  # T_cam_world
        K_right = get_camera_intrinsic_matrix(env.sim, Right_Camera_Key, h, w)
        T_camR_world = get_camera_extrinsic_matrix(env.sim, Right_Camera_Key)
        print("T_camL_world", T_camL_world)
        print("T_camR_world", T_camR_world)
        T_camL_base =  np.linalg.inv(T_base_world) @ T_camL_world
        T_camR_base = np.linalg.inv(T_base_world) @ T_camR_world

        # pos_left  = -E_left[:3, :3].T  @ E_left[:3, 3]
        # pos_right = -E_right[:3, :3].T @ E_right[:3, 3]
        pos_left = -T_camL_base[:3, :3].T @ T_camL_base[:3, 3]
        pos_right = -T_camR_base[:3, :3].T @ T_camR_base[:3, 3]

        print("Left camera w.r.t base position: ", pos_left)
        print("Right camera w.r.t base position:", pos_right)
        print("Distance between cameras:", np.linalg.norm(pos_left - pos_right))

        color_raw_L = o3d.geometry.Image(np.ascontiguousarray(img_left))
        depth_raw_L = o3d.geometry.Image(np.ascontiguousarray(real_depth_left))
        color_raw_R = o3d.geometry.Image(np.ascontiguousarray(img_right))
        depth_raw_R = o3d.geometry.Image(np.ascontiguousarray(real_depth_right))

        fx, fy = K_left[0,0], K_left[1,1]
        cx, cy = K_left[0,2], K_left[1,2]
        o3d_intrinsics = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)

        combined_pcd = combine_rgbd_to_pointcloud(
            color1=img_left, depth1=real_depth_left, color2=img_right, depth2=real_depth_right,
            # intrinsic=o3d_intrinsics, T_cam1_world=np.linalg.inv(E_left), T_cam2_world=np.linalg.inv(E_right)
            intrinsic=o3d_intrinsics, T_cam1_world=np.linalg.inv(T_camL_base), T_cam2_world=np.linalg.inv(T_camR_base),
            trunc=1.5
        )

        combined_pcd = combined_pcd.voxel_down_sample(voxel_size=0.002)       # downsample
        combined_pcd, _ = combined_pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
        # o3d.visualization.draw_geometries([combined_pcd])
        points = np.asarray(combined_pcd.points)
        colors = np.asarray(combined_pcd.colors)

        # crop into rack
        RACK_HEIGHT = {"top": 0.78, "mid": 0.57, "bot": 0.23}
        rack_height = RACK_HEIGHT[RACK]
        PAD = 0.01  # 1 cm
        z_min = rack_height-0.2
        z_max = rack_height+0.2
        x_min = -0.6
        x_max = 0.6
        y_min = -0.6
        y_max = 0.6
        print(f"""cropping rack with bounding box:\nz: {z_min} to {z_max}
        x: {x_min} to {x_max}
        y: {y_min} to {y_max}""")

        # boolean mask on point cloud
        # mask = (points[:, 2] >= z_min) & (points[:, 2] <= z_max)
        #     # & (points[:, 0] >= x_min) & (points[:, 0] <= x_max) \
        #     # & (points[:, 1] >= y_min) & (points[:, 1] <= y_max)
        # points = points[mask]
        # colors = colors[mask]
        
        full_pcd = np.hstack((points, colors))
        print("full_pcd shape", full_pcd.shape)
        # np.save('../../../Models/current_pcd.npy', full_pcd)

        coordinator.send_point_cloud(full_pcd, RACK, OBJECT_TYPE)

        # # maybe need voxel for contact grasp net
        # voxel_size = 0.01
        # voxel_grid = o3d.geometry.VoxelGrid.create_from_point_cloud(combined_pcd, voxel_size=voxel_size)
        # # o3d.visualization.draw_geometries([voxel_grid])


        ### Predict placement pose ###--------------------------

        print("Main: Waiting for worker to find a spot...")
        best_spot = coordinator.wait_for_response(timeout=20)    # dictionary
        print("best spot", best_spot)

        goal_pos_baseframe = best_spot['pos'] # T_object_base
        # goal_pos = np.linalg.inv(T_base_world) @ np.append(goal_pos_baseframe, 1)
        goal_pos = T_base_world @ np.append(goal_pos_baseframe, 1)
        goal_pos = goal_pos[:3] # remove homogeneous component
        goal_pos[2] += 0.02 # temp height adjustment
        # print("goal_pos inv", goal_pos)
        # print("goal_pos no inv", goal_pos_2)
        # convert to world frame for subseqeunt functions (Note that this works as long as subsequent functions are changed to use base frame)

        # best_spot gives x, y, z? coordinates in robot frame?

        # OUTPUT AFTER IS GOAL POSE OF END-EFFECTOR (SITE) AS A HOMOGENEOUS MATRIX

        # test_pos = [
        #     1.8217169046401978,
        #     -1.5758122205734253,
        #     0.633+0.1
        # ]

        ### Calculate trajectory from current state to placement state ###--------------------------
        joint_angles = get_current_joint_angles(obs, print_info=True)
        
        ## Two finger side is on y axis
        q_start = joint_angles
        eef_pos = env.sim.data.site_xpos[env.sim.model.site_name2id(robot_config["end_effector_sites"][0])]
        site_id = env.sim.model.site_name2id(robot_config["end_effector_sites"][0])
        xmat = env.sim.data.site_xmat[site_id].reshape(3, 3)
        ee_quat = robosuite.utils.transform_utils.mat2quat(xmat)  # returns xyzw
        ee_quat = np.roll(ee_quat, 1) # convert xyzw to wxyz
        #goal_quat = ee_quat

        # learned orientation: takes in current eye-in-hand image of grasped object,
        #  and a cropped picture of the rack, and outputs a desired orientation of the EE (as a quat)
        goal_quat = GOAL_QUAT[OBJECT_TYPE]  # relative rotation of 180 degrees around x axis
        # goal_quat = np.roll(goal_quat, 1) # convert xyzw to wxyz

        # site_id = env.sim.model.site_name2id(robot_config["end_effector_sites"][0])
        # xmat = env.sim.data.site_xmat[site_id].reshape(3, 3)
        # site_quat = robosuite.utils.transform_utils.mat2quat(xmat)
        # print("EEF site quat at home pose (wxyz):", site_quat)

        print("START INFO", ee_pos, ee_quat)
        print("GOAL INFO", goal_pos, goal_quat)
        goal_pose_posquat = np.concatenate((goal_pos, goal_quat))

        q_goal = solve_goal_q_with_ik(env, robot, robot_config, ik_solver, goal_pos, goal_pose_posquat)
        print("JOINT ANGLE START AND END\n", q_start, "\n", q_goal)
        # q_goal[-1] = q_start[-1]

        # obs = rotate_EE(env, obs, robot, robot_config, ik_solver, eef_pos, ee_quat)

        # obs = visualize_goal_position_test(env, q_goal)
        # obs = simulate_by_time_with_interrupt(env, obs, 20, close_env=False)
        # # print_robot_info.print_robot_geoms()
        
        # reset robot position if visualize_goal_position_test or solve_goal_q_with_ik is run
        q_start_copy = q_start.copy()
        env.sim.data.qpos[env.robots[0]._ref_joint_pos_indexes] = q_start_copy   # Reset joint positions
        env.sim.forward()

        inter_path = find_trajectory(q_start, q_goal, joint_limits, algorithm="RRTStar",
                        traj_length=35)

        SETTLE_STEPS = 20
        inter_path = np.array(list(inter_path) + [inter_path[-1]] * SETTLE_STEPS)

        # move robot arm
        for waypoint in inter_path:
            # robot_action = [q1, q2, q3, q4, q5, q6, q7, gripper]
            # For the gripper: -1 is closed, 1 is open (standard robosuite)
            action = np.append(list(waypoint), [0, 0, 0, 0, 0])
            obs, _, _, _ = env.step(action)
            #     env.render()
        

        ### Place object ###

        obs = open_gripper(env, obs, -1)

        ### Reset end effector (with reverse trajectory) ### --------------------------

        inter_path = inter_path[::-1, :] # reverse along axis 0 (time dimension)
        # move robot arm
        for waypoint in inter_path:
            # robot_action = [q1, q2, q3, q4, q5, q6, q7, gripper]
            # For the gripper: -1 is closed, 1 is open (standard robosuite)
            action = np.append(list(waypoint), [0.0, 0, 0, 0, 0])
            obs, _, _, _ = env.step(action)
            #     env.render()

        
        ### Continue simulation until manual stop ### --------------------------
        # obs = simulate_by_time_with_interrupt(env, obs, 200, close_env=False)

    obs = simulate_by_time_with_interrupt(env, obs, 200, close_env=True)

"""
Geoms for robot:
 - mobilebase0_g0_col (ID: 4)
 - mobilebase0_fixed_support (ID: 5)
 - mobilebase0_g1_col (ID: 6)
 - mobilebase0_support (ID: 7)
 - robot0_g0_vis (ID: 8)
 - robot0_g1_vis (ID: 9)
 - robot0_g2_vis (ID: 10)
 - robot0_g3_vis (ID: 11)
 - robot0_g4_vis (ID: 12)
 - robot0_g5_vis (ID: 13)
 - robot0_g6_vis (ID: 14)
 - robot0_g7_vis (ID: 15)
 - robot0_g8_vis (ID: 16)
 - robot0_g9_vis (ID: 17)
 - robot0_g10_vis (ID: 18)
 - robot0_g11_vis (ID: 19)
 - robot0_link0_collision (ID: 20)
 - robot0_g12_vis (ID: 21)
 - robot0_link1_collision (ID: 22)
 - robot0_g13_vis (ID: 23)
 - robot0_link2_collision (ID: 24)
 - robot0_g14_vis (ID: 25)
 - robot0_g15_vis (ID: 26)
 - robot0_g16_vis (ID: 27)
 - robot0_g17_vis (ID: 28)
 - robot0_link3_collision (ID: 29)
 - robot0_g18_vis (ID: 30)
 - robot0_g19_vis (ID: 31)
 - robot0_g20_vis (ID: 32)
 - robot0_g21_vis (ID: 33)
 - robot0_link4_collision (ID: 34)
 - robot0_g22_vis (ID: 35)
 - robot0_g23_vis (ID: 36)
 - robot0_g24_vis (ID: 37)
 - robot0_link5_collision (ID: 38)
 - robot0_g25_vis (ID: 39)
 - robot0_g26_vis (ID: 40)
 - robot0_g27_vis (ID: 41)
 - robot0_g28_vis (ID: 42)
 - robot0_g29_vis (ID: 43)
 - robot0_g30_vis (ID: 44)
 - robot0_g31_vis (ID: 45)
 - robot0_g32_vis (ID: 46)
 - robot0_g33_vis (ID: 47)
 - robot0_g34_vis (ID: 48)
 - robot0_g35_vis (ID: 49)
 - robot0_g36_vis (ID: 50)
 - robot0_g37_vis (ID: 51)
 - robot0_g38_vis (ID: 52)
 - robot0_g39_vis (ID: 53)
 - robot0_g40_vis (ID: 54)
 - robot0_g41_vis (ID: 55)
 - robot0_link6_collision (ID: 56)
 - robot0_g42_vis (ID: 57)
 - robot0_g43_vis (ID: 58)
 - robot0_g44_vis (ID: 59)
 - robot0_g45_vis (ID: 60)
 - robot0_g46_vis (ID: 61)
 - robot0_g47_vis (ID: 62)
 - robot0_g48_vis (ID: 63)
 - robot0_g49_vis (ID: 64)
 - robot0_link7_collision (ID: 65)
 - mobilebase0_g2_col (ID: 87)
 - mobilebase0_camera_support (ID: 88)
 - mobilebase0_g0_vis (ID: 89)
 - mobilebase0_g1_vis (ID: 90)
 - mobilebase0_g2_vis (ID: 91)
 - mobilebase0_g3_vis (ID: 92)
 - mobilebase0_g4_vis (ID: 93)
 - mobilebase0_g5_vis (ID: 94)
 - mobilebase0_g6_vis (ID: 95)
 - mobilebase0_g7_vis (ID: 96)
 - mobilebase0_pedestal_feet_col (ID: 97)
 """