import argparse
import json
import time
from copy import deepcopy
from collections import OrderedDict

import numpy as np
import robosuite
from robocasa.utils import camera_utils
from robosuite.robots import ROBOT_CLASS_MAPPING
from robosuite.utils.camera_utils import (
    get_real_depth_map,
    get_camera_intrinsic_matrix,
    get_camera_extrinsic_matrix,
    transform_from_pixels_to_world,
)
import open3d as o3d
from robosuite.controllers import load_composite_controller_config
from robosuite.utils.robot_composition_utils import create_composite_robot
from robosuite.wrappers import VisualizationWrapper
from termcolor import colored

from robocasa.models.scenes.scene_registry import LayoutType, StyleType
from robocasa.scripts.collect_demos import collect_human_trajectory
import cv2
import msvcrt # for windows manually stopping simulation
import sys
import csv
import os
import pandas as pd
from scipy.spatial.transform import Rotation as R

import matplotlib.pyplot as plt

from logging_config import setup_logging

logger = setup_logging()

logger.info("Hello from demo_Dishwasher.py")

CAMERA_TOP_RACK_KEY = "dishwasher_top_rack_view"
CAMERA_MID_RACK_KEY = "dishwasher_mid_rack_view"
CAMERA_BOT_RACK_KEY = "dishwasher_bot_rack_view"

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

def simulate_until_settle_by_step(env, object_group, body_names, step_limit=100, max_fr=60):
    step_count = 0
    avg_fr_time = 0
    start_t = time.time()
    while True:
        start = time.time()
        obs, _, _, _ = env.step(zero_action)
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
            break

def simulate_until_settle(env, object_group, body_names, step_limit=100, max_fr=60):
    step_count = 0
    settle_count = 0
    avg_fr_time = 0
    start_t = time.time()
    while True:
        start = time.time()
        obs, _, _, _ = env.step(zero_action)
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
                break
        # time.sleep(0.5)

def simulate_by_time(env, step_limit=100, max_fr=60):
    step_count = 0
    while True:
        start = time.time()
        obs, _, _, _ = env.step(zero_action)
        # if render:
        #     env.render()
        if max_fr is not None:    # simulate at 60 fps
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            if diff > 0:
                time.sleep(diff)
        step_count += 1
        if step_count > step_limit:
            break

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

def rgbd_to_pointcloud(color_np, depth_np, intrinsic, extrinsic=np.eye(4)):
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
        # depth_trunc=3.0,         # max depth in meters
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
):
    pcd1 = rgbd_to_pointcloud(color1, depth1, intrinsic, extrinsic=T_cam1_world)
    pcd2 = rgbd_to_pointcloud(color2, depth2, intrinsic, extrinsic=T_cam2_world)

    # Merge both point clouds
    combined = pcd1 + pcd2
    return combined


if __name__ == "__main__":
    # source C:/Users/samso/miniconda3/Scripts/activate robocasa
    # Arguments
    parser = argparse.ArgumentParser()
    # parser.add_argument("--task", type=str, default="PnPCounterToCab", help="task")
    parser.add_argument("--layout", type=int, help="kitchen layout (choose number 0-9)")
    parser.add_argument("--style", type=int, help="kitchen style (choose number 0-11)")
    # parser.add_argument("--robot", type=str, help="robot", default="PandaOmron")
    args = parser.parse_args()

    args.robot='PandaOmron'
    args.grippers='JacoThreeFingerGripper' 
    args.base='OmronMobileBaseCustom'
    args.base_types = 'OmronMobileBaseCustom'
    name = f"Custom{args.robot}"

    if args.robot not in ROBOT_CLASS_MAPPING:
        raise ValueError(f"Robot {args.robot} not found in ROBOT_CLASS_MAPPING \n" f"{ROBOT_CLASS_MAPPING.keys()}")

    print("robot name:", name)
    create_composite_robot(name, base=args.base, robot=args.robot, grippers=args.grippers)

    args.task = "PnPDishwasher"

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

    # Create argument configuration
    config = {
        "env_name": args.task,
        "robots": args.robot,
        "controller_configs": load_composite_controller_config(controller="BASIC", robot=name),
        "layout_ids": 1,
        "style_ids": 0,
        "translucent_robot": False,
    }

    args.renderer = "mjviewer"

    ###########
    for k in range(1):
        print("iteration", k)

        print(colored("Initializing environment...", "yellow"))
        total_elapsed_t = time.time()

        env = robosuite.make(
            **config,
            gripper_types='JacoThreeFingerGripper',
            base_types=args.base_types,
            has_renderer=True, # True for onscreen-rendering, false for getting camera observations
            has_offscreen_renderer=True, # Needs to be True for image obs
            render_camera=None,
            ignore_done=True,
            use_camera_obs=True,
            # camera_names=["dishwasher_view", "dishwasher_top_rack_view",
            #             "dishwasher_mid_rack_view", "dishwasher_bot_rack_view",
            #             "robot0_agentview_center"],
            camera_names=['robot0_robotview', 'robot0_agentview_center', 
                        'robot0_agentview_left', 'robot0_agentview_right', 'robot0_frontview', 
                        'robot0_eye_in_hand', 'mobilebase0_base_camera'],
            camera_heights=480,
            camera_widths=480,
            camera_depths=True,
            control_freq=20, #20
            renderer=args.renderer,
        )   # ROBOT INITIAL POSITION IS SET IN kitchen_dishwasher.py
        print("Camera names:", env.camera_names)
        ## Available "camera" names = ('robot0_robotview', 'robot0_agentview_center', 
        # 'robot0_agentview_left', 'robot0_agentview_right', 'robot0_frontview', 
        # 'robot0_eye_in_hand', 'mobilebase0_base_camera', 'dishwasher_view', 
        # 'dishwasher_bot_rack_view', 'dishwasher_mid_rack_view', 'dishwasher_top_rack_view')

        # optional placement_initializer argument to specify custom ObjectPositionSampler
    #   [205] dishwasher_island_group_main
    #   [206] dishwasher_island_group_body
    #   [207] dishwasher_island_group_bot_rack
    #   [208] dishwasher_island_group_mid_rack
    #   [209] dishwasher_island_group_top_rack

        original_gravity = env.sim.model.opt.gravity.copy()
        original_density = env.sim.model.opt.density
        original_viscosity = env.sim.model.opt.viscosity
        # print("original_density", original_density)
        # print("original_viscosity", original_viscosity)

        # print("camera configs keys", env._cam_configs.keys())

        # Grab reference to controller config and convert it to json-encoded string
        env_info = json.dumps(config)

        # # initialize device
        # from robosuite.devices import Keyboard
        # device = Keyboard(env=env, pos_sensitivity=4.0, rot_sensitivity=4.0)

        layout = 1
        style = 0

        env.layout_and_style_ids = [[layout, style]]
        print(
            colored(
                f"Showing configuration:\n    Layout: {layouts[layout]}\n    Style: {styles[style]}",
                "green",
            )
        )
        print()
        print(
            colored(
                "Spawning environment...",
                "yellow",
            )
        )
        
        render = (args.renderer != "mjviewer")
        max_fr = 60

        env.dataset_root_path = '../../datasets/dishwasher/'
        env.dataset_csv_path = f'{env.dataset_root_path}overview.csv'

        # Load the data into a DataFrame
        env.df = pd.read_csv(env.dataset_csv_path)
        
        # print("csv dataset", env.df.head())
        latest_sample_id = int(env.df['sample_id'].max())
        env.curr_sample_id = latest_sample_id + 1

        env.dataset_folder = f"sample_{env.curr_sample_id}/"
        env.dataset_folder_full = f'{env.dataset_root_path}{env.dataset_folder}'
        env.json_path_full = f'{env.dataset_root_path}{env.dataset_folder}sample_{env.curr_sample_id}.json'
        # print("env.json_path", env.json_path_full)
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

        ep_meta = env.get_ep_meta()
        lang = ep_meta.get("lang", None)
        print(colored(f"Instruction: {lang}", "green"))
        
        env.dishwasher.bottom_rack_setup = True

        if render:
            # ID = 2 always corresponds to agentview
            env.render()

        zero_action = np.zeros(env.action_dim)
        for _ in range(1):
            # do a dummy step thru base env to initalize things, but don't record the step
            env.step(zero_action)
        
        robot_model = env.robots[0].robot_model
        print("robot_model", robot_model)
        print("robot", env.robots[0])
        print("EE POSE", env.robots[0].recent_ee_pose)

        # # Set active robot
        #     active_robot = env.robots[device.active_robot]
        #     active_arm = device.active_arm
        
        # print("Available bodies:")
        # for i, body_name in enumerate(env.sim.model.body_names):
        #     print(f"  [{i}] {body_name}")

        # env.dishwasher.get_bot_rack_pose(env)
        print("Opening bottom rack")
        env.dishwasher.open_bot_rack(env=env, frac=1.0)
        
        # print("Placing bottom rack objects-----------------")
        # env.sim.model.opt.gravity[:] = [0, 0, 0]
        # env.sim.model.opt.density = 0
        # env.sim.model.opt.viscosity = 0
        # env.sim.forward()

        # print("Setting gravity to 0")
        # BOT_RACK_OBJECT_GROUPS = ["medium_plate"]
        # set_object_downward_velocity(env, downward_velocity=-0.3, objects=BOT_RACK_OBJECT_GROUPS)
        # set_object_downward_velocity(env, downward_velocity=0, objects=["small_plate", "cup", "mug", "spoon", "fork"])
        # # hide_object(env, 3, objects=["small_plate", "cup", "mug", "spoon", "fork"])
        # print("Let bottom rack objects settle")
        # top_rack_body_names = get_body_name_from_object_group(env, BOT_RACK_OBJECT_GROUPS)
        # simulate_until_settle(env, BOT_RACK_OBJECT_GROUPS, top_rack_body_names, 10)


        # print("Placing middle rack objects-----------------")
        # print("Opening middle rack")
        # MID_RACK_OBJECT_GROUPS = ["glass_cup", "small_cup", "mug"]
        # env.dishwasher.open_mid_rack(env=env, frac=1.0)
        # # hide_object(env, -3, objects=["small_plate", "cup", "mug", "spoon", "fork"])
        # set_object_downward_velocity(env, downward_velocity=-0.3, objects=MID_RACK_OBJECT_GROUPS)
        # print("Let middle rack objects settle")
        # mid_rack_body_names = get_body_name_from_object_group(env, MID_RACK_OBJECT_GROUPS)
        # print("mid_rack_body_names", mid_rack_body_names)
        # simulate_until_settle(env, MID_RACK_OBJECT_GROUPS, mid_rack_body_names, 15)
        
        # MID_RACK_OBJECT_GROUPS = ["small_plate"]
        # set_object_downward_velocity(env, downward_velocity=-0.6, objects=MID_RACK_OBJECT_GROUPS)
        # mid_rack_body_names = get_body_name_from_object_group(env, MID_RACK_OBJECT_GROUPS)
        # print("mid_rack_body_names (glass_cup)", mid_rack_body_names)
        # simulate_until_settle_by_step(env, MID_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=4)
        # set_object_downward_velocity(env, downward_velocity=-0.3, objects=MID_RACK_OBJECT_GROUPS)
        # simulate_until_settle(env, MID_RACK_OBJECT_GROUPS, mid_rack_body_names, 13)
        # simulate_by_time(env, step_limit=8)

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
        # simulate_until_settle_by_step(env, TOP_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=5)
        # set_object_downward_velocity(env, downward_velocity=-0.4, objects=TOP_RACK_OBJECT_GROUPS)
        # simulate_until_settle(env, TOP_RACK_OBJECT_GROUPS, top_rack_body_names, step_limit=6)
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
            obs, _, _, _ = env.step(zero_action)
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

        # # Take pictures of mid rack
        # print("Taking pictures of middle rack")
        # env.dishwasher.move_top_rack_force(env, duration=0.7, force_magnitude=6.0, max_fr=60)
        # env.dishwasher.move_mid_rack_force(env, duration=0.7, force_magnitude=-6.0, max_fr=60)
        # env.dishwasher.move_mid_rack_force(env, duration=0.3, force_magnitude=2.5, max_fr=60)
        # simulate_by_time(env, step_limit=10)
        # save_object_poses(env, MID_RACK_OBJECT_GROUPS, 'mid')

        # # Take pictures of bot rack
        # print("Taking pictures of bottom rack")
        # env.dishwasher.move_mid_rack_force(env, duration=0.7, force_magnitude=6.0, max_fr=60)
        # env.dishwasher.move_bot_rack_force(env, duration=0.7, force_magnitude=-6.0, max_fr=60)
        # env.dishwasher.move_bot_rack_force(env, duration=0.3, force_magnitude=2.5, max_fr=60)
        # simulate_by_time(env, step_limit=10)
        # save_object_poses(env, BOT_RACK_OBJECT_GROUPS, 'bot')

        # save dataframe
        # env.df.to_csv(env.dataset_csv_path, index=False)

        # save json dataset
        # print(env.json_data)
        # with open(env.json_path_full, 'w', encoding='utf-8') as f:
        #     json.dump(env.json_data, f, indent=4)
        
        logger.info(f'iteration {k} total elapsed time {(time.time() - total_elapsed_t):.2f}')

        # continue running simulation
        print("Continuing simulation, Press (Ctrl+C) to stop early")
        sim_start_t = time.time()
        action = np.zeros(env.action_dim)
        # action[0] = 0.2 # idx 0 is robot arm forward (+ve is forward, -ve is backward)
        # action[1] = 0.2 # idx 1 is robot arm sideways (+ve is left, -ve is right)
        # action[6] = 1   # idx 6 is gripper (+ve is close, -ve is open)

        # action[7] = -1  # idx 7 is base forward/backward (+ve is forward, -ve is backward)
        # action[8] = 1  # idx 8 is base sideways (+ve is left, -ve is right)
        # action[9] = 0.6     # idx 9 is base turn (+ve is CCW, -ve is CW)
        # action[10] = 0.3    # idx 10 is vertical column (+ve is up, -ve is down) | 0.4 is pretty fast

        # action = np.array([0,0,0,
        #                    0,   # torso lift/vertical column
        #                    0, 0, 0.1,   # translation delta (x, y, z)
        #            0, 0, 0,     # rotation delta (roll, pitch, yaw)
        #            -1])         # gripper: -1 = open, +1 = close
        
        # for robot in env.robots:
        #     print("Robot:", robot.name)
        #     print("  action_dim:", robot.action_dim)
            
        #     # Safely inspect the composite controller
        #     cc = robot.composite_controller
        #     print("  CompositeController type:", type(cc).__name__)
            
        #     # Check action limits shape (tells you total dim)
        #     print("  action_limits shape:", cc.action_limits[0].shape)
            
        #     # Iterate part controllers safely
        #     if hasattr(cc, 'part_controllers'):
        #         for part_name, controller in cc.part_controllers.items():
        #             dim = getattr(controller, 'control_dim', 
        #                 getattr(controller, 'action_dim',
        #                 getattr(controller, 'output_max', None)))
        #             print(f"  [{part_name}] type: {type(controller).__name__}, control_dim: {dim}")
        """
        Robot: PandaOmron
        action_dim: 11
        CompositeController type: CompositeController
        action_limits shape: (11,)
        [right] type: OperationalSpaceController, control_dim: 6
        [right_gripper] type: SimpleGripController, control_dim: 3
        [base] type: MobileBaseJointVelocityController, control_dim: 3
        [torso] type: JointPositionController, control_dim: 1
        """

        Left_Camera_Key = 'robot0_agentview_left'
        Right_Camera_Key = 'robot0_agentview_right'

        temp_c = 0
        try:
            while True:
                start = time.time()
                # Run environment step
                obs, _, _, info = env.step(action)
                if temp_c == 1:
                    h, w = 480, 480
                    img_left = np.flipud(obs[f"{Left_Camera_Key}_image"])
                    depth_left = np.flipud(obs[f"{Left_Camera_Key}_depth"]) # depth normalized to [0, 1]
                    real_depth_left = get_real_depth_map(env.sim, depth_left) # real depth in metres
                    # real_depth = real_depth[..., np.newaxis]  # (H, W, 1)

                    img_right = np.flipud(obs[f"{Right_Camera_Key}_image"])
                    depth_right = np.flipud(obs[f"{Right_Camera_Key}_depth"]) # depth normalized to [0, 1]
                    real_depth_right = get_real_depth_map(env.sim, depth_right) # real depth in metres

                    print("depth_left dtype:", real_depth_left.dtype)
                    print("depth_left min/max:", real_depth_left.min(), real_depth_left.max())
                    print("depth_left shape:", real_depth_left.shape)

                    print("depth_right dtype:", real_depth_right.dtype)
                    print("depth_right min/max:", real_depth_right.min(), real_depth_right.max())

                    # 2. Generate a grid of all pixel coordinates
                    xs = np.arange(w)
                    ys = np.arange(h)
                    grid_x, grid_y = np.meshgrid(xs, ys)          # both (H, W)
                    pixels = np.stack([grid_y, grid_x], axis=-1)   # (H, W, 2) as [row, col]

                    # Get camera matrices
                    K_left = get_camera_intrinsic_matrix(env.sim, Left_Camera_Key, h, w)
                    E_left = get_camera_extrinsic_matrix(env.sim, Left_Camera_Key)
                    K_right = get_camera_intrinsic_matrix(env.sim, Right_Camera_Key, h, w)
                    E_right = get_camera_extrinsic_matrix(env.sim, Right_Camera_Key)

                    print("E left", E_left)
                    print("E E_right", E_right)
                    pos_left  = -E_left[:3, :3].T  @ E_left[:3, 3]
                    pos_right = -E_right[:3, :3].T @ E_right[:3, 3]

                    print("Left camera world position: ", pos_left)
                    print("Right camera world position:", pos_right)
                    print("Distance between cameras:", np.linalg.norm(pos_left - pos_right))

                    # print("real depth shape", (real_depth[np.newaxis])[:-3].shape)
                    # print("pixels shape", (pixels[np.newaxis])[:-1].shape)

                    color_raw_L = o3d.geometry.Image(np.ascontiguousarray(img_left))
                    depth_raw_L = o3d.geometry.Image(np.ascontiguousarray(real_depth_left))
                    color_raw_R = o3d.geometry.Image(np.ascontiguousarray(img_right))
                    depth_raw_R = o3d.geometry.Image(np.ascontiguousarray(real_depth_right))

                    fx, fy = K_left[0,0], K_left[1,1]
                    cx, cy = K_left[0,2], K_left[1,2]
                    o3d_intrinsics = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)

                    combined_pcd = combine_rgbd_to_pointcloud(
                        color1=img_left, depth1=real_depth_left, color2=img_right, depth2=real_depth_right,
                        intrinsic=o3d_intrinsics, T_cam1_world=np.linalg.inv(E_left), T_cam2_world=np.linalg.inv(E_right)
                    )

                    combined_pcd = combined_pcd.voxel_down_sample(voxel_size=0.01)       # downsample
                    combined_pcd, _ = combined_pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)
                    o3d.visualization.draw_geometries([combined_pcd])

                    # color_raw = o3d.geometry.Image(np.ascontiguousarray(img))
                    # depth_raw = o3d.geometry.Image(np.ascontiguousarray(real_depth))
                    # rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(
                    #     color_raw, depth_raw, convert_rgb_to_intensity=False)
                    # print(rgbd_image)
                    # # plt.subplot(1, 2, 1)
                    # # plt.title('Redwood grayscale image')
                    # # plt.imshow(rgbd_image.color)
                    # # plt.subplot(1, 2, 2)
                    # # plt.title('Redwood depth image')
                    # # plt.imshow(rgbd_image.depth)
                    # # plt.show()
                    # fx, fy = K[0,0], K[1,1]
                    # cx, cy = K[0,2], K[1,2]
                    # o3d_intrinsics = o3d.camera.PinholeCameraIntrinsic(w, h, fx, fy, cx, cy)

                    # pcd = o3d.geometry.PointCloud.create_from_rgbd_image(
                    #     rgbd_image,
                    #     o3d_intrinsics)
                    # # Flip it, otherwise the pointcloud will be upside down
                    # pcd.transform([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])
                    # o3d.visualization.draw_geometries([pcd])

                    # # Unproject to world-frame point cloud
                    # points_world = transform_from_pixels_to_world(pixels[np.newaxis], real_depth[np.newaxis], E)  # (H*W, 3)
                    # print("POINTS WORLD", points_world.shape)
                temp_c += 1

                # ee_pos = obs["robot0_eef_pos"]
                # print("ee_pos", ee_pos)
                if render:
                    env.render()

                if max_fr is not None:
                    elapsed = time.time() - start
                    diff = 1 / max_fr - elapsed
                    if diff > 0:
                        time.sleep(diff)

                if time.time() - sim_start_t > 200:
                    break
        except KeyboardInterrupt:
            print("Interrupted (Ctrl+C)")
        finally:
            # cleanup for end
            print("Closing environment")
            
            env.close()
            
        # env.close()
