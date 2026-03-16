import argparse
import json
import time
from copy import deepcopy
from collections import OrderedDict

import numpy as np
from robocasa.utils import camera_utils
import robosuite
from robosuite.controllers import load_composite_controller_config
from robosuite.wrappers import VisualizationWrapper
from termcolor import colored

from robocasa.models.scenes.scene_registry import LayoutType, StyleType
from robocasa.scripts.collect_demos import collect_human_trajectory
import cv2
import msvcrt # for windows manually stopping simulation
import sys


from logging_config import setup_logging

logger = setup_logging()

logger.info("Hello from demo_Dishwasher.py")

def choose_option(
    options, option_name, show_keys=False, default=None, default_message=None
):
    """
    Prints out environment options, and returns the selected env_name choice

    Returns:
        str: Chosen environment name
    """
    # get the list of all tasks

    if default is None:
        default = options[0]

    if default_message is None:
        default_message = default

    # Select environment to run
    print("{}s:".format(option_name.capitalize()))

    for i, (k, v) in enumerate(options.items()):
        if show_keys:
            print("[{}] {}: {}".format(i, k, v))
        else:
            print("[{}] {}".format(i, v))
    print()
    try:
        s = input(
            "Choose an option 0 to {}, or any other key for default ({}): ".format(
                len(options) - 1,
                default_message,
            )
        )
        # parse input into a number within range
        k = min(max(int(s), 0), len(options) - 1)
        choice = list(options.keys())[k]
    except:
        if default is None:
            choice = options[0]
        else:
            choice = default
        print("Use {} by default.\n".format(choice))

    # Return the chosen environment name
    return choice


def set_object_downward_velocity(env, downward_velocity, objects=['plate']):
    # downward_velocity = -0.4
    for name, obj in env.objects.items():
        try:
            if any(obj_ty in name for obj_ty in objects):
                print(f"setting {name} with downward velocity {downward_velocity}")
                print("object root body", obj.root_body)
                body_id = env.sim.model.body_name2id(obj.root_body)
                
                # For rigid bodies, find the DOF index from body_id
                # body_jntadr points to the start index of joints for this body
                # body_dofadr points to the start index of DOFs for this body
                dof_start = env.sim.model.body_dofadr[body_id]
                dof_count = env.sim.model.body_dofnum[body_id]
                
                print(f"body_id: {body_id}, dof_start: {dof_start}, dof_count: {dof_count}")
                print(f"qvel shape: {env.sim.data.qvel.shape}")
                
                if dof_count > 0 and dof_start + 2 < len(env.sim.data.qvel):
                    # Set z-velocity (index 2 in the DOF)
                    env.sim.data.qvel[dof_start: dof_start + 3] = [0, 0, downward_velocity]
                    print(f"Successfully set velocity for {name}")
                else:
                    print(f"DOF range out of qvel bounds")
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

                # print(f"{name} position: {pos}")
                # print(f"{name} orientation (quat): {quat}")

                z_heights.append(pos[2])

                # # For rigid bodies, find the DOF index from body_id
                # # body_jntadr points to the start index of joints for this body
                # # body_dofadr points to the start index of DOFs for this body
                # dof_start = env.sim.model.body_dofadr[body_id]
                # dof_count = env.sim.model.body_dofnum[body_id]
                
                # # print(f"body_id: {body_id}, dof_start: {dof_start}, dof_count: {dof_count}")
                # print(f"qvel shape: {env.sim.data.qvel.shape}")
                # print(f"qpos shape: {env.sim.data.qpos.shape}")
                
                # if dof_count > 0 and dof_start + 2 < len(env.sim.data.qpos):
                #     # Set z-velocity (index 2 in the DOF)
                #     position = env.sim.data.qpos[dof_start: dof_start + 3]
                #     print(f"position: {position}")
                # else:
                #     print(f"DOF range out of qvel bounds")
        except Exception as e:
            print("Exception has occurred:", e)
            import traceback
            traceback.print_exc()
        
    return z_heights

def object_group_has_settled(env, body_names, lin_thresh=2e-2, ang_thresh=5e-2, steps=10):
    lin_v = 0
    ang_v = 0
    for name in body_names:
        # print(env.sim.data.get_body_xvelp("fork_0_main"))
        lin_v = max(np.linalg.norm(env.sim.data.get_body_xvelp(name)), lin_v)
        ang_v = max(np.linalg.norm(env.sim.data.get_body_xvelr(name)), ang_v)
    
    print("lin_v", lin_v, "ang_v", ang_v)

    return (lin_v < lin_thresh and ang_v < ang_thresh)

# def object_settled(env, fr, history, objects=["plate"]):
#     # fr = frame rate
#     # history is 

def randomize_camera_pos():
    pass

def randomize_camera_pos_with_sideview(env, camera_name = "dishwasher_bot_rack_view"):
    from scipy.spatial.transform import Rotation

    cam_id = env.sim.model.camera_name2id(camera_name)

    # for (cam_name, cam_cfg) in env._cam_configs.items():
    #     print("cam_name", cam_name)
    #     print("range_x", cam_cfg.get("range_x", None))
    #     print("range_y", cam_cfg.get("range_y", None))
    #     print("range_z", cam_cfg.get("range_z", None))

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
    
    new_y = np.random.uniform(*range_y)

    # if abs(new_y) >= threshold:
    #     # sample side camera positions higher
    #     new_x = np.random.uniform(*range_x_side)
    #     if new_y < 0:
    #         new_y = np.random.uniform(range_y_side[0], -threshold)
    #     else:
    #         new_y = np.random.uniform(threshold, range_y_side[1])
    #     new_z = np.random.uniform(*range_z_side)
    # else:
    #     new_x = np.random.uniform(*range_x)
    #     new_y = np.random.uniform(*range_y)
    #     new_z = np.random.uniform(*range_z)

    test_x = np.linspace(*range_x, num=4)
    test_y = np.linspace(*range_y, num=10)
    test_z = np.linspace(*range_z, num=4)

    for y in test_y:
        y = 0
        if y < -threshold or y > threshold:
            x = -0.1
            z = 0.75
        else:
            x = -0.35
            # y = y
            z = 0.70
        env.sim.model.cam_pos[cam_id] = [x, y, z]
        target_body_id = env.sim.model.cam_targetbodyid[cam_id]


        # noisy_lookat_camera(env, cam_id, body_id=target_body_id,
        #                      yaw_noise=0.3, pitch_noise=0.3)


        # add_camera_noise(env, cam_id, camera_name, 
        #                  enable_pos_noise=False, enable_rot_noise=True, rot_scale=6)

        # env.sim.forward()
        logger.info(f"new quat: {env.sim.model.cam_quat[cam_id]}")
        obs, _, _, _ = env.step(np.zeros(env.action_dim))
        print(f"camera set to {x} {y} {z}")
        img = obs["dishwasher_bot_rack_view_image"][::-1, ::-1, :]
        cv2.imshow(f"dishwasher view", img)
        key = cv2.waitKey(0) & 0xFF
        depth_img = obs["dishwasher_bot_rack_view_depth"]
        print("depth image min and max", np.min(depth_img), np.max(depth_img))
        # cv2.imshow(f"dishwasher view depth", depth_img)
        depth_vis = cv2.normalize(depth_img, None, 0, 255, cv2.NORM_MINMAX)
        depth_vis = depth_vis.astype(np.uint8)
        cv2.imshow("depth_vis.png", depth_vis)
        key = cv2.waitKey(0) & 0xFF
        
        # restore tracking
        env.sim.model.cam_mode[cam_id] = 2
        env.sim.model.cam_targetbodyid[cam_id] = target_body_id
        env.sim.forward()
        # input("Press enter to get new camera position")
    # env.sim.model.cam_pos[cam_id] = [new_x, new_y, new_z]
    # env.sim.forward()

    # Move camera
    # env.sim.model.cam_pos[cam_id] = [0.01, 0.0, 0.0]
    # OR rotate camera
    # env.sim.model.cam_quat[cam_id] = new_quat

def add_camera_noise(env, cam_id, camera_name, enable_pos_noise=True, pos_scale=0.05, 
                     enable_rot_noise=True, rot_scale=3):
                     
    from scipy.spatial.transform import Rotation
    if enable_pos_noise:
        pos_noise = env.rng.normal(loc=0, scale=pos_scale, size=(1, 3))[0]

        old_pos = env.sim.model.cam_pos[cam_id] # env._cam_configs[camera]["pos"]
        new_pos = [pos + n for pos, n in zip(old_pos, pos_noise)]
        env.sim.model.cam_pos[cam_id] = list(new_pos)
        # env._cam_configs[camera]["pos"] = list(new_pos)

    if enable_rot_noise:
        # Read current real orientation
        R = env.sim.data.cam_xmat[cam_id].reshape(3, 3)
        logger.info(f'real orientation matrix {R}')
        old_euler = Rotation.from_quat(env.sim.model.cam_quat[cam_id]).as_euler(
            "xyz", degrees=True
        )
        logger.info(f'old euler {old_euler}')

        # Disable tracking
        env.sim.model.cam_mode[cam_id] = 0
        # env.sim.model.cam_targetbodyid[cam_id] = -1
        euler_noise = env.rng.normal(loc=0, scale=rot_scale, size=(1, 3))[0]
        logger.info(f"euler noise: {euler_noise}")

        
        # Apply rotation noise
        R_noise = Rotation.from_euler(
            'xyz', euler_noise, degrees=True
        ).as_matrix()

        R_new = R_noise @ R

        # Write back as quaternion
        env.sim.model.cam_quat[cam_id] = Rotation.from_matrix(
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

if __name__ == "__main__":
    # Arguments
    parser = argparse.ArgumentParser()
    # parser.add_argument("--task", type=str, default="PnPCounterToCab", help="task")
    parser.add_argument("--layout", type=int, help="kitchen layout (choose number 0-9)")
    parser.add_argument("--style", type=int, help="kitchen style (choose number 0-11)")
    parser.add_argument("--robot", type=str, help="robot", default="PandaOmron")
    args = parser.parse_args()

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
        "controller_configs": load_composite_controller_config(robot=args.robot),
        "layout_ids": 1,
        "style_ids": 0,
        "translucent_robot": False,
    }

    args.renderer = "mjviewer"

    print(colored("Initializing environment...", "yellow"))

    env = robosuite.make(
        **config,
        has_renderer=True, # True for onscreen-rendering, false for getting camera observations
        has_offscreen_renderer=True, # Needs to be True for image obs
        render_camera=None,
        ignore_done=True,
        use_camera_obs=True,
        camera_names=["dishwasher_view", "dishwasher_top_rack_view",
                      "dishwasher_mid_rack_view", "dishwasher_bot_rack_view",
                      "robot0_frontview"],
        camera_heights=300,
        camera_widths=300,
        camera_depths=True,
        control_freq=20, #20
        renderer=args.renderer,
        # load_model_on_init=True, # If false, initialize components on first reset() call
    )   # optional placement_initializer argument to specify custom ObjectPositionSampler
#   [205] dishwasher_island_group_main
#   [206] dishwasher_island_group_body
#   [207] dishwasher_island_group_bot_rack
#   [208] dishwasher_island_group_mid_rack
#   [209] dishwasher_island_group_top_rack

    original_gravity = env.sim.model.opt.gravity.copy()

    print("camera configs keys", env._cam_configs.keys())

    # Grab reference to controller config and convert it to json-encoded string
    env_info = json.dumps(config)

    # initialize device
    from robosuite.devices import Keyboard

    device = Keyboard(env=env, pos_sensitivity=4.0, rot_sensitivity=4.0)

    # collect demonstrations
    # while True:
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
            "Spawning environment...\n(Press Q any time to view new configuration)",
            "yellow",
        )
    )

    # ep_directory, discard_traj = collect_human_trajectory(
    #     env,
    #     device,
    #     "right",
    #     "single-arm-opposed",
    #     mirror_actions=True,
    #     render=(args.renderer != "mjviewer"),
    #     max_fr=60,
    #     print_info=True,
    # )
    
    render = (args.renderer != "mjviewer")
    print("RENDER:", render, args.renderer)
    max_fr = 60

    env.json_path = 'out.json'
    print("env.json_path", env.json_path)
    env.json_data = {}

    # print("Opening middle rack")
    # env.dishwasher.open_mid_rack(env=env, frac=0.5)
    
    # print("Opening bottom rack")
    # env.dishwasher.open_bot_rack(env=env, frac=0.5)
    
    # env.reset()

    ep_meta = env.get_ep_meta()
    # print(json.dumps(ep_meta, indent=4))
    lang = ep_meta.get("lang", None)
    print(colored(f"Instruction: {lang}", "green"))
    
    env.dishwasher.bottom_rack_setup = True

    # print("Opening top rack")
    # env.dishwasher.open_top_rack(env=env, frac=0.5)

    if render:
        # ID = 2 always corresponds to agentview
        env.render()

    zero_action = np.zeros(env.action_dim)
    for _ in range(1):
        # do a dummy step thru base env to initalize things, but don't record the step
        env.step(zero_action)
    # print("Available bodies:")
    # for i, body_name in enumerate(env.sim.model.body_names):
    #     print(f"  [{i}] {body_name}")
    # input("Press enter to start setup")

    # print("Opening middle rack")
    # env.dishwasher.open_mid_rack(env=env, frac=0.5)
    
    print("Opening bottom rack")
    env.dishwasher.open_bot_rack(env=env, frac=0.5)
    
    env.sim.model.opt.gravity[:] = [0, 0, 0.0]

    set_object_downward_velocity(env, downward_velocity=-0.4, objects=["plate", "cup", "mug"])
    set_object_downward_velocity(env, downward_velocity=-0.6, objects=["spoon"])
    set_object_downward_velocity(env, downward_velocity=-0.5, objects=["fork"])
    
    # Loop for setup (low-gravity)
    # Setup bottom rack
    sim_start_t = time.time()
    print("start time:", sim_start_t)
    while True:
        start = time.time()

        # Set active robot
        active_robot = env.robots[device.active_robot]
        active_arm = device.active_arm

        # Run environment step
        obs, _, _, info = env.step(zero_action)
        if render:
            env.render()

        # limit frame rate if necessary
        if max_fr is not None:
            elapsed = time.time() - start
            diff = 1 / max_fr - elapsed
            if diff > 0:
                time.sleep(diff)
        #env._get_observation()
        #env.viewer
        #camera_id = self.sim.model.camera_name2id(self.render_camera)
        if time.time() - sim_start_t > 2.25:
            print("end time:", time.time())
            print("obs dict keys", obs.keys())
            cv2.imwrite("dishwasher_image.png", obs["dishwasher_view_image"][::-1, ::-1, :])
            cv2.imwrite("dishwasher_top_rack_image.png", obs["dishwasher_top_rack_view_image"][::-1, ::-1, :])
            cv2.imwrite("dishwasher_mid_rack_image.png", obs["dishwasher_mid_rack_view_image"][::-1, ::-1, :])
            cv2.imwrite("dishwasher_bot_rack_image.png", obs["dishwasher_bot_rack_view_image"][::-1, ::-1, :])
            # cv2.imwrite("dishwasher_bot_rack_depth.png", obs["dishwasher_bot_rack_view_depth"])

            # randomize_camera_pos(env, "dishwasher_top_rack_view")
            # randomize_camera_pos(env, "dishwasher_mid_rack_view")
            # randomize_camera_pos(env, "dishwasher_bot_rack_view")
            randomize_camera_pos_with_sideview(env, "dishwasher_bot_rack_view")
            

            # print("Opening top rack")
            env.dishwasher.open_top_rack(env=env, frac=0.5)
            break
    
    

    set_object_downward_velocity(env, downward_velocity=-0.7, objects=["spoon"])
    set_object_downward_velocity(env, downward_velocity=-0.6, objects=["fork"])

    env.sim.model.opt.gravity[:] = [0, 0, -0.7]
    
    # get_object_position(env, objects=["spoon","fork"])

    # print("Opening top rack")
    # env.dishwasher.open_top_rack(env=env, frac=0.5)

    # print("Closing bottom rack")
    # # env.dishwasher.close_bot_rack(env=env, frac=0.5)
    # env.dishwasher.close_bot_rack_force(env, duration=1.5, force_magnitude=10.0, max_fr=60)
    # env.dishwasher.bottom_rack_setup = False

    # print("Opening middle rack")
    # env.dishwasher.open_mid_rack(env=env, frac=0.5)

    # print("Set up middle rack clean version")
    # env.setup_middle_rack()
    # env._reset_internal() # this works

    # Setup middle rack
    utensil_set = False
    spoon_body_ids = get_body_id_from_object_group(env, "spoon")
    spoon_body_names = get_body_name_from_object_group(env, "spoon")
    fork_body_ids = get_body_id_from_object_group(env, "fork")
    fork_body_names = get_body_name_from_object_group(env, "fork")
    spoon_settle_count = 0
    fork_settle_count = 0
    settle_count = 0

    step_count = 0
    sim_start_t2 = time.time()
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
        step_count += 1
        
        if (step_count % 10 == 0 and 
            object_group_has_settled(env, spoon_body_names) and 
            object_group_has_settled(env, fork_body_names)) \
            or time.time() - sim_start_t2 > 12:
            settle_count += 1
            if settle_count >= 3:
                print("utensils have settled")
                set_object_downward_velocity(env, downward_velocity=0, 
                                                objects=["plate", "cup", "mug", "spoon", "fork"])
                env.sim.model.opt.gravity[:] = original_gravity
                print("utensil set, original gravity back")
                break
    
    cv2.imwrite("dishwasher_top_rack_image2.png", obs["dishwasher_top_rack_view_image"][::-1, ::-1, :])
    cv2.imwrite("dishwasher_mid_rack_image2.png", obs["dishwasher_mid_rack_view_image"][::-1, ::-1, :])
    cv2.imwrite("dishwasher_bot_rack_image2.png", obs["dishwasher_bot_rack_view_image"][::-1, ::-1, :])

        # if max(get_object_position(env, objects=["spoon","fork"])) < 0.82 or time.time() - sim_start_t2 > 6:
        #     utensil_set = True
        #     set_object_downward_velocity(env, downward_velocity=0, objects=["plate", "cup", "mug", "spoon", "fork"])
        #     env.sim.model.opt.gravity[:] = original_gravity
        #     print("utensil set, original gravity back")
        #     break

    # save json dataset
    with open(env.json_path, 'w', encoding='utf-8') as f:
        json.dump(env.json_data, f, indent=4)

    # continue running simulation
    try:
        while True:
            
            start = time.time()
            # Run environment step
            obs, _, _, _ = env.step(zero_action)
            if render:
                env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)
            # print(max(get_object_position(env, objects=["spoon","fork"])))
            if time.time() - sim_start_t > 100:
                break
    except KeyboardInterrupt:
        print("Interrupted (Ctrl-C)")
    finally:
        # cleanup for end
        print("Closing environment")
        env.close()


"""
ValueError: No "joint" with name door_hinge exists.
 Available "joint" names = 
 ('mobilebase0_joint_mobile_forward', 'mobilebase0_joint_mobile_side', 'mobilebase0_joint_mobile_yaw', 
 'mobilebase0_joint_torso_height', 'robot0_joint1', 'robot0_joint2', 'robot0_joint3', 'robot0_joint4', 
 'robot0_joint5', 'robot0_joint6', 'robot0_joint7', 'gripper0_right_finger_joint1',
   'gripper0_right_finger_joint2', 'stovetop_main_group_knob_rear_center_joint', 
   'stovetop_main_group_knob_front_center_joint', 'stovetop_main_group_knob_rear_right_joint', 
   'stovetop_main_group_knob_front_left_joint', 'stovetop_main_group_knob_front_right_joint', 
   'stovetop_main_group_knob_rear_left_joint', 'bottom_main_group_1_slidejoint', 
   'bottom_main_group_2_slidejoint', 'microwave_main_group_microjoint', 'top_main_group_leftdoorhinge', 
   'top_main_group_rightdoorhinge', 'fridge_top_main_group_leftdoorhinge', 
   'fridge_top_main_group_rightdoorhinge', 'cab_main_main_group_leftdoorhinge', 
   'cab_main_main_group_rightdoorhinge', 'cab_2_main_group_leftdoorhinge', 
   'cab_2_main_group_rightdoorhinge', 'stack_3_main_group_1_leftdoorhinge',
     'stack_3_main_group_1_rightdoorhinge', 'stack_3_main_group_2_slidejoint', '
     stack_3_main_group_3_slidejoint', 'stack_4_main_group_1_leftdoorhinge', 
     'stack_4_main_group_1_rightdoorhinge', 'stack_4_main_group_2_slidejoint', '
     stack_4_main_group_3_slidejoint', 'stack_5_main_group_1_leftdoorhinge', 
     'stack_5_main_group_1_rightdoorhinge', 'stack_5_main_group_2_slidejoint', 
     'stack_5_main_group_3_slidejoint', 'stack_6_main_group_1_slidejoint', 
     'stack_6_main_group_2_slidejoint', 'stack_6_main_group_3_slidejoint', '
     stack_6_main_group_4_slidejoint', 'sink_island_group_spout_joint', 
     'sink_island_group_handle_joint', 'sink_island_group_handle_temp_joint', 
     'island_stack_1_island_group_1_leftdoorhinge', 'island_stack_1_island_group_1_rightdoorhinge', 
     'dishwasher_island_group_bot_rack_slide', 'dishwasher_island_group_mid_rack_slide', 
     'dishwasher_island_group_door_hinge', 'island_cab_left_island_group_1_slidejoint', 
     'island_cab_left_island_group_2_slidejoint', 'island_cab_left_island_group_3_slidejoint',
       'island_cab_left_island_group_4_slidejoint', 'obj_joint0').
"""