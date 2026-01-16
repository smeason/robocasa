import argparse
import json
import time
from copy import deepcopy
from collections import OrderedDict

import numpy as np
import robosuite
from robosuite.controllers import load_composite_controller_config
from robosuite.wrappers import VisualizationWrapper
from termcolor import colored

from robocasa.models.scenes.scene_registry import LayoutType, StyleType
from robocasa.scripts.collect_demos import collect_human_trajectory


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
        has_renderer=True,
        has_offscreen_renderer=False,
        render_camera=None,
        ignore_done=True,
        use_camera_obs=False,
        control_freq=20, #20
        renderer=args.renderer,
    )
    
    original_gravity = env.sim.model.opt.gravity.copy()
    print("ORIGINAL GRAVITY", original_gravity)

    # Grab reference to controller config and convert it to json-encoded string
    env_info = json.dumps(config)

    # initialize device
    from robosuite.devices import Keyboard

    device = Keyboard(env=env, pos_sensitivity=4.0, rot_sensitivity=4.0)

    # collect demonstrations
    while True:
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
        
        env.reset()

        ep_meta = env.get_ep_meta()
        # print(json.dumps(ep_meta, indent=4))
        lang = ep_meta.get("lang", None)
        print(colored(f"Instruction: {lang}", "green"))

        if render:
            # ID = 2 always corresponds to agentview
            env.render()

    
        # nonzero_ac_seen = False

        zero_action = np.zeros(env.action_dim)
        for _ in range(1):
            # do a dummy step thru base env to initalize things, but don't record the step
            env.step(zero_action)

        input("Press enter to start setup")

        # discard_traj = False

        

        downward_velocity = -0.4
        for name, obj in env.objects.items():
            try:
                if "plate" in name:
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
        
        # Loop for setup (low-gravity)
        # Setup bottom rack
        sim_start_t = time.time()
        while True:
            start = time.time()

            env.sim.model.opt.gravity[:] = [0, 0, -1.0]

            # Set active robot
            active_robot = env.robots[device.active_robot]
            active_arm = device.active_arm

            # Run environment step
            obs, _, _, _ = env.step(zero_action)
            if render:
                env.render()

            # limit frame rate if necessary
            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)

            if time.time() - sim_start_t > 2:
                env.sim.model.opt.gravity[:] = original_gravity

            if time.time() - sim_start_t > 4:
                break

        print("Opening middle rack")
        env.dishwasher.open_mid_rack(env=env, frac=0.5)

        print("Closing bottom rack")
        # env.dishwasher.close_bot_rack(env=env, frac=0.5)
        env.dishwasher.close_bot_rack_force(env, duration=1.5, force_magnitude=10.0, max_fr=60)

        print("Set up middle rack")
        env._reset_internal() # this works

        # Setup middle rack
        while True:
            start = time.time()

            env.sim.model.opt.gravity[:] = [0, 0, -1.0]

            # Set active robot
            active_robot = env.robots[device.active_robot]
            active_arm = device.active_arm

            # Run environment step
            obs, _, _, _ = env.step(zero_action)
            if render:
                env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)

            if time.time() - sim_start_t > 100:
                env.sim.model.opt.gravity[:] = original_gravity

            if time.time() - sim_start_t > 100:
                break

        # cleanup for end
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