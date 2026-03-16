from copy import deepcopy
import time
from xml.etree import ElementTree as ET

import numpy as np
from robosuite.utils.mjcf_utils import array_to_string as a2s
from robosuite.utils.mjcf_utils import (
    find_elements,
    find_parent,
    new_geom,
    xml_path_completion,
)

import robocasa
import robocasa.utils.object_utils as OU
from robocasa.models.fixtures.cabinet_panels import *
from robocasa.models.fixtures.fixture import (
    ProcGenFixture,
    get_texture_name_from_file,
)
from robocasa.utils.object_utils import (
    get_fixture_to_point_rel_offset,
    set_geom_dimensions,
)
from robocasa.models.fixtures import Fixture


class DishwasherCustom(Fixture):
    """
    Dishwasher Custom fixture class
    """

    def __init__(
        self,
        xml="fixtures/dishwashers/custom_1/model.xml",
        name="dishwasher_custom",
        *args,
        **kwargs
    ):
        super().__init__(
            xml=xml, name=name, duplicate_collision_geoms=False, *args, **kwargs
        )
        # self._attach_two_drawers()
        # self._attach_front_hinged_door()
        self.bottom_rack_setup = False
        self.middle_rack_setup = False
        self.top_rack_setup = False
        self.bottom_rack_open = False
        self.middle_rack_open = False
        self.top_rack_open = False
        self.bot_rack_body_name = "dishwasher_island_group_bot_rack"
        self.mid_rack_body_name = "dishwasher_island_group_mid_rack"
        self.top_rack_body_name = "dishwasher_island_group_top_rack"
        self.dishwasher_main_body_name = "dishwasher_island_group_main"
        self.dishwasher_body_body_name = "dishwasher_island_group_body"

    @property
    def nat_lang(self):
        return "dishwasher_custom"

    def open_door(self, env, frac):
        """
        Set front door angle as fraction in [0,1] where 0 = closed, 1 = fully open (downward).
        """
        # frac = np.clip(frac, 0.0, 1.0)
        # # hinge joint range matches _attach_front_hinged_door range: [-pi/2, 0]
        # joint_min = 0.0
        # joint_max = 1.5708
        # q = joint_min + (joint_max - joint_min) * (1.0 - frac)  # map frac so 1->joint_min
        env.sim.data.set_joint_qpos("dishwasher_island_group_door_hinge", 1.5)

    def open_top_rack(self, env, frac):
        """
        Set front door angle as fraction in [0,1] where 0 = closed, 1 = fully open (downward).
        """
        # frac = np.clip(frac, 0.0, 1.0)
        # # hinge joint range matches _attach_front_hinged_door range: [-pi/2, 0]
        # joint_min = 0.0
        # joint_max = 1.5708
        # q = joint_min + (joint_max - joint_min) * (1.0 - frac)  # map frac so 1->joint_min
        env.sim.data.set_joint_qpos("dishwasher_island_group_top_rack_slide", 0.52)
        self.top_rack_open = True

    def open_mid_rack(self, env, frac):
        """
        Set front door angle as fraction in [0,1] where 0 = closed, 1 = fully open (downward).
        """
        # frac = np.clip(frac, 0.0, 1.0)
        # # hinge joint range matches _attach_front_hinged_door range: [-pi/2, 0]
        # joint_min = 0.0
        # joint_max = 1.5708
        # q = joint_min + (joint_max - joint_min) * (1.0 - frac)  # map frac so 1->joint_min
        env.sim.data.set_joint_qpos("dishwasher_island_group_mid_rack_slide", 0.52)
        self.middle_rack_open = True

    def open_bot_rack(self, env, frac):
        """
        Set front door angle as fraction in [0,1] where 0 = closed, 1 = fully open (downward).
        """
        # frac = np.clip(frac, 0.0, 1.0)
        # # hinge joint range matches _attach_front_hinged_door range: [-pi/2, 0]
        # joint_min = 0.0
        # joint_max = 1.5708
        # q = joint_min + (joint_max - joint_min) * (1.0 - frac)  # map frac so 1->joint_min
        env.sim.data.set_joint_qpos("dishwasher_island_group_bot_rack_slide", 0.52)
        self.bottom_rack_open = True

    def move_top_rack_force(self, env, duration=1.0, force_magnitude=10.0, max_fr=60):
        """
        Move the top rack (smoothly) by applying force to the joint.
        Closes with 10 newton force by default.
        
        Args:
            env: the environment
            duration (float): time in seconds for the closing
            force_magnitude (float): magnitude of force to apply (in Newtons)
        """
        joint_name = "dishwasher_island_group_top_rack_slide"
        num_steps = int(duration * env.control_freq)
        zero_action = np.zeros(env.action_dim)
        print("moving top rack with force", force_magnitude)
        
        for step in range(num_steps):
            start = time.time()
            joint_id = env.sim.model.joint_name2id(joint_name)
            dof_id = env.sim.model.jnt_dofadr[joint_id]
            
            # Apply negative force to close the rack
            env.sim.data.qfrc_applied[dof_id] = -force_magnitude
            
            # env.sim.forward()
            # env.step(env.action_spec.sample())
            env.step(zero_action)
            # env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)
        
        # Clear applied force
        env.sim.data.qfrc_applied[:] = 0

    def move_mid_rack_force(self, env, duration=1.0, force_magnitude=10.0, max_fr=60):
        """
        Move the mid rack (smoothly) by applying force to the joint.
        Closes with 10 newton force by default.
        
        Args:
            env: the environment
            duration (float): time in seconds for the closing
            force_magnitude (float): magnitude of force to apply (in Newtons)
        """
        joint_name = "dishwasher_island_group_mid_rack_slide"
        num_steps = int(duration * env.control_freq)
        zero_action = np.zeros(env.action_dim)
        print("moving mid rack with force", force_magnitude)
        
        for step in range(num_steps):
            start = time.time()
            joint_id = env.sim.model.joint_name2id(joint_name)
            dof_id = env.sim.model.jnt_dofadr[joint_id]
            
            # Apply negative force to close the rack
            env.sim.data.qfrc_applied[dof_id] = -force_magnitude
            
            # env.sim.forward()
            # env.step(env.action_spec.sample())
            env.step(zero_action)
            # env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)
        
        # Clear applied force
        env.sim.data.qfrc_applied[:] = 0

    def move_bot_rack_force(self, env, duration=1.0, force_magnitude=10.0, max_fr=60):
        """
        Move the bottom rack (smoothly) by applying force to the joint.
        Closes with 10 newton force by default.
        
        Args:
            env: the environment
            duration (float): time in seconds for the closing
            force_magnitude (float): magnitude of force to apply (in Newtons)
        """
        joint_name = "dishwasher_island_group_bot_rack_slide"
        num_steps = int(duration * env.control_freq)
        zero_action = np.zeros(env.action_dim)
        print("moving bot rack with force", force_magnitude)
        
        for step in range(num_steps):
            start = time.time()
            joint_id = env.sim.model.joint_name2id(joint_name)
            dof_id = env.sim.model.jnt_dofadr[joint_id]
            
            # Apply negative force to close the rack
            env.sim.data.qfrc_applied[dof_id] = -force_magnitude
            
            # env.sim.forward()
            # env.step(env.action_spec.sample())
            env.step(zero_action)
            # env.render()

            if max_fr is not None:
                elapsed = time.time() - start
                diff = 1 / max_fr - elapsed
                if diff > 0:
                    time.sleep(diff)
        
        # Clear applied force
        env.sim.data.qfrc_applied[:] = 0
        self.bottom_rack_open = False
    
    def get_bot_rack_pose(self, env):
        # print("inside get_bot_rack_pose")
        body_id = env.sim.model.body_name2id(self.bot_rack_body_name)
        pos = env.sim.data.body_xpos[body_id].copy()
        quat = env.sim.data.body_xquat[body_id].copy()
        # print(f"bot_rack pose | pos {pos} quat {quat}")
        return pos, quat

    def get_mid_rack_pose(self, env):
        # print("inside get_mid_rack_pose")
        body_id = env.sim.model.body_name2id(self.mid_rack_body_name)
        pos = env.sim.data.body_xpos[body_id].copy()
        quat = env.sim.data.body_xquat[body_id].copy()
        # print(f"mid rack pose | pos {pos} quat {quat}")
        return pos, quat

    def get_top_rack_pose(self, env):
        # print("inside get_top_rack_pose")
        body_id = env.sim.model.body_name2id(self.top_rack_body_name)
        pos = env.sim.data.body_xpos[body_id].copy()
        quat = env.sim.data.body_xquat[body_id].copy()
        # print(f"top rack pose | pos {pos} quat {quat}")
        return pos, quat


    # def get_front_door_state(self, env):
    #     """
    #     Returns fraction [0,1] how open the front door is (0 closed, 1 fully down).
    #     """
    #     q = env.sim.data.qpos[env.sim.model.joint_name2id(self._front_hinge_name)]
    #     joint_min = -1.5708
    #     joint_max = 0.0
    #     return float((joint_max - q) / (joint_max - joint_min))

    # @property
    # def handle_name(self):
    #     return "{}_door_handle".format(self.name)

    # @property
    # def door_name(self):
    #     return "{}_door".format(self.name)

    # @property
    # def nat_lang(self):
    #     return "dishwasher"
    

# class TopDrawer(DishwasherCustom):
#     """
#     Creates a Drawer

#     Args:
#         name (str): name of the cabinet

#         handle_config (dict): configuration for handle. contains keyword arguments for handle class
#     """

#     def __init__(
#         self,
#         name="drawer",
#         handle_config=None,
#         *args,
#         **kwargs,
#     ):
#         self.cabinet_type = "drawer"

#         xml = "fixtures/cabinets/drawer.xml"

#         if handle_config is None:
#             handle_config = dict()
#         handle_config["orientation"] = "horizontal"

#         super().__init__(
#             xml=xml,
#             name=name,
#             handle_config=handle_config,
#             *args,
#             **kwargs,
#         )

#     def _get_cab_components(self):
#         """
#         Finds and returns all geoms, bodies, and joints used for drawers
#         returns:
#             dicts for geoms, bodies, and joints, mapping names to elements
#         """
#         geom_names = [
#             "top",
#             "bottom",
#             "back",
#             "right",
#             "left",
#             "inner_bottom",
#             "inner_back",
#             "inner_right",
#             "inner_left",
#         ]
#         body_names = ["inner_box"]
#         joint_names = ["slidejoint"]

#         return self._get_elements_by_name(geom_names, body_names, joint_names)

#     def _create_cab(self):
#         """
#         Creates the full cabinet. This involves setting the sizes and positions for the cabinet and the door,
#         creating the door class. This also involves calculating the exterior and interior bounding boxes.
#         """
#         # divide everything by 2 according to mujoco convention
#         x, y, z = [dim / 2 for dim in self.size]
#         th = self.thickness / 2

#         self.geoms, bodies, joints = self._get_cab_components()

#         """
#         core cabinet housing
#         """

#         ix = x - 2 * th - 0.001  # inner box x
#         iy = y - 2 * th
#         iz = z - 2 * th - 0.001  # inner box z

#         sizes = {
#             "top": [x, y - th, th],
#             "bottom": [x, y - th, th],
#             "back": [x - 2 * th, th, z - 2 * th],
#             "left": [th, y - th, z - 2 * th],
#             "right": [th, y - th, z - 2 * th],
#             "inner_bottom": [ix, iy, th],
#             "inner_back": [ix - 2 * th, th, iz - 2 * th],
#             "inner_left": [th, iy, iz - 2 * th],
#             "inner_right": [th, iy, iz - 2 * th],
#         }
#         positions = {
#             "top": [0, th, z - th],
#             "bottom": [0, th, -z + th],
#             "back": [0, y - th, 0],
#             "left": [-x + th, th, 0],
#             "right": [x - th, th, 0],
#             "inner_bottom": [0, 0, -iz + th],
#             "inner_back": [0, iy - th, 0],
#             "inner_left": [-ix + th, 0, 0],
#             "inner_right": [ix - th, 0, 0],
#         }
#         set_geom_dimensions(sizes, positions, self.geoms, rotated=True)

#         # door body and joints
#         bodies["inner_box"].set("pos", a2s([0, 0, 0]))
#         # set joint position
#         joints["slidejoint"].set("pos", a2s([0, -y, 0]))
#         joints["slidejoint"].set("range", a2s([-y * 2, 0]))

#         # create door
#         door_w, door_h, door_th = x * 2, z * 2, th * 2  # multiply by 2 to set full size
#         door_pos = [0, -y + th, 0]
#         self._add_door(
#             w=door_w,
#             h=door_h,
#             th=door_th,
#             pos=door_pos,
#             parent_body=bodies["inner_box"],
#             handle_hpos="center",
#             handle_vpos="center",
#         )

#         self.set_bounds_sites(
#             {
#                 "ext_p0": [-x, -y, -z],
#                 "ext_px": [x, -y, -z],
#                 "ext_py": [-x, y, -z],
#                 "ext_pz": [-x, -y, z],
#                 "int_p0": [-ix + 2 * th, -iy, -iz + 2 * th],
#                 "int_px": [ix - 2 * th, -iy, -iz + 2 * th],
#                 "int_py": [-ix + 2 * th, iy - 2 * th, -iz + 2 * th],
#                 "int_pz": [-ix + 2 * th, -iy, iz],
#             }
#         )

#     @property
#     def nat_lang(self):
#         return "drawer"

#     def update_state(self, env):
#         """
#         Updates the interior bounding boxes of the drawer to be matched with
#         how open the drawer is. This is needed when determining if an object
#         is inside the drawer or when placing an object inside an open drawer.

#         Args:
#             env (MujocoEnv): environment
#         """
#         int_sites = {}
#         for site in ["int_p0", "int_px", "int_py", "int_pz"]:
#             int_sites[site] = get_fixture_to_point_rel_offset(
#                 self, np.array(env.sim.data.get_site_xpos(self.naming_prefix + site))
#             )
#         self.set_bounds_sites(int_sites)

#     def set_door_state(self, min, max, env, rng):
#         """
#         Sets how open the drawer is. Chooses a random amount between min and max.
#         Min and max are percentages of how open the drawer is.

#         Args:
#             min (float): minimum percentage of how open the drawer is

#             max (float): maximum percentage of how open the drawer is

#             env (MujocoEnv): environment

#             rng (np.random.Generator): random number generator
#         """
#         assert 0 <= min <= 1 and 0 <= max <= 1 and min <= max

#         joint_min = 0
#         joint_max = self.size[1] * 0.55  # dont want it to fully open up

#         desired_min = joint_min + (joint_max - joint_min) * min
#         desired_max = joint_min + (joint_max - joint_min) * max

#         sign = -1

#         env.sim.data.set_joint_qpos(
#             "{}_slidejoint".format(self.name),
#             sign * rng.uniform(desired_min, desired_max),
#         )

#     def get_door_state(self, env):
#         """
#         Args:
#             env (MujocoEnv): environment

#         Returns:
#             dict: maps door name to a percentage of how open the door is
#         """
#         sim = env.sim
#         hinge_qpos = sim.data.qpos[sim.model.joint_name2id(f"{self.name}_slidejoint")]
#         sign = -1
#         hinge_qpos = hinge_qpos * sign

#         # convert to percentages
#         door = OU.normalize_joint_value(
#             hinge_qpos, joint_min=0, joint_max=self.size[1] * 0.55
#         )

#         return {
#             "door": door,
#         }

#     @property
#     def handle_name(self):
#         return "{}_door_handle_handle".format(self.name)