import numpy as np
import random
import json

from robocasa.environments.kitchen.kitchen import *
from robocasa.models.fixtures import DishwasherCustom

import logging
from robocasa.demos.logging_config import setup_logging

setup_logging()
logger = logging.getLogger("myapp.kitchen_dishwasher")

logger.info("Hello from kitchen_dishwasher.py")

class PnPDishwasher(Kitchen):
    """
    Class encapsulating the atomic pick and place dishwasher tasks.

    Args:
        behavior (str): "dishwasher_pick" or "dishwasher_place". Used to define the desired
            pick and place behavior for the task.
    """

    def __init__(self, behavior="dishwasher_pick", spawn_objects=[], *args, **kwargs):
        self.behavior = behavior
        self.spawn_objects = spawn_objects # array of dicts with keys: "rack", "object_type", "num", "n_placed"
        self.num_bot_plates = 0
        self.num_mid_plates = 0
        self.num_mid_glass_cups = 0
        self.num_mid_mugs = 0
        self.num_mid_teacoffee_cups = 0
        self.num_mid_small_plates = 0
        self.num_mid_small_bowls = 0
        self.num_top_utensils = 0
        self.num_top_forks = 0
        self.num_top_spoons = 0
        self.num_top_knifes = 0
        self.offsets = {"medium_plate_1": [0,0,0],
                        "medium_plate_2": [-0.03,-0.25,0],
                        "small_plate_1": [0,-0.24,0],
                        "small_plate_2": [0,-0.4,0],
                        "small_plate_3": [-0.07,0.13,0],
                        "glass_cup_1": [0,0,0],
                        "glass_cup_2": [0,0,0],
                        "glass_cup_3": [0,0,0],
                        "small_cup_1": [0,0,0],
                        "small_cup_2": [0,0,0],
                        "mug_1": [0,0,0],
                        "mug_2": [-0.02,0.27,0],
                        "mug_5": [0,0.15,0],
                        "mug_8": [0,0,0],
                        "mug_13": [0,0,0],
                        "mug_17": [0,0,0],
                        "spoon_1": [0.1,-0.12,0],
                        "spoon_2": [0,-0.12,0],
                        "spoon_3": [0.1,-0.19,0.5],
                        "spoon_4": [0,0,0],
                        "fork_1": [0.3,0.12,0],
                        "fork_2": [0,-0.1,-0.3],
                        "fork_3": [0.04,0.13,0.1],
                        "fork_4": [0.21,0.13,0.5],
                        }
        self.rot_offsets = {"medium_plate_1": [0,0,0],
                        "medium_plate_2": [0,0,0],
                        "small_plate_1": [0,0,0],
                        "small_plate_2": [0,0,0],
                        "small_plate_3": [0.15,0,0],
                        "glass_cup_1": [0,0,0],
                        "glass_cup_2": [0,0,0],
                        "glass_cup_3": [0,0,0],
                        "small_cup_1": [0,0,0],
                        "small_cup_2": [0,0,0],
                        "mug_1": [0,0,0],
                        "mug_2": [0,0,0],
                        "mug_5": [0,0,0],
                        "mug_8": [0,0,0],
                        "mug_13": [0,0,0],
                        "mug_17": [0,0,0],
                        "spoon_1": [0,0,0],
                        "spoon_2": [0,0,0],
                        "spoon_3": [0,0.15,0],
                        "spoon_4": [0,0,0],
                        "fork_1": [0,0,0],
                        "fork_2": [0,0,0],
                        "fork_3": [0,0.13,0],
                        "fork_4": [0,0.13,0],
                        }
        self.json_data = {"top": [], "top_meta": {"object_poses":{}}, 
                          "mid": [], "mid_meta": {"object_poses":{}}, 
                          "bot": [], "bot_meta": {"object_poses":{}}}
        super().__init__(*args, **kwargs)

    def _setup_kitchen_references(self):
        """
        Setup the kitchen references for the dishwasher tasks.
        """
        super()._setup_kitchen_references()
        # self.dishwasher = self.get_fixture(FixtureType.DISHWASHER_CUSTOM)
        # self.dishwasher = self.get_fixture("dishwasher_custom")
        
        # self.dishwasher = self.register_fixture_ref("dishwasher_custom", dict(id=FixtureType.DISHWASHER_CUSTOM))
        # self.dishwasher = self.get_fixture(DishwasherCustom)
        # self.counter = self.register_fixture_ref(
        #     "counter",
        #     dict(id=FixtureType.COUNTER, ref=self.dishwasher),
        # )
        self.dishwasher = self.get_fixture(FixtureType.DISHWASHER_CUSTOM)
        self.counter = self.get_fixture(FixtureType.COUNTER, ref=self.dishwasher)
        self.sink = self.get_fixture(FixtureType.SINK)
        self.stool = self.get_fixture(FixtureType.STOOL)
        self.stove = self.get_fixture(FixtureType.STOVE)
        self.init_robot_base_pos = self.sink # SET TO self.stove when creating dataset
        # Capture initial dishwasher position to avoid changes when racks are opened
        self.dishwasher_init_pos = np.array(self.dishwasher.pos)
        print("self.dishwasher_init_pos", self.dishwasher_init_pos)
        # self.init_robot_base_pos = self.dishwasher
        # self.dishwasher.open_door(env=self, frac=self.rng)
        # self.dishwasher.open_mid_rack(env=self, frac=self.rng)
        # self.dishwasher.open_bot_rack(env=self, frac=self.rng)
 
    def get_ep_meta(self):
        """
        Get the episode metadata for the coffee tasks.
        This includes the language description of the task.

        Returns:
            dict: Episode metadata.
        """
        ep_meta = super().get_ep_meta()
        ep_meta["lang"] = "pick/place dishware from/to dishwasher"
        # obj_lang = self.get_obj_lang()
        # if self.behavior == "dishwasher_pick":
        #     ep_meta[
        #         "lang"
        #     ] = f"pick the {obj_lang} from the counter and place it under the coffee machine dispenser"
        # elif self.behavior == "dishwasher_place":
        #     ep_meta[
        #         "lang"
        #     ] = f"pick the {obj_lang} from under the coffee machine dispenser and place it on the counter"
        return ep_meta
    
    def _reset_internal(self):
        """
        Reset the environment internal state for the drawer tasks.
        This includes setting the drawer state based on the behavior
        """
        # self.dishwasher.open_door(env=self, frac=self.rng)
        # self.dishwasher.open_top_rack(env=self, frac=self.rng)
        # self.dishwasher.open_mid_rack(env=self, frac=self.rng)
        # self.dishwasher.open_bot_rack(env=self, frac=self.rng)
        # if self.behavior == "open":
        #     self.drawer.set_door_state(min=0.0, max=0.0, env=self, rng=self.rng)
        # elif self.behavior == "close":
        #     self.drawer.set_door_state(min=0.90, max=1.0, env=self, rng=self.rng)
        # set the door state then place the objects otherwise objects initialized in opened drawer will fall down before the drawer is opened
        super()._reset_internal()
        
    def debug_object_positions(self, label=""):
        """Debug helper to print current z-positions of all objects"""
        print(f"\n=== Object Z-Positions {label} ===")
        for obj_name, obj in self.objects.items():
            if "plate" in obj_name:
                pos = obj.get_pos()
                print(f"{obj_name}: z={pos[2]:.4f}")
        print("=" * 40)

    def _load_model(self):
        print("DISHWASHER LOAD")
        object_placements = super()._load_model()

        # setup object locations
        self.placement_initializer = self._get_placement_initializer_dishwasher(self.object_cfgs)

        print("object_placements BEFORE", object_placements)
        object_placements = None
        
        # print("OBJECTS 1")
        # for obj in self.objects:
        #     print(obj)
        # print("OBJECTS 2")
        
        # for obj in self.object_cfgs:
        #     print(obj)
        for i in range(1):
            try:
                object_placements = self.placement_initializer.sample(
                    placed_objects=self.fxtr_placements, reference=None, on_top=False #(1.0, 1.0, 1.0) # self.dishwasher.pos
                )
            except RandomizationError as e:
                if macros.VERBOSE:
                    print("Randomization error in initial placement. Try #{}".format(i))
                continue
            break

        # print("OBJECT PLACEMENTS FINAL*****", object_placements)
        for (key, value) in object_placements.items():
            obj_name = key
            pos = value[0]
            rot = value[1]
            logger.info(f"{obj_name}: pos:{tuple(round(x,3) for x in pos)}  rotation:{rot}")

        # x_val = 0
        # y_val = 0
        # count = 0
        # num_rows = 2
        # num_cols = 2
        # top_rack_x_y = np.array([[0, 0], [0, 0.5], [0.5, 0], [0.5, 0.5]])
        # for obj_name, value in object_placements.items():
        #     place_vals = list(value)
        #     print("old pos:", value[0])
        #     pos = list(place_vals[0])
        #     pos[0] += top_rack_x_y[count,0]
        #     pos[1] += top_rack_x_y[count,1]
        #     pos[2] = 4
        #     place_vals[0] = tuple(pos)
        #     value = tuple(place_vals)
        #     print("new pos", value[0])
        #     # object_placements[obj_name]
        #     count += 1

        self.object_placements = object_placements

    def _get_placement_initializer_dishwasher(self, cfg_list, z_offset=2.0):

        """
        Creates a placement initializer for the objects/fixtures based on the specifications in the configurations list

        Args:
            cfg_list (list): list of object configurations

            z_offset (float): offset in z direction

        Returns:
            SequentialCompositeSampler: placement initializer

        """
        # print("DISHWASHER PLACEMENT")
        # print("self.objects", self.objects)
        placement_initializer = SequentialCompositeSampler(
            name="SceneSampler", rng=self.rng
        )

        for (obj_i, cfg) in enumerate(cfg_list):
            # determine which object is being placed
            if cfg["type"] == "fixture":
                mj_obj = self.fixtures[cfg["name"]]
            elif cfg["type"] == "object":
                mj_obj = self.objects[cfg["name"]]
            else:
                raise ValueError
            print(f'cfg name {cfg["name"]}')

            placement = cfg.get("placement", None)
            if placement is None:
                print("PLACEMENT IS EMPTY*******")
                continue

            # print("PLACEMENT CONFIG", placement) #### DEBUG PRINT
            # fixture_id = placement.get("fixture", None)
            # if fixture_id is not None:
            #     # get fixture to place object on
            #     fixture = self.get_fixture(
            #         id=fixture_id,
            #         ref=placement.get("ref", None),
            #     )

            rotation = placement.get("rotation")
            position = placement.get("pos")
            # else:
            #     target_size = placement.get("size", None)
            #     x_range = np.array([-target_size[0] / 2, target_size[0] / 2])
            #     y_range = np.array([-target_size[1] / 2, target_size[1] / 2])
            #     rotation = placement.get("rotation", np.array([-np.pi / 4, np.pi / 4]))
            #     ref_pos = [0, 0, 0]
            #     ref_rot = 0.0

            # if macros.SHOW_SITES is True:
            #     """
            #     show outer reset region
            #     """
            #     pos_to_vis = deepcopy(ref_pos)
            #     pos_to_vis[:2] += T.rotate_2d_point(
            #         [reset_region["offset"][0], reset_region["offset"][1]], rot=ref_rot
            #     )
            #     size_to_vis = np.concatenate(
            #         [
            #             np.abs(
            #                 T.rotate_2d_point(
            #                     [outer_size[0] / 2, outer_size[1] / 2], rot=ref_rot
            #                 )
            #             ),
            #             [0.001],
            #         ]
            #     )
            #     site_str = """<site type="box" rgba="0 0 1 0.4" size="{size}" pos="{pos}" name="reset_region_outer_{postfix}"/>""".format(
            #         pos=array_to_string(pos_to_vis),
            #         size=array_to_string(size_to_vis),
            #         postfix=str(obj_i),
            #     )
            #     site_tree = ET.fromstring(site_str)
            #     self.model.worldbody.append(site_tree)

            #     """
            #     show inner reset region
            #     """
            #     pos_to_vis = deepcopy(ref_pos)
            #     pos_to_vis[:2] += T.rotate_2d_point(
            #         [np.mean(x_range), np.mean(y_range)], rot=ref_rot
            #     )
            #     size_to_vis = np.concatenate(
            #         [
            #             np.abs(
            #                 T.rotate_2d_point(
            #                     [
            #                         (x_range[1] - x_range[0]) / 2,
            #                         (y_range[1] - y_range[0]) / 2,
            #                     ],
            #                     rot=ref_rot,
            #                 )
            #             ),
            #             [0.002],
            #         ]
            #     )
            #     site_str = """<site type="box" rgba="1 0 0 0.4" size="{size}" pos="{pos}" name="reset_region_inner_{postfix}"/>""".format(
            #         pos=array_to_string(pos_to_vis),
            #         size=array_to_string(size_to_vis),
            #         postfix=str(obj_i),
            #     )
            #     site_tree = ET.fromstring(site_str)
            #     self.model.worldbody.append(site_tree)

            placement_initializer.append_sampler(
                sampler=UniformRandomSampler(
                    name="{}_Sampler".format(cfg["name"]),
                    mujoco_objects=mj_obj,
                    x_range=np.array([0, 0.0001]),
                    y_range=np.array([0, 0.0001]),
                    rotation=rotation,
                    ensure_object_boundary_in_range=False,  # Don't adjust for bounds
                    ensure_valid_placement=True,  # Don't adjust for collisions
                    # ensure_object_boundary_in_range=placement.get(
                    #     "ensure_object_boundary_in_range", False
                    # ),
                    # ensure_valid_placement=placement.get(
                    #     "ensure_valid_placement", False
                    # ),
                    reference_pos=position,
                    reference_rot=0,
                    z_offset=0,
                    rng=self.rng,
                    rotation_axis=placement.get("rotation_axis", "z"),
                ),
                sample_args=placement.get("sample_args", None),
            )


        return placement_initializer

    def setup_middle_rack(self):

        glass_cup_positions = [
            [-1.84, -1.83, 6.0],
            [-1.24, -1.83, 6.0],
            [-0.64, -1.83, 6.0],
            [-0.16, -1.83, 6.0],
            [0.32, -1.83, 6.0],
            [0.92, -1.83, 6.0],
            [1.52, -1.83, 6.0],
        ] # first index is the frontmost spot

        small_plate_positions = [
            [-1.84, -1.03, 6.0],
            [-1.54, -1.03, 6.0],
            [-1.24, -1.03, 6.0],
            [-0.94, -1.03, 6.0],
            [-0.64, -1.03, 6.0],
            [0.32, -1.03, 6.0],
            [0.62, -1.03, 6.0],
            [0.92, -1.03, 6.0],
            [1.22, -1.03, 6.0],
            [1.52, -1.03, 6.0],
        ] # first index is the frontmost spot, small plates default on right side

        small_bowl_positions_r = [
            [0.17, -0.63, 6.0],
            [0.47, -0.63, 6.0],
            [0.77, -0.63, 6.0],
            [1.07, -0.63, 6.0],
            [1.37, -0.63, 6.0],
            [1.67, -0.63, 6.0],
        ] # small bowls go in the back right spot

        mug_positions = [
            [1.26, 1.50, 6.0],
            [0.37, 1.50, 6.0],
            [-0.39, 1.50, 6.0],
            [-1.00, 1.50, 6.0],
            [-1.80, 1.50, 6.0],
        ] # mugs go on the left side edge

        teacoffee_cup_positions = [
            [-1.99, 0.63, 6.0],
            [-1.69, 0.63, 6.0],
            [-1.39, 0.63, 6.0],
            [-1.09, 0.63, 6.0],
            [-0.79, 0.63, 6.0],
            [-0.49, 0.63, 6.0],
            [0.17, 0.63, 6.0],
            [0.47, 0.63, 6.0],
            [0.77, 0.63, 6.0],
            [1.07, 0.63, 6.0],
            [1.37, 0.63, 6.0],
            [1.67, 0.63, 6.0],
        ] # default on the left side, inner sticks

        all_positions = [[-1.84, 0.63, 6.0], 
                        [-1.54, 0.63, 6.0], 
                        [-1.24, 0.63, 6.0], 
                        [-0.94, 0.63, 6.0], 
                        [-0.64, 0.63, 6.0], 
                        [0.32, 0.63, 6.0], 
                        [0.62, 0.63, 6.0], 
                        [0.92, 0.63, 6.0], 
                        [1.22, 0.63, 6.0], 
                        [1.52, 0.63, 6.0], 
                        [-1.84, -0.63, 6.0],
                        [-1.54, -0.63, 6.0],
                        [-1.24, -0.63, 6.0],
                        [-0.94, -0.63, 6.0],
                        [-0.64, -0.63, 6.0],
                        [0.32, -0.63, 6.0],
                        [0.62, -0.63, 6.0],
                        [0.92, -0.63, 6.0],
                        [1.22, -0.63, 6.0],
                        [1.52, -0.63, 6.0]]
        
        rotation = ["y", np.pi/2]
        self.num_mid_glass_cups = self.random_place_object_set("glass_cup", rotation, glass_cup_positions, 2, 7)

    
    # def random_place_object_set(self, object_type, rotation, positions, min, max):
    #     cfgs = []
    #     x_scaling = 0.1
    #     y_scaling = 0.1
    #     x_start = self.dishwasher.pos[0]
    #     y_start = self.dishwasher.pos[1] + 0.54
    #     z_start = self.dishwasher.pos[2] + 3.7

    #     print("dishwasher position", self.dishwasher.pos)

    #     num_objects = random.randint(min, max)
    #     random_sample_positions = random.sample(positions, num_objects)

    #     for i in range(num_objects):
    #         x, y, z = random_sample_positions[i]
    #         x -= 0.09 # minor adjustments as needed
    #         x1 = x_start + y * y_scaling
    #         y1 = y_start + x * x_scaling
    #         z1 = z_start + 0
    #         print("i", x1, y1, z1)
    #         obj_name = f"{object_type}_{i}"
    #         cfgs.append(
    #             dict(
    #                 name=obj_name,
    #                 obj_groups=object_type,
    #                 placement=dict(
    #                     fixture=self.dishwasher,
    #                     pos=(x1, y1, z1),
    #                     margin=0.0,
    #                     ensure_valid_placement=False,
    #                     # size=(0.8, 0.8),
    #                     # rotation=(0, np.pi),
    #                     rotation=rotation[1],#np.pi, # add slight over rotation to slide in easier
    #                     rotation_axis=rotation[0],
    #                 ),
    #             )
    #         )
    #         obj_name = obj_name
    #         if obj_name not in self.objects:
    #             # Sample a random object of the specified type
    #             mjcf_kwargs, sampled_object_info = sample_kitchen_object(
    #                 groups=object_type,
    #                 rng=self.rng,
    #             )
    #             from robocasa.models.objects.objects import MJCFObject
    #             obj = MJCFObject(
    #                 name=obj_name,
    #                 mjcf_path=mjcf_kwargs["mjcf_path"],
    #                 scale=mjcf_kwargs.get("scale", 1.0),
    #                 solimp=mjcf_kwargs.get("solimp", (0.998, 0.998, 0.001)),
    #                 solref=mjcf_kwargs.get("solref", (0.001, 2)),
    #                 density=mjcf_kwargs.get("density", 100),
    #                 friction=mjcf_kwargs.get("friction", (0.95, 0.3, 0.1)),
    #                 priority=mjcf_kwargs.get("priority", None),
    #             )
    #             # print("OBJECT*********", obj)
    #             # obj.name = obj_name
    #             self.objects[obj_name] = obj
    #             # Add to the model
    #             # self.model.worldbody.append(obj.xml_obj)

    #     test = ({'scale': 1.0, 'solimp': (0.998, 0.998, 0.001), 'solref': (0.001, 2), 
    #              'density': 100, 'friction': (0.95, 0.3, 0.1), 'priority': None, 
    #              'mjcf_path': 'D:\\squamson\\machine_learning_workspace\\thesis\\robocasa\\robocasa\\models\\assets\\objects\\objaverse\\glass_cup\\cup_5\\model.xml'}, 
    #              {'groups_containing_sampled_obj': ['all', 'glass_cup', 'stackable', 'receptacle'], 'groups': ['glass_cup'], 'cat': 'glass_cup', 'split': None, 'mjcf_path': 'D:\\squamson\\machine_learning_workspace\\thesis\\robocasa\\robocasa\\models\\assets\\objects\\objaverse\\glass_cup\\cup_5\\model.xml'})

    #     self.placement_initializer = SequentialCompositeSampler(
    #         name=f"{object_type}", rng=self.rng
    #     )

    #     for (obj_i, cfg) in enumerate(cfgs):
    #         # determine which object is being placed
    #         # if cfg["type"] == "fixture":
    #         #     mj_obj = self.fixtures[cfg["name"]]
    #         # elif cfg["type"] == "object":
    #         print("self.objects", self.objects)
    #         mj_obj = self.objects[cfg["name"]]
    #         # else:
    #         #     raise ValueError

    #         placement = cfg.get("placement", None)
    #         if placement is None:
    #             print("PLACEMENT IS EMPTY*******")
    #             continue

    #         print("PLACEMENT CONFIG", placement)

    #         rotation = placement.get("rotation")
    #         position = placement.get("pos")

    #         self.placement_initializer.append_sampler(
    #             sampler=UniformRandomSampler(
    #                 name="{}_Sampler".format(cfg["name"]),
    #                 mujoco_objects=mj_obj,
    #                 x_range=np.array([0, 0.0001]),
    #                 y_range=np.array([0, 0.0001]),
    #                 rotation=rotation,
    #                 ensure_object_boundary_in_range=placement.get(
    #                     "ensure_object_boundary_in_range", False
    #                 ),
    #                 ensure_valid_placement=placement.get(
    #                     "ensure_valid_placement", False
    #                 ),
    #                 reference_pos=position,
    #                 reference_rot=rotation,
    #                 z_offset=0,
    #                 rng=self.rng,
    #                 rotation_axis=placement.get("rotation_axis", "z"),
    #             ),
    #             sample_args=placement.get("sample_args", None),
    #         )

    #     # sample placements
    #     self.object_cfgs += cfgs

    #     try:
    #         object_placements = self.placement_initializer.sample(
    #             placed_objects=self.fxtr_placements, reference=None, on_top=False #(1.0, 1.0, 1.0) # self.dishwasher.pos
    #         )

    #         # apply placements to objects
    #         print("-----object_placements", object_placements)
    #         # for obj_name, (pos, rot, mjcf_obj) in object_placements.items():
    #         #     self.objects[obj_name].set_pos(pos)
    #         #     self.objects[obj_name].set_quat(rot)
    #     except RandomizationError as e:
    #         # if macros.VERBOSE:
    #         print("Randomization error in initial placement. error: {e}")
    #         return 0

    #     self.object_placements = object_placements
        
    #     return num_objects
# 'plate_0': ((2.0457569301168275, -1.6097291211524989, 1.7599999999999998), 
# array([ 0.45008332, -0.54991674,  0.49750212,  0.49750212], dtype=float32), 
# <robocasa.models.objects.objects.MJCFObject object at 0x000001E1C20EB130>)


    def _get_obj_cfgs(self):

        glass_cup_positions = [
            [-1.88, -1.83, 6.0],
            [-1.24, -1.83, 6.0],
            [-0.60, -1.83, 6.0],
            # [-0.16, -1.83, 6.0],
            [0.06, -1.83, 6.0],#0.32
            [0.70, -1.83, 6.0],#0.92
            [1.34, -1.83, 6.0],#1.52
        ]
        for pos in glass_cup_positions:
            pos[0] += 0.1

        # glass_cup_positions = [
        #     [-1.84, -1.83, 6.0],
        #     [-1.24, -1.83, 6.0],
        #     [-0.64, -1.83, 6.0],
        #     [-0.16, -1.83, 6.0],
        #     [0.32, -1.83, 6.0],
        #     [0.92, -1.83, 6.0],
        #     [1.52, -1.83, 6.0],
        # ] # first index is the frontmost spot

        small_plate_positions = [
            [-1.84, -1.03, 6.0],
            [-1.54, -1.03, 6.0],
            [-1.24, -1.03, 6.0],
            [-0.94, -1.03, 6.0],
            [-0.64, -1.03, 6.0],
            [0.32,  -1.03, 6.0],
            [0.62,  -1.03, 6.0],
            [0.93,  -1.03, 6.0],
            [1.24,  -1.03, 6.0],
            [1.54,  -1.03, 6.0],
        ] # first index is the frontmost spot, small plates default on right side
        # for pos in small_plate_positions:
        #     pos[0] += 0.1

        small_bowl_positions_r = [
            [0.17, -0.63, 6.0],
            [0.47, -0.63, 6.0],
            [0.77, -0.63, 6.0],
            [1.07, -0.63, 6.0],
            [1.37, -0.63, 6.0],
            [1.67, -0.63, 6.0],
        ] # small bowls go in the back right spot
        for pos in small_bowl_positions_r:
            pos[0] += -0.02
            # pos[1] -= 0.05

        mug_positions = [
            [1.29, 1.50, 6.0],#1.26
            [0.41, 1.50, 6.0],#0.37
            [-0.36, 1.45, 6.0],#-0.39
            [-1.19, 1.50, 6.0],#-1.00
            [-1.94, 1.50, 6.0],#-1.80
        ] # mugs go on the left side edge
        for pos in mug_positions:
            pos[0] += -0.02
            pos[1] -= 0.05

        teacoffee_cup_positions = [
            [-2.03, 0.72, 6.0],
            [-1.32, 0.70, 6.0],
            [-0.625, 0.72, 6.0],
            [0.30, 0.72, 6.0],
            [1.28, 0.72, 6.0],
            # [1.52, 0.70, 6.0],
        ] # default on the left side, inner sticks

        bot_plate_positions = [[-1.73, 1.25, 2.5], 
                               [-1.21, 1.25, 2.5], 
                               [-0.71, 1.25, 2.5], 
                               [-0.18, 1.25, 2.5], 
                               [0.37,  1.25, 2.5], 
                               [0.93,  1.25, 2.5], #0.87
                               [1.45,  1.25, 2.5], 
                               [-1.73,-1.25, 2.5],
                               [-1.21,-1.25, 2.5],
                               [-0.71,-1.25, 2.5],
                               [-0.18,-1.25, 2.5],
                               [0.37, -1.25, 2.5],
                               [0.93, -1.25, 2.5],
                               [1.45, -1.25, 2.5]]
        
        utensil_positions_l = [
             [0.00, 1.53, 7.15],
             [0.32, 1.53, 7.15],
             [0.64, 1.53, 7.15],
             [0.96, 1.53, 7.15],
             [1.28, 1.53, 7.15],
             [1.60, 1.53, 7.15],
            [-0.32, 1.53, 7.15],
            [-0.64, 1.53, 7.15],
            [-0.96, 1.53, 7.15],
            [-1.28, 1.53, 7.15],
            [-1.60, 1.53, 7.15],
            [-1.92, 1.53, 7.15],
            [-2.24, 1.53, 7.15],
        ]

        utensil_positions_r = [
             [0.20, -1.53, 7.15], #[0.19, -1.57, 7.15],
             [0.52, -1.53, 7.15], #[0.49, -1.57, 7.15],
             [0.84, -1.53, 7.15], #[0.79, -1.57, 7.15],
             [1.16, -1.53, 7.15], #[1.09, -1.57, 7.15],
             [1.48, -1.53, 7.15], #[1.39, -1.57, 7.15],
            #  [1.60, -1.57, 7.15],
            [-0.12, -1.53, 7.15],
            [-0.43, -1.53, 7.15],
            [-0.74, -1.53, 7.15],
            [-1.06, -1.53, 7.15],
            [-1.38, -1.53, 7.15],
            [-1.69, -1.53, 7.15],
            [-2.00, -1.53, 7.15],
            [-2.31, -1.53, 7.15],
        ]

        self.obj_cfgs_list = []

        self.bot_rack_height = 1.80
        self.mid_rack_height = 2.0
        self.top_rack_height = 2.3

        #####
        # dishwasher_init_pos [ 1.92471698 -2.27981224  0.        ]

        ### Setup objects for placement testing
        self.OBJECT_PLACEMENT_NAMES = []
        self.OBJECT_PLACEMENT_SUFFIX = "place"
        self.OBJECT_PLACEMENT_POSITIONS = [
            (1.7, -2.5, 2.4),
            (1.9, -2.5, 2.4),
            (2.1, -2.5, 2.4),
            (2.3, -2.5, 2.4),
            (1.7, -2.7, 2.4),
            (1.9, -2.7, 2.4),
            (2.1, -2.7, 2.4),
            (2.3, -2.7, 2.4),
        ]
        print("self.spawn_objects", self.spawn_objects)
        for tableware_dict in self.spawn_objects:
            RACK = tableware_dict["rack"]
            OBJECT_GRP = tableware_dict["object_grp"]
            OBJECT_TYPE = tableware_dict["object_type"]
            NUM_OBJECTS = tableware_dict["num"]
            OBJECT_IDX = tableware_dict["n_placed"]
            OBJECT_ID = tableware_dict["id"]
            rotation = ["xyz", 0, 0, 0] #np.pi/2

            object_name = f"{OBJECT_TYPE}_{OBJECT_IDX}_{self.OBJECT_PLACEMENT_SUFFIX}_{OBJECT_ID}"
            # self.OBJECT_PLACEMENT_NAMES.append(object_name)
            tableware_dict['sim_name'] = object_name
            self.obj_cfgs_list.append(
                    dict(
                        name=object_name,
                        obj_groups=OBJECT_GRP,
                        placement=dict(
                            fixture=self.dishwasher,
                            pos=self.OBJECT_PLACEMENT_POSITIONS[OBJECT_IDX],
                            margin=0.01,
                            ensure_valid_placement=True,
                            # size=(0.8, 0.8),
                            rotation=[0, 0, 0],
                            rotation_axis=rotation[0],
                            # rotation=[(-3 * np.pi / 8, -np.pi / 4), (np.pi / 4, 3 * np.pi / 8)],
                            # rotation=rotation[1],#np.pi, # add slight over rotation to slide in easier
                            # rotation_axis=rotation[0],
                        ),
                    )
                )
        

        # rotation = ["xyz", 0, 0, 0] #np.pi/2
        # self.obj_cfgs_list.append(
        #         dict(
        #             name=f"small_plate_1_place",
        #             obj_groups="small_plate_1",
        #             placement=dict(
        #                 fixture=self.dishwasher,
        #                 pos=(2.0, -2.5, 1.0),
        #                 margin=0.001,
        #                 ensure_valid_placement=True,
        #                 # size=(0.8, 0.8),
        #                 rotation=[0, 0, 0],
        #                 rotation_axis=rotation[0],
        #                 # rotation=[(-3 * np.pi / 8, -np.pi / 4), (np.pi / 4, 3 * np.pi / 8)],
        #                 # rotation=rotation[1],#np.pi, # add slight over rotation to slide in easier
        #                 # rotation_axis=rotation[0],
        #             ),
        #         )
        #     )


        #####

        # bot_rack_gt_world_positions = self.convert_pos_to_world_coord(bot_plate_positions, self.dishwasher_init_pos, self.bot_rack_height, 0.1)
        # logger.info(f"bot_rack_gt_world_positions {bot_rack_gt_world_positions}")

        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(small_plate_positions, self.dishwasher_init_pos, self.mid_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for small_plate {mid_rack_gt_world_positions}")

        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(glass_cup_positions, self.dishwasher_init_pos, self.mid_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for glass_cups {mid_rack_gt_world_positions}")

        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(teacoffee_cup_positions, self.dishwasher_init_pos, self.mid_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for teacoffee_cups {mid_rack_gt_world_positions}")
        
        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(mug_positions, self.dishwasher_init_pos, self.mid_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for mugs {mid_rack_gt_world_positions}")

        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(utensil_positions_l, self.dishwasher_init_pos, self.top_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for spoons {mid_rack_gt_world_positions}")

        # mid_rack_gt_world_positions = self.convert_pos_to_world_coord(utensil_positions_r, self.dishwasher_init_pos, self.top_rack_height, 0.1)
        # logger.info(f"mid_rack_gt_world_positions for forks {mid_rack_gt_world_positions}")

        # rotation = ["xyz", -np.pi/2, 0, 0]
        # # self.num_bot_plates = self.random_place_object("bot",
        # #     "medium_plate", rotation, bot_plate_positions, 
        # #     self.bot_rack_height, 13, 13, pos_random=1e-5, rot_random=1e-5)
        # self.num_bot_plates = self.random_place_multiobject("bot", "medium_plate",
        #     ["medium_plate_1", "medium_plate_2"], rotation, bot_plate_positions, 
        #     self.bot_rack_height, 0, len(bot_plate_positions)-1, 
        #     pos_random=0.007, rot_random=0.06) #pos_random=0.009, rot_random=0.06
        
        rotation = ["xyz", -np.pi/2, 0, 0] #np.pi/2
        # ["small_plate_1", "small_plate_2", "small_plate_3"]
        self.num_mid_small_plates = self.random_place_multiobject("mid", "small_plate",
            ["small_plate_1", "small_plate_2", "small_plate_3"], rotation, 
            small_plate_positions, self.mid_rack_height+0.22, 0, len(small_plate_positions)-1,
            pos_random=2e-3, rot_random=2e-3)
        
        rotation = ["y", np.pi]
        self.num_mid_glass_cups = self.random_place_multiobject("mid", "glass_cup",
            ["glass_cup_1", "glass_cup_2"], rotation, glass_cup_positions, self.mid_rack_height, 
            0, len(glass_cup_positions)-1,
            pos_random=5e-3, rot_random=1e-4)
        
        rotation = ["xyz", np.pi, 0, -np.pi/2]
        self.num_mid_teacoffee_cups = self.random_place_multiobject("mid", "small_cup",
            ["small_cup_1"], rotation, teacoffee_cup_positions, 
            self.mid_rack_height+0.03, 0, len(teacoffee_cup_positions)-1,
            pos_random=5e-4, rot_random=1e-2)

        rotation = ["xyz", -np.pi, 0, np.pi/2] #np.pi
        self.num_mid_mugs = self.random_place_multiobject("mid", "mug",
            ["mug_1", "mug_2", "mug_13"], rotation, mug_positions, 
            self.mid_rack_height+0.1, 0, len(mug_positions)-1, 
            pos_random=1e-3, rot_random=1e-2)
        # all valid mugs ["mug_1", "mug_2", "mug_5", "mug_13"]
        
        # saucer: plate 3, plate 2, plate 0??, plate 12, plate 14, plate 17??

        # # add utensils to top rack
        # rotation = ["xyz", np.pi/2-0.01, 0, np.pi/2]
        # self.num_top_spoons = self.random_place_multiobject("top", "spoon",
        #     ["spoon_1", "spoon_2", "spoon_3"], rotation, utensil_positions_l, self.top_rack_height,
        #      0, len(utensil_positions_l)-1,
        #     pos_random=1e-3, rot_random=3e-2)
        
        # rotation = ["xyz", np.pi/2, 0, -np.pi/2]
        # self.num_top_forks = self.random_place_multiobject("top", "fork",
        #     ["fork_3", "fork_4"], rotation, utensil_positions_r, self.top_rack_height,
        #      0, len(utensil_positions_r)-1,
        #     pos_random=1e-3, rot_random=3e-2)

        """bottom plate poses relative to dishwasher rack: -y by 90, and then z by any (radial symmetry)
        mug poses relative to dishwasher rack: x by 180, then can vary z-axis slightly (-30 to 30) (opposite is x 90, z -90)
        small plate poses relative to rack: 
        small cup poses relative to rack: y by 180, then can vary z-axis slightly (-20 to 20)
        glass cup poses relative to rack: 
            x by 180, then z-axis by any (symmetry)
            OR 
            y by 180, then z-axis by any (symmetry)
        spoon poses relative to rack: 
            facing to inside: x 180, y 90
            facing to outside: x 180, y -90
            facing up: z 180
        fork poses relative to rack: 
            facing to inside: y 90
            facing to outside: y -90
            facing up: 0 0 0
        """


        # self.num_mid_small_bowls = self.random_place_object_set(
        #     "spoon", rotation, small_bowl_positions_r, 2, len(small_bowl_positions_r))

        # self.num_mid_small_bowls = self.random_place_object_set(
        #     "spoon", rotation, small_bowl_positions_r, 2, len(small_bowl_positions_r))

        # ladle

        ####

        # x_scaling = 0.1
        # y_scaling = 0.1
        # x_start = self.dishwasher.pos[0] # -((num_cols - 1) * x_spacing) / 2
        # y_start = self.dishwasher.pos[1] + 0.54 # -((num_rows - 1) * y_spacing) / 2
        # z_start = self.dishwasher.pos[2] + 1.7

        # print("dishwasher position", self.dishwasher.pos)

        # self.num_bot_plates = random.randint(3,6)
        # random_sample_positions = random.sample(all_positions, self.num_bot_plates)


        # for i in range(len(random_sample_positions)):
        #     x, y, z = random_sample_positions[i]
        #     x -= 0.09
        #     x1 = x_start + y * y_scaling
        #     y1 = y_start + x * x_scaling
        #     z1 = z_start + 0
        #     print("i", x1, y1, z1)
        #     cfgs.append(
        #         dict(
        #             name=f"plate_{i}",
        #             obj_groups="medium_plate",
        #             placement=dict(
        #                 fixture=self.dishwasher,
        #                 pos=(x1, y1, z1),
        #                 margin=0.0,
        #                 ensure_valid_placement=False,
        #                 # size=(0.8, 0.8),
        #                 # rotation=(0, np.pi),
        #                 rotation=(np.pi/2 + 0.1),#np.pi, # add slight over rotation to slide in easier
        #                 rotation_axis="y",
        #             ),
        #         )
        #     )
        # for i in range(len(corner_positions)):
        #     x, y, z = corner_positions[i]
        #     x1 = x_start + y * y_scaling
        #     y1 = y_start + x * x_scaling
        #     z1 = z_start + 0
        #     print("i", x1, y1, z1)
        #     cfgs.append(
        #         dict(
        #             name=f"cup_{i}",
        #             obj_groups="lime",
        #             placement=dict(
        #                 fixture=self.dishwasher,
        #                 pos=(x1, y1, z1),
        #                 rotation=0,#np.pi,
        #                 rotation_axis="x",
        #             ),
        #         )
        #     )

        # for row in range(num_rows):
        #     for col in range(num_cols):
        #         # Randomize position within a small range above each rack slot
        #         x = x_start #+ col * x_spacing #+ np.random.uniform(-0.01, 0.01)
        #         y = y_start #+ row * y_spacing #+ np.random.uniform(-0.01, 0.01)
        #         z = z_start # height above rack, adjust as needed

        #         # # Randomize orientation: upright with some tilt
        #         # rot_x = np.random.uniform(-0.1, 0.1)  # small tilt
        #         # rot_y = np.random.uniform(-0.1, 0.1)
        #         # rot_z = np.random.uniform(0, 2 * np.pi)  # random in-plane rotation

        #         cfgs.append(
        #             dict(
        #                 name=f"plate_{row}_{col}",
        #                 obj_groups="plate",
        #                 placement=dict(
        #                     fixture=self.counter,
        #                     # size=(1.0, 0.50), -- size seems to be related to the (x,y) sampling range
        #                     pos=(x, y, z),
        #                     rotation=np.pi/2,
        #                     rotation_axis="x",
        #                 ),
        #             )
        #         )
        # cfgs.append(
        #     dict(
        #         name="mug_1",
        #         obj_groups="mug",
        #         placement=dict(
        #             fixture=self.counter,
        #             # size=(1.0, 0.50), -- size seems to be related to the (x,y) sampling range
        #             pos=(x_start-0.3, y_start-0.2, z_start),
        #             rotation=np.pi,
        #             rotation_axis="x",
        #         ),
        #     )
        # )
        # cfgs.append(
        #     dict(
        #         name="cup_1",
        #         obj_groups="cup",
        #         placement=dict(
        #             fixture=self.counter,
        #             # size=(1.0, 0.50), -- size seems to be related to the (x,y) sampling range
        #             pos=(x_start+0.3, y_start+0.2, z_start),
        #             rotation=np.pi,
        #             rotation_axis="x",
        #         ),
        #     )
        # )

        # cfgs.append(
        #     dict(
        #         name="coffee_cup_1",
        #         obj_groups="coffee_cup",
        #         placement=dict(
        #             fixture=self.counter,
        #             # size=(1.0, 0.50), -- size seems to be related to the (x,y) sampling range
        #             pos=(x_start+0.5, y_start+0.2, z_start),
        #             rotation=np.pi,
        #             rotation_axis="x",
        #         ),
        #     )
        # )
        #TODO: Get smaller plate model
        #TODO: Put regular plates on bottom rack
        #TODO: Put utensils on top rack

        return self.obj_cfgs_list

    def convert_pos_to_world_coord(self, positions: list, ref_body_pos, height=0, scaling=1):
        """positions is a list (nx3), with x, y, z in each row"""
        if len(positions) == 0:
            return []
        pos_np = np.array(positions, dtype=np.float32)
        # print("pos_np", pos_np)
        world_positions = np.zeros_like(pos_np, dtype=np.float32)
        world_positions[:,0] = ref_body_pos[0] + pos_np[:,1]*scaling
        world_positions[:,1] = ref_body_pos[1] + 0.52 - pos_np[:,0]*scaling
        world_positions[:,2] = ref_body_pos[2] + height
        # logger.info("world_positions", world_positions)

        return world_positions.tolist()

    def random_place_object(self, rack, object_type, rotation, positions, 
                            height, min, max,
                            pos_random=0.003, rot_random=0.03):
        x_scaling = 0.1
        y_scaling = 0.1
        x_start = self.dishwasher_init_pos[0]
        y_start = self.dishwasher_init_pos[1] + 0.52#+ 0.54
        z_start = self.dishwasher_init_pos[2] + height

        # print("dishwasher position", self.dishwasher_init_pos)

        num_objects = random.randint(min, max)
        # random_sample_positions = random.sample(positions, num_objects)
        # print("random_place_object() for", object_type)
        # print(type(self.obj_cfgs_list))

        # sample_set = set(random_sample_positions)
        # remaining_positions = [p for p in positions if p not in sample_set]

        indices = list(range(len(positions)))
        chosen_idx = set(random.sample(indices, num_objects))
        # print("indices", indices)
        # print("chosen_idx", chosen_idx)

        random_sample_positions = [positions[i] for i in chosen_idx]
        remaining_positions = [positions[i] for i in indices if i not in chosen_idx]
        logger.info(f"random_sample_positions {random_sample_positions}")
        # print("remaining_positions", remaining_positions)
        
        sample_poses_world = self.convert_pos_to_world_coord(random_sample_positions, self.dishwasher_init_pos, height, 0.1)
        remaining_poses_world = self.convert_pos_to_world_coord(remaining_positions, self.dishwasher_init_pos, height, 0.1)

        self.json_data[f'{rack}_meta']["open_positions"] = remaining_poses_world
        self.json_data[f'{rack}_meta']["occupied_positions"] = sample_poses_world

        for i in range(num_objects):
            x, y, z = random_sample_positions[i]
            x1 = x_start + (y + np.random.uniform(-pos_random, pos_random)) * y_scaling
            y1 = y_start - (x + np.random.uniform(-pos_random, pos_random)) * x_scaling
            z1 = z_start + 0
            print("i", x1, y1, z1)
            
            if len(rotation) == 2:
                applied_rot = rotation[1] + np.random.uniform(-rot_random, rot_random)
            else:
                applied_rot = [rotation[1] + np.random.uniform(-rot_random, rot_random),
                               rotation[2] + np.random.uniform(-rot_random, rot_random), 
                               rotation[3] + np.random.uniform(-rot_random, rot_random)]

            self.obj_cfgs_list.append(
                dict(
                    name=f"{object_type}_{i}",
                    obj_groups=object_type,
                    placement=dict(
                        fixture=self.dishwasher,
                        pos=(x1, y1, z1),
                        margin=0.001,
                        ensure_valid_placement=True,
                        # size=(0.8, 0.8),
                        rotation=applied_rot,
                        rotation_axis=rotation[0],
                        # rotation=[(-3 * np.pi / 8, -np.pi / 4), (np.pi / 4, 3 * np.pi / 8)],
                        # rotation=rotation[1],#np.pi, # add slight over rotation to slide in easier
                        # rotation_axis=rotation[0],
                    ),
                )
            )
        
        return num_objects

    def random_place_multiobject(self, rack, obj_grp, object_types, rotation, positions, 
                            height, min, max,
                            pos_random=0.003, rot_random=0.03):
        """
        Docstring for random_place_multiobject
        
        :param self: Description
        :param rack: Description
        :param object_types: List of object types (refer to kitchen_objects.py)
        :param rotation: Description
        :param positions: Description
        :param height: Description
        :param min: Description
        :param max: Description
        :param pos_random: Description
        :param rot_random: Description
        """
        x_scaling = 0.1
        y_scaling = 0.1
        x_start = self.dishwasher_init_pos[0]
        y_start = self.dishwasher_init_pos[1] + 0.52#+ 0.54
        z_start = self.dishwasher_init_pos[2] + height
        # print("dishwasher position", self.dishwasher_init_pos)

        num_objects = random.randint(min, max)
        # random_sample_positions = random.sample(positions, num_objects)
        # print("random_place_object() for", object_type)
        # print(type(self.obj_cfgs_list))

        # sample_set = set(random_sample_positions)
        # remaining_positions = [p for p in positions if p not in sample_set]

        indices = list(range(len(positions)))
        chosen_idx = set(random.sample(indices, num_objects))
        # print("indices", indices)
        # print("chosen_idx", chosen_idx)

        random_sample_positions = [positions[i] for i in chosen_idx]
        remaining_positions = [positions[i] for i in indices if i not in chosen_idx]
        logger.info(f"{object_types}, {rack} rack, random_sample_positions {random_sample_positions}")
        # print("remaining_positions", remaining_positions)
        
        sample_poses_world = self.convert_pos_to_world_coord(random_sample_positions, self.dishwasher_init_pos, height, 0.1)
        remaining_poses_world = self.convert_pos_to_world_coord(remaining_positions, self.dishwasher_init_pos, height, 0.1)
        # print("sample_poses_world", type(sample_poses_world))
        self.json_data[f'{rack}_meta'][f'{obj_grp}'] = {}
        # self.json_data[f'{rack}_meta'][f'{object_types[0]}']["open_positions"] = remaining_poses_world
        self.json_data[f'{rack}_meta'][f'{obj_grp}']["occupied_positions"] = sample_poses_world

        for i in range(num_objects):
            # pick random object type from multiple options
            object_type = random.choice(object_types)
            # print("Selected object type:", object_type)

            x, y, z = random_sample_positions[i]
            x += self.offsets[object_type][0]
            y += self.offsets[object_type][1]
            z = self.offsets[object_type][2]
            x1 = x_start + (y + np.random.uniform(-pos_random, pos_random)) * y_scaling
            y1 = y_start - (x + np.random.uniform(-pos_random, pos_random)) * x_scaling
            z1 = z_start + (z*0.1)
            # print("i", x1, y1, z1)
            
            if len(rotation) == 2:
                applied_rot = rotation[1] + np.random.uniform(-rot_random, rot_random)
            else:
                applied_rot = [rotation[1] + self.rot_offsets[object_type][0] + np.random.uniform(-rot_random, rot_random),
                               rotation[2] + self.rot_offsets[object_type][1] + np.random.uniform(-rot_random, rot_random), 
                               rotation[3] + self.rot_offsets[object_type][2] + np.random.uniform(-rot_random, rot_random)]

            self.obj_cfgs_list.append(
                dict(
                    name=f"{object_type}_{i}",
                    obj_groups=object_type,
                    placement=dict(
                        fixture=self.dishwasher,
                        pos=(x1, y1, z1),
                        margin=0.001,
                        ensure_valid_placement=True,
                        # size=(0.8, 0.8),
                        rotation=applied_rot,
                        rotation_axis=rotation[0],
                        # rotation=[(-3 * np.pi / 8, -np.pi / 4), (np.pi / 4, 3 * np.pi / 8)],
                        # rotation=rotation[1],#np.pi, # add slight over rotation to slide in easier
                        # rotation_axis=rotation[0],
                    ),
                )
            )
        
        return num_objects


    def _get_obj_cfgs_temp(self):
        """
        Get the object configurations for the dishwasher tasks. This includes the object placement configurations.
        Pick/Place dishware from dishwasher based on the behavior.

        Returns:
            list: List of object configurations.
        """
        cfgs = []
        if self.behavior == "dishwasher_pick":
            # cfgs.append(
            #     dict(
            #         name="obj",
            #         obj_groups="mug",
            #         placement=dict(
            #             fixture=self.counter,
            #             sample_region_kwargs=dict(
            #                 ref=self.dishwasher,
            #             ),
            #             size=(0.30, 0.40),
            #             pos=("ref", -1.0),
            #             rotation=[np.pi / 4, np.pi / 2],
            #         ),
            #     )
            # )

            # cfgs.append(
            #     dict(
            #         name="obj",
            #         obj_groups="bowl",
            #         placement=dict(
            #             fixture=self.counter,
            #             sample_region_kwargs=dict(
            #                 ref=self.dishwasher,
            #             ),
            #             size=(0.30, 0.40),
            #             pos=("ref", -1.0),
            #             rotation=[np.pi / 4, np.pi / 2],
            #         ),
            #     )
            # )

            cfgs.append(
                dict(
                    name="obj",
                    obj_groups="plate",
                    placement=dict(
                        fixture=self.dishwasher,
                        # sample_region_kwargs=dict(
                        #     ref=self.dishwasher,
                        # ),
                        size=(0.30, 0.40),
                        pos=(1.0, 1.0),
                        # pos=("ref", 2.0),
                        rotation=[0, np.pi / 2],
                        # try_to_place_in=self.dishwasher
                    ),
                )
            )
            # obj_groups are folder names from robocasa\robocasa\models\assets\objects\objaverse I think
            # fork, spoon, cup, 
        elif self.behavior == "dishwasher_place":
            cfgs.append(
                dict(
                    name="obj",
                    obj_groups="mug",
                    placement=dict(
                        fixture=self.coffee_machine,
                        ensure_object_boundary_in_range=False,
                        margin=0.0,
                        ensure_valid_placement=False,
                        rotation=(np.pi / 8, np.pi / 4),
                    ),
                )
            )
        else:
            raise NotImplementedError

        return cfgs

    def _check_success(self):
        """
        Check if the dishwasher task is successful.
        --------This includes checking if the gripper is far from the object and the object is in corretly placed
        on the desired fixture (counter or coffee machine).
        """
        # print("check success not yet implemented")
        return False
        # gripper_obj_far = OU.gripper_obj_far(self)

        # if self.behavior == "counter_to_machine":
        #     contact_check = self.coffee_machine.check_receptacle_placement_for_pouring(
        #         self, "obj"q
        #     )
        # elif self.behavior == "machine_to_counter":
        #     contact_check = OU.check_obj_fixture_contact(self, "obj", self.counter)
        # return contact_check and gripper_obj_far


class DishwasherPick(PnPDishwasher):
    """
    Class encapsulating the coffee setup task. Pick the mug from the counter and place it under the coffee machine dispenser.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(behavior="dishwasher_pick", *args, **kwargs)


class DishwasherPlace(PnPDishwasher):
    """
    Class encapsulating the coffee serve task. Pick the mug from under the coffee machine dispenser and place it on the counter.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(behavior="dishwasher_place", *args, **kwargs)
