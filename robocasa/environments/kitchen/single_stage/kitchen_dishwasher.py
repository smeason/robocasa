import numpy as np
import random

from robocasa.environments.kitchen.kitchen import *
from robocasa.models.fixtures import DishwasherCustom

class PnPDishwasher(Kitchen):
    """
    Class encapsulating the atomic pick and place dishwasher tasks.

    Args:
        behavior (str): "dishwasher_pick" or "dishwasher_place". Used to define the desired
            pick and place behavior for the task.
    """

    def __init__(self, behavior="dishwasher_pick", *args, **kwargs):
        self.behavior = behavior
        self.num_bot_plates = 0
        self.num_mid_plates = 0
        self.num_mid_cups = 0
        self.num_top_utensils = 0
        super().__init__(*args, **kwargs)

    def _setup_kitchen_references(self):
        """
        Setup the kitchen references for the dishwasher tasks.
        """
        super()._setup_kitchen_references()
        self.dishwasher = self.get_fixture(FixtureType.DISHWASHER_CUSTOM)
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
        self.init_robot_base_pos = self.sink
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
        self.dishwasher.open_bot_rack(env=self, frac=self.rng)
        # if self.behavior == "open":
        #     self.drawer.set_door_state(min=0.0, max=0.0, env=self, rng=self.rng)
        # elif self.behavior == "close":
        #     self.drawer.set_door_state(min=0.90, max=1.0, env=self, rng=self.rng)
        # set the door state then place the objects otherwise objects initialized in opened drawer will fall down before the drawer is opened
        super()._reset_internal()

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

        print("OBJECT PLACEMENTS FINAL*****", object_placements)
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
        print("DISHWASHER PLACEMENT")
        placement_initializer = SequentialCompositeSampler(
            name="SceneSampler", rng=self.rng
        )
        # placement_initializer = UniformRandomSampler(
        #     name="SceneSampler", rng=self.rng
        # )

        for (obj_i, cfg) in enumerate(cfg_list):
            # determine which object is being placed
            if cfg["type"] == "fixture":
                mj_obj = self.fixtures[cfg["name"]]
            elif cfg["type"] == "object":
                mj_obj = self.objects[cfg["name"]]
            else:
                raise ValueError

            placement = cfg.get("placement", None)
            if placement is None:
                print("PLACEMENT IS EMPTY*******")
                continue

            print("PLACEMENT CONFIG", placement)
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
                    ensure_object_boundary_in_range=placement.get(
                        "ensure_object_boundary_in_range", False
                    ),
                    ensure_valid_placement=placement.get(
                        "ensure_valid_placement", False
                    ),
                    reference_pos=position,
                    reference_rot=rotation,
                    z_offset=0,
                    rng=self.rng,
                    rotation_axis=placement.get("rotation_axis", "z"),
                ),
                sample_args=placement.get("sample_args", None),
            )


        return placement_initializer

    def _get_obj_cfgs(self):

        all_positions = [[-1.73, 1.37, 2.5], 
                        [-1.21, 1.37, 2.5], 
                        [-0.71, 1.37, 2.5], 
                        [-0.18, 1.37, 2.5], 
                        [0.36, 1.37, 2.5], 
                        [0.87, 1.37, 2.5], 
                        [1.39, 1.37, 2.5], 
                        [-1.73, -1.37, 2.5],
                        [-1.21, -1.37, 2.5],
                        [-0.71, -1.37, 2.5],
                        [-0.18, -1.37, 2.5],
                        [0.36, -1.37, 2.5],
                        [0.87, -1.37, 2.5],
                        [1.39, -1.37, 2.5]]

        all_positions_old = [
                        [-1.73,   0.87,  2.5],
                        [-1.21,   0.87,  2.5],
                        [-0.71,   0.87,  2.5],
                        [0.36,    0.87,  2.5],
                        [0.87,    0.87,  2.5],
                        [1.39,    0.87,  2.5],

                        [-1.73,   1.87,  2.5],
                        [-1.21,   1.87,  2.5],
                        [-0.71,   1.87,  2.5],
                        [0.36,    1.87,  2.5],
                        [0.87,    1.87,  2.5],
                        [1.39,    1.87,  2.5],

                        [-1.73,   -0.87, 2.5],
                        [-1.21,   -0.87, 2.5],
                        [-0.71,   -0.87, 2.5],
                        [0.36,    -0.87, 2.5],
                        [0.87,    -0.87, 2.5],
                        [1.39,    -0.87, 2.5],

                        [-1.73,   -1.87, 2.5],
                        [-1.21,   -1.87, 2.5],
                        [-0.71,   -1.87, 2.5],
                        [0.36,    -1.87, 2.5],
                        [0.87,    -1.87, 2.5],
                        [1.39,    -1.87, 2.5]]

        corner_positions = [[-1.73, 1.87, 2.5], [1.39, 1.87, 2.5], [-1.73, -1.87, 2.5], [1.39, -1.87, 2.5], 
                            [-0.71, -0.87, 2.5], [0.36, -0.87, 2.5], [-0.71, 0.87, 2.5], [0.36, 0.87, 2.5]]

        cfgs = []
        num_rows = 1
        num_cols = 1
        x_scaling = 0.1
        y_scaling = 0.1
        # scaling = 0.09
        # x_spacing = 0.2
        # y_spacing = 0.2
        # z_spacing = 0.2
        x_start = self.dishwasher.pos[0] # -((num_cols - 1) * x_spacing) / 2
        y_start = self.dishwasher.pos[1] + 0.54 # -((num_rows - 1) * y_spacing) / 2
        z_start = self.dishwasher.pos[2] + 1.7

        print("dishwasher position", self.dishwasher.pos)

        self.num_bot_plates = random.randint(1,4)
        random_sample_positions = random.sample(all_positions, self.num_bot_plates)


        for i in range(len(random_sample_positions)):
            x, y, z = random_sample_positions[i]
            x1 = x_start + y * y_scaling
            y1 = y_start + x * x_scaling
            z1 = z_start + 0
            print("i", x1, y1, z1)
            cfgs.append(
                dict(
                    name=f"plate_{i}",
                    obj_groups="small_plate",
                    placement=dict(
                        fixture=self.dishwasher,
                        pos=(x1, y1, z1),
                        margin=0.0,
                        ensure_valid_placement=False,
                        # size=(0.8, 0.8),
                        # rotation=(0, np.pi),
                        rotation=np.pi/2,#np.pi, # add slight over rotation to slide in easier
                        rotation_axis="y",
                    ),
                )
            )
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

        return cfgs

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
