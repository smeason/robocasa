"""
Collection of constants for cameras / robots / etc
in kitchen environments
"""

# default free cameras for different kitchen layouts
LAYOUT_CAMS = {
    0: dict(
        lookat=[2.26593463, -1.00037131, 1.38769295],
        distance=3.0505089839567323,
        azimuth=90.71563812375285,
        elevation=-12.63948837207208,
    ),
    1: dict(
        lookat=[2.66147999, -1.00162429, 1.2425155],
        distance=3.7958766287746255,
        azimuth=89.75784013699234,
        elevation=-15.177406642875091,
    ),
    2: dict(
        lookat=[3.02344359, -1.48874618, 1.2412914],
        distance=3.6684844368165512,
        azimuth=51.67880851867874,
        elevation=-13.302619131542388,
    ),
    # 3: dict(
    #     lookat=[11.44842548, -11.47664723, 11.24115989],
    #     distance=43.923271794728187,
    #     azimuth=227.12928449329333,
    #     elevation=-16.495686334624907,
    # ),
    4: dict(
        lookat=[1.6, -1.0, 1.0],
        distance=5,
        azimuth=89.70301806083651,
        elevation=-18.02177994296577,
    ),
    "dishwasher": dict(
        lookat=[1.5, -0.5, 0.8],  # Point towards dishwasher location
        distance=2.5,
        azimuth=90,
        elevation=-20,
    ),
}

DEFAULT_LAYOUT_CAM = {
    "lookat": [2.25, -1, 1.05312667],
    "distance": 5,
    "azimuth": 89.70301806083651,
    "elevation": -18.02177994296577,
}

CAM_CONFIGS = dict(
    DEFAULT=dict(
        robot0_agentview_center=dict(
            pos=[-0.6, 0.0, 1.15],
            quat=[
                0.636945903301239,
                0.3325185477733612,
                -0.3199238181114197,
                -0.6175596117973328,
            ],
            parent_body="mobilebase0_support",
        ),
        robot0_agentview_left=dict(
            pos=[-0.35, 0.35, 1.05], # first axis is forward/back (+ve is more forwards)
            # quat=[0.55623853, 0.29935253, -0.37678665, -0.6775092], # wxyz??
            quat=[0.5667605965458908, 0.23184006516687378, -0.33751662167457247, -0.7149231710329085], # wxyz??
            camera_attribs=dict(fovy="60"),
            parent_body="mobilebase0_support",
        ),
        robot0_agentview_right=dict(
            pos=[-0.35, -0.35, 1.05], # first axis is forward/back (+ve is more forwards)
            # quat=[
            #     0.6775091886520386,
            #     0.3767866790294647,
            #     -0.2993525564670563,
            #     -0.55623859167099,
            # ], # wxyz order
            quat=[
                0.7334374415643078,
                0.31847890710375604,
                -0.23188829145773285,
                -0.5539571511646124,
            ],
            camera_attribs=dict(fovy="60"),
            parent_body="mobilebase0_support",
        ),
        robot0_frontview=dict(
            pos=[-0.50, 0, 0.95],
            quat=[
                0.6088936924934387,
                0.3814677894115448,
                -0.3673907518386841,
                -0.5905545353889465,
            ],
            camera_attribs=dict(fovy="60"),
            parent_body="mobilebase0_support",
        ),
        robot0_eye_in_hand=dict(
            pos=[0.05, 0, 0],
            quat=[0, 0.707107, 0.707107, 0],
            parent_body="robot0_right_hand",
        ),
        dishwasher_view=dict(
            pos=[-1.0, 0, 1.3],
            quat=[0.0, 0.0, 0.0, 1.0],  # Rotate to face dishwasher
            camera_attribs=dict(mode="targetbody", target="dishwasher_island_group_body", fovy="90"),
            parent_body="dishwasher_island_group_body",
        ),
        dishwasher_top_rack_view=dict(
            pos=[-0.4, 0, 1.0], # x is front-back direction relative to dishwasher, y is side-to-side, z is up and down
            # later can change z to use top_rack z position
            quat=[0.0, 1.0, 0.0, 0.0],  # Rotate to face dishwasher
            camera_attribs=dict(mode="targetbodycom", target="dishwasher_island_group_top_rack", fovy="90"),
            parent_body="dishwasher_island_group_top_rack",
            range_x=(-0.1, -0.37),
            range_y=(-0.4, 0.4),
            range_z=(1.07, 1.24),
        ),
        dishwasher_mid_rack_view=dict(
            pos=[-0.4, 0, 0.82],
            quat=[0.0, 1.0, 0.0, 0.0],  # Rotate to face dishwasher
            camera_attribs=dict(mode="targetbodycom", target="dishwasher_island_group_mid_rack", fovy="90"),
            parent_body="dishwasher_island_group_mid_rack",
            range_x=(-0.1, -0.37),
            range_y=(-0.4, 0.4),
            range_z=(0.97, 1.12),
        ),
        dishwasher_bot_rack_view=dict(
            pos=[-0.4, 0, 0.6],
            quat=[0.0, 1.0, 0.0, 0.0],  # Rotate to face dishwasher
            camera_attribs=dict(mode="targetbodycom", target="dishwasher_island_group_bot_rack", fovy="75"),
            parent_body="dishwasher_island_group_bot_rack",
            range_x=(-0.3, -0.37),
            range_y=(-0.40, 0.40),
            range_z=(0.75, 0.87),
            range_x_side=(-0.1, -0.3),
            range_y_side=(-0.45, 0.45),
            range_z_side=(0.80, 0.92),
            range_y_threshold=0.3,
        ),
    ),
    ### Add robot specific configs here ####
    PandaMobile=dict(),
    GR1FixedLowerBody=dict(),
)


def deep_update(d, u):
    """
    Copied from https://stackoverflow.com/a/3233356
    """
    import collections

    for k, v in u.items():
        if isinstance(v, collections.abc.Mapping):
            d[k] = deep_update(d.get(k, {}), v)
        else:
            d[k] = v
    return d


def get_robot_cam_configs(robot):
    from copy import deepcopy

    default_configs = deepcopy(CAM_CONFIGS["DEFAULT"])
    robot_specific_configs = deepcopy(CAM_CONFIGS.get(robot, {}))
    return deep_update(default_configs, robot_specific_configs)
