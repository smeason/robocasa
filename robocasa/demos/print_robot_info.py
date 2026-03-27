
def print_robot_controller_and_action_limits(env):
    for robot in env.robots:
        print("Robot:", robot.name)
        print("  action_dim:", robot.action_dim)
        
        # Safely inspect the composite controller
        cc = robot.composite_controller
        print("  CompositeController type:", type(cc).__name__)
        
        # Check action limits shape (tells you total dim)
        print("  action_limits shape:", cc.action_limits[0].shape)
        
        # Iterate part controllers safely
        if hasattr(cc, 'part_controllers'):
            for part_name, controller in cc.part_controllers.items():
                dim = getattr(controller, 'control_dim', 
                    getattr(controller, 'action_dim',
                    getattr(controller, 'output_max', None)))
                print(f"  [{part_name}] type: {type(controller).__name__}, control_dim: {dim}")

    """ Sample
    Robot: PandaOmron
    action_dim: 11
    CompositeController type: CompositeController
    action_limits shape: (11,)
    [right] type: OperationalSpaceController, control_dim: 6
    [right_gripper] type: SimpleGripController, control_dim: 3
    [base] type: MobileBaseJointVelocityController, control_dim: 3
    [torso] type: JointPositionController, control_dim: 1
    """

def print_ee_pose(env):
    print("EE POSE", env.robots[0].recent_ee_pose)

def print_robot_model(env):
    robot_model = env.robots[0].robot_model
    print("robot_model", robot_model)
    print("robot", env.robots[0])

def print_available_bodies(env):
    print("Available bodies:")
    for i, body_name in enumerate(env.sim.model.body_names):
        print(f"  [{i}] {body_name}")

# def print_available_joints(env):
#     print("Available joints:")
#     for i, joint_name in enumerate(env.sim.model.joint_names):
#         print(f"  [{i}] {joint_name}")

def print_available_joints(env):
    print("Available joints:")
    for i in range(env.sim.model.njnt):
        name = env.sim.model.joint_id2name(i)
        print(f"  [{i}] {name}")

def print_robot_geoms(env):
    print(f"Geoms for robot:")
    for i in range(env.sim.model.ngeom):
        name = env.sim.model.geom_id2name(i)
        if "robot0" in name or "gripper" in name or "hand" in name or "mobilebase" in name:
            print(f" - {name} (ID: {i})")

def print_robot_collision_geoms(env):
    print(f"Geoms for robot:")
    for i in range(env.sim.model.ngeom):
        name = env.sim.model.geom_id2name(i)
        if "collision" in name:
            print(f" - {name} (ID: {i})")