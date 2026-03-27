import numpy as np
import robosuite as suite
# from robosuite.utils.transform_utils import euler2quat
from scipy.spatial.transform import Rotation as R

# -------------------------
# 1. Load a robot arm environment
# -------------------------
env = suite.make(
    "Lift",            # simple pick/lift task
    robots="Panda",    # 7-DOF Franka Panda arm
    has_renderer=True,
    has_offscreen_renderer=False,
    use_camera_obs=False
)
sim = env.sim

# -------------------------
# 2. Define collision checker
# -------------------------
def is_collision(q):
    sim.data.qpos[:] = q
    sim.forward()
    for i in range(sim.data.ncon):  # mujoco contacts
        contact = sim.data.contact[i]
        if contact.geom1 < sim.model.ngeom or contact.geom2 < sim.model.ngeom:
            return True
    return False

# -------------------------
# 3. Simple RRT in joint space
# -------------------------
def rrt(q_start, q_goal, n_iter=1000, step_size=0.1):
    nodes = [q_start]
    parents = {0: None}

    for it in range(n_iter):
        q_rand = np.random.uniform(env.robot.arm_dof_lower_limits,
                                   env.robot.arm_dof_upper_limits)
        # find nearest node
        dists = [np.linalg.norm(q - q_rand) for q in nodes]
        nearest_idx = np.argmin(dists)
        q_near = nodes[nearest_idx]

        # move step_size toward q_rand
        direction = q_rand - q_near
        norm = np.linalg.norm(direction)
        if norm > step_size:
            direction = direction / norm * step_size
        q_new = q_near + direction

        if not is_collision(q_new):
            nodes.append(q_new)
            parents[len(nodes) - 1] = nearest_idx

            # check if close to goal
            if np.linalg.norm(q_new - q_goal) < step_size:
                # build path
                path = [q_goal]
                idx = len(nodes) - 1
                while idx is not None:
                    path.append(nodes[idx])
                    idx = parents[idx]
                return path[::-1]  # reverse path
    return None

# -------------------------
# 4. Set start and goal
# -------------------------
q_start = env.robots[0].default_joint_pos
# simple target: raise end-effector 0.2m up
ee_pos = env.robots[0].get_ee_pos()
goal_pos = ee_pos + np.array([0, 0, 0.2])

# simple IK solver for Panda arm
# q_goal = env.robot.inverse_kinematics(goal_pos, ori=euler2quat([0, np.pi, 0]))
q_goal = env.robots[0].inverse_kinematics(goal_pos, ori=R.from_euler('xyz', [0, np.pi, 0], degrees=True).as_quat())

# -------------------------
# 5. Plan path
# -------------------------
path = rrt(q_start, q_goal)
if path is None:
    print("No path found")
else:
    print(f"Path length: {len(path)}")

    # -------------------------
    # 6. Execute in simulation
    # -------------------------
    for q in path:
        env.robots[0].set_joint_positions(q)
        env.sim.step()
        env.render()