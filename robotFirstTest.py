
import robocasa

# import inspect
# import importlib.util
# from pathlib import Path
# def _get_robocasa_root():
#     # Prefer inspect for normal packages, but fall back for namespace packages / installed cases.
#     try:
#         return Path(inspect.getfile(robocasa)).resolve().parent
#     except TypeError:
#         spec = importlib.util.find_spec("robocasa")
#         if spec and getattr(spec, "origin", None):
#             return Path(spec.origin).resolve().parent
#         if hasattr(robocasa, "__file__") and robocasa.__file__:
#             return Path(robocasa.__file__).resolve().parent
#         # Last-resort: assume repo layout relative to this file (robocasa/.../utils/texture_swap.py)
#         return Path(__file__).resolve().parents[2]

# ROB_PACKAGE_ROOT = _get_robocasa_root()
# ASSETS_ROOT = ROB_PACKAGE_ROOT / "models" / "assets"
# GENERATIVE_TEXTURES_ROOT = ASSETS_ROOT / "generative_textures"

from robocasa.environments import ALL_KITCHEN_ENVIRONMENTS
from robocasa.utils.env_utils import create_env, run_random_rollouts
import numpy as np




# choose random task
env_name = np.random.choice(list(ALL_KITCHEN_ENVIRONMENTS))

env = create_env(
    env_name=env_name,
    render_onscreen=True,
    seed=0, # set seed=None to run unseeded
)

# reset the environment
env.reset()

# get task language
lang = env.get_ep_meta()["lang"]
print("Instruction:", lang)

for i in range(500):
    action = np.random.randn(*env.action_spec[0].shape) * 0.1
    obs, reward, done, info = env.step(action)  # take action in the environment
    env.render()  # render on display