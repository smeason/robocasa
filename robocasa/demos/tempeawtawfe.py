import numpy as np

joint_limits = np.array([[-2,2], [-2,2], [-2,2], [-2,2], [-2,2], [-2,2], [-2,2]])
print(joint_limits.shape)
q_rand = np.random.uniform(joint_limits[:,0], joint_limits[:,1], size=7)
print(q_rand)