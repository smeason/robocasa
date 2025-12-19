import trimesh
import os
here = os.path.dirname(__file__)
mesh_path = os.path.join(here, "dishwasher_body.obj")
mesh = trimesh.load(mesh_path, file_type='obj', process=False)
mins, maxs = mesh.bounds
extents = maxs - mins
print('AABB mins', mins, 'maxs', maxs, 'extents (x,y,z)', extents)

# AABB mins [-29.15052  -30.000027   0.035835] maxs [29.1507 30.     80.5728] extents (x,y,z) [58.30122  60.000027 80.536965]