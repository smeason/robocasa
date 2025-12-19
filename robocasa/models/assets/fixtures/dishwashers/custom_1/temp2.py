import numpy as np
import mujoco
import os

here = os.path.dirname(__file__)
xml_path = os.path.join(here, "model.xml")
model = mujoco.MjModel.from_xml_path(xml_path)

# get the mesh vertices (flat array)
print("number of meshes", model.nmesh)
mesh_id = 0     # washer_body mesh
start = model.mesh_vertadr[mesh_id]
count = model.mesh_vertnum[mesh_id]

verts = model.mesh_vert[start:start+count].reshape(-1, 3)

# bounding box in mesh-local coordinates
min_corner = verts.min(axis=0)
max_corner = verts.max(axis=0)
print("Local bbox:", min_corner, max_corner)

print("dimensions:", max_corner - min_corner)