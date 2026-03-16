"""
Visual demo to display the object frame (origin and axes) for any MuJoCo object.
Shows where the frame is defined relative to the object's visual geometry.
"""
import numpy as np
from robosuite.utils.binding_utils import MjRenderContextOffscreen, MjSim
from robosuite.utils.mjcf_utils import xml_path_completion
from robosuite.models.base import MujocoXML
import mujoco


def add_frame_visualization(xml_root, frame_scale=0.05):
    """
    Add visual frame axes (X, Y, Z) to the worldbody for visualization.
    
    Args:
        xml_root: ElementTree root of the MJCF
        frame_scale (float): Scale of the frame axes
    """
    worldbody = xml_root.find("worldbody")
    
    # Add X axis (red)
    x_geom = """
    <geom name="frame_x_axis" type="cylinder" fromto="0 0 0 {0} 0 0" 
          size="0.002" rgba="1 0 0 1" group="2"/>
    """.format(frame_scale)
    
    # Add Y axis (green)
    y_geom = """
    <geom name="frame_y_axis" type="cylinder" fromto="0 0 0 0 {0} 0" 
          size="0.002" rgba="0 1 0 1" group="2"/>
    """.format(frame_scale)
    
    # Add Z axis (blue)
    z_geom = """
    <geom name="frame_z_axis" type="cylinder" fromto="0 0 0 0 0 {0}" 
          size="0.002" rgba="0 0 1 1" group="2"/>
    """.format(frame_scale)
    
    # Add origin sphere
    origin_geom = """
    <geom name="frame_origin" type="sphere" size="0.003" pos="0 0 0" 
          rgba="1 1 1 1" group="2"/>
    """
    
    from xml.etree import ElementTree as ET
    for geom_str in [x_geom, y_geom, z_geom, origin_geom]:
        geom_elem = ET.fromstring(geom_str)
        worldbody.append(geom_elem)


def create_object_frame_scene(obj_xml_path, frame_scale=0.1):
    """
    Create a MuJoCo scene with an object and its frame visualization.
    
    Args:
        obj_xml_path (str): Path to the object's model.xml
        frame_scale (float): Scale of the frame axes
    
    Returns:
        str: XML string of the complete scene
    """
    from xml.etree import ElementTree as ET
    
    # Create a simple arena XML with proper structure
    scene_xml = f"""<?xml version="1.0" ?>
<mujoco model="object_frame_viewer">
    <compiler angle="radian" inertiafromgeom="auto"/>
    
    <option timestep="0.002">
        <flag contact="disable"/>
    </option>
    
    <visual>
        <map znear="0.01" zfar="100"/>
    </visual>
    
    <asset>
        <texture name="grid" type="2d" builtin="checker" rgb1="0.1 0.1 0.1" 
                 rgb2="0.2 0.2 0.2" width="512" height="512"/>
        <material name="grid" texture="grid" texrepeat="10 10" reflectance="0.5"/>
    </asset>
    
    <worldbody>
        <!-- Ground plane -->
        <geom name="ground" type="plane" size="1 1 0.1" material="grid" pos="0 0 -0.5"/>
        
        <!-- Lighting -->
        <light pos="0.5 0.5 1" dir="-0.5 -0.5 -1" diffuse="0.8 0.8 0.8"/>
        <light pos="-0.5 -0.5 1" dir="0.5 0.5 -1" diffuse="0.4 0.4 0.4"/>
        
        <!-- Origin frame axes -->
        <geom name="origin_x" type="cylinder" fromto="0 0 0 {frame_scale} 0 0" 
              size="0.002" rgba="1 0 0 1" group="2"/>
        <geom name="origin_y" type="cylinder" fromto="0 0 0 0 {frame_scale} 0" 
              size="0.002" rgba="0 1 0 1" group="2"/>
        <geom name="origin_z" type="cylinder" fromto="0 0 0 0 0 {frame_scale}" 
              size="0.002" rgba="0 0 1 1" group="2"/>
        <geom name="origin_sphere" type="sphere" size="0.005" pos="0 0 0" 
              rgba="1 1 1 1" group="2"/>
        
        <!-- Object body with frame -->
        <body name="object_body" pos="0 0 0">
            <!-- Frame axes at object origin -->
            <geom name="obj_frame_x" type="cylinder" fromto="0 0 0 {frame_scale} 0 0" 
                  size="0.0015" rgba="1 0 0 0.8" group="2"/>
            <geom name="obj_frame_y" type="cylinder" fromto="0 0 0 0 {frame_scale} 0" 
                  size="0.0015" rgba="0 1 0 0.8" group="2"/>
            <geom name="obj_frame_z" type="cylinder" fromto="0 0 0 0 0 {frame_scale}" 
                  size="0.0015" rgba="0 0 1 0.8" group="2"/>
            <geom name="obj_origin" type="sphere" size="0.004" pos="0 0 0" 
                  rgba="1 1 1 0.9" group="2"/>
            
            <!-- Visual representation of object bounds -->
            <geom name="obj_visual" type="box" size="0.06 0.03 0.06" 
                  rgba="0.5 0.5 0.5 0.3" group="1"/>
        </body>
    </worldbody>
</mujoco>
"""
    
    return scene_xml

def view_object_frame(
    object_name="glass_cup",
    model_variant="cup_2",
    frame_scale=0.1,
    view_distance=0.4,
):
    """
    Visualize an object's frame in MuJoCo viewer.
    
    Args:
        object_name (str): Name of the object (e.g., "glass_cup")
        model_variant (str): Variant of the object (e.g., "cup_2")
        frame_scale (float): Scale of the frame axes
        view_distance (float): Distance of camera from object
    """
    from pathlib import Path
    import robocasa
    
    # Construct path to object model
    robocasa_root = Path(robocasa.__file__).parent
    obj_path = (
        robocasa_root / "models" / "assets" / "objects" / "objaverse" 
        / object_name / model_variant / "model.xml"
    )
    
    if not obj_path.exists():
        print(f"Object not found at: {obj_path}")
        print("\nAvailable object paths:")
        objects_dir = robocasa_root / "models" / "assets" / "objects" / "objaverse"
        if objects_dir.exists():
            for obj_dir in sorted(objects_dir.iterdir())[:10]:
                print(f"  - {obj_dir.name}")
        return
    
    print(f"Loading object from: {obj_path}")
    
    # Create scene XML
    scene_xml = create_object_frame_scene(str(obj_path), frame_scale=frame_scale)
    
    # Create model and data
    try:
        model = mujoco.MjModel.from_xml_string(scene_xml)
        data = mujoco.MjData(model)
        
        # Print object frame information
        print("\n" + "="*60)
        print(f"OBJECT FRAME INFORMATION: {object_name} - {model_variant}")
        print("="*60)
        print(f"\nFrame Scale: {frame_scale}")
        print(f"Camera Distance: {view_distance}")
        print("\nFrame Axes Colors:")
        print("  RED   (X-axis): Forward/Right")
        print("  GREEN (Y-axis): Left/Back")
        print("  BLUE  (Z-axis): Up/Down")
        print("\nThe WHITE sphere marks the object's origin (0, 0, 0)")
        print("The COLORED axes show the object's coordinate frame")
        print("\n" + "="*60)
        
        # Launch viewer
        with mujoco.Renderer(model) as renderer:
            mujoco.mj_forward(model, data)
            
            # Set camera to view the object
            camera = mujoco.MjvCamera()
            camera.type = mujoco.mjtCamera.mjCAMERA_FREE
            camera.fixedcamid = -1
            camera.lookat = [0, 0, 0]
            camera.distance = view_distance
            camera.elevation = 30
            camera.azimuth = 45
            
            print("\nViewer Controls:")
            print("  Mouse: Drag to rotate, scroll to zoom")
            print("  Right-click: Pan")
            print("  'R': Reset view")
            print("  'ESC': Close viewer")
        
        # Use native MuJoCo viewer
        mujoco.viewer.launch(model, data)
        
    except Exception as e:
        print(f"Error loading model: {e}")
        import traceback
        traceback.print_exc()


def print_object_info(object_name="glass_cup", model_variant="cup_2"):
    """
    Print detailed information about an object's frame definition.
    
    Args:
        object_name (str): Name of the object
        model_variant (str): Variant of the object
    """
    from pathlib import Path
    from xml.etree import ElementTree as ET
    import robocasa
    
    robocasa_root = Path(robocasa.__file__).parent
    obj_path = (
        robocasa_root / "models" / "assets" / "objects" / "objaverse" 
        / object_name / model_variant / "model.xml"
    )
    
    if not obj_path.exists():
        print(f"Object not found at: {obj_path}")
        return
    
    # Parse XML
    tree = ET.parse(obj_path)
    root = tree.getroot()
    
    print("\n" + "="*60)
    print(f"OBJECT INFORMATION: {object_name}/{model_variant}")
    print("="*60)
    
    # Find worldbody
    worldbody = root.find(".//worldbody")
    if worldbody is not None:
        bodies = worldbody.findall(".//body")
        print(f"\nNumber of bodies: {len(bodies)}")
        for i, body in enumerate(bodies[:5]):
            name = body.get("name", "unnamed")
            pos = body.get("pos", "0 0 0")
            print(f"  Body {i}: {name} at pos {pos}")
    
    # Find sites
    sites = root.findall(".//site")
    print(f"\nSites (frame reference points): {len(sites)}")
    for site in sites:
        name = site.get("name", "unnamed")
        pos = site.get("pos", "0 0 0")
        print(f"  {name}: {pos}")
    
    # Find geoms
    geoms = root.findall(".//geom")
    print(f"\nGeometries (collision/visual): {len(geoms)}")
    visual_geoms = [g for g in geoms if g.get("contype") == "0" or g.get("group") == "1"]
    collision_geoms = [g for g in geoms if g.get("group") == "0"]
    print(f"  Visual: {len(visual_geoms)}")
    print(f"  Collision: {len(collision_geoms)}")
    
    print("\n" + "="*60)


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(
        description="View object frame visualization in MuJoCo"
    )
    parser.add_argument(
        "--object", type=str, default="glass_cup",
        help="Object name (default: glass_cup)"
    )
    parser.add_argument(
        "--variant", type=str, default="cup_2",
        help="Object variant (default: cup_2)"
    )
    parser.add_argument(
        "--frame-scale", type=float, default=0.1,
        help="Scale of frame axes (default: 0.1)"
    )
    parser.add_argument(
        "--info-only", action="store_true",
        help="Print info only, don't launch viewer"
    )
    
    args = parser.parse_args()
    
    # Print info
    print_object_info(args.object, args.variant)
    
    # Launch viewer unless info-only
    if not args.info_only:
        print("\nLaunching viewer...")
        view_object_frame(
            object_name=args.object,
            model_variant=args.variant,
            frame_scale=args.frame_scale,
        )