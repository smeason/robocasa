"""
Visual demo to display the object frame (origin and axes) for any MuJoCo object.
Shows where the frame is defined relative to the object's visual geometry.
"""
import numpy as np
from xml.etree import ElementTree as ET
from pathlib import Path
import robocasa


def create_object_frame_scene(obj_xml_path, frame_scale=0.1):
    """
    Create a MuJoCo scene by merging object XML with frame visualization.
    
    Args:
        obj_xml_path (str): Path to the object's model.xml
        frame_scale (float): Scale of the frame axes
    
    Returns:
        str: XML string of the complete scene
    """
    # Parse the object XML
    obj_tree = ET.parse(obj_xml_path)
    obj_root = obj_tree.getroot()
    
    # Get the object's assets
    obj_assets = obj_root.find("asset")
    obj_worldbody = obj_root.find("worldbody")
    
    # Create base scene XML structure
    scene_root = ET.Element("mujoco")
    scene_root.set("model", "object_frame_viewer")
    
    # Add compiler
    compiler = ET.SubElement(scene_root, "compiler")
    compiler.set("angle", "radian")
    compiler.set("inertiafromgeom", "auto")
    
    # Add option
    option = ET.SubElement(scene_root, "option")
    option.set("timestep", "0.002")
    flag = ET.SubElement(option, "flag")
    flag.set("contact", "disable")
    
    # Add visual
    visual = ET.SubElement(scene_root, "visual")
    map_elem = ET.SubElement(visual, "map")
    map_elem.set("znear", "0.01")
    map_elem.set("zfar", "100")
    
    # Create assets section with grid texture + object assets
    assets = ET.SubElement(scene_root, "asset")
    
    # Add grid texture
    texture = ET.SubElement(assets, "texture")
    texture.set("name", "grid")
    texture.set("type", "2d")
    texture.set("builtin", "checker")
    texture.set("rgb1", "0.1 0.1 0.1")
    texture.set("rgb2", "0.2 0.2 0.2")
    texture.set("width", "512")
    texture.set("height", "512")
    
    material = ET.SubElement(assets, "material")
    material.set("name", "grid")
    material.set("texture", "grid")
    material.set("texrepeat", "10 10")
    material.set("reflectance", "0.5")
    
    # Copy all assets from object XML
    if obj_assets is not None:
        for asset_child in obj_assets:
            # Update mesh file paths to be relative to object directory
            if asset_child.tag == "mesh":
                file_path = asset_child.get("file")
                if file_path:
                    # Make path relative to object directory
                    obj_dir = Path(obj_xml_path).parent
                    asset_child.set("file", str(obj_dir / file_path))
            assets.append(asset_child)
    
    # Create worldbody
    worldbody = ET.SubElement(scene_root, "worldbody")
    
    # Add ground plane
    ground = ET.SubElement(worldbody, "geom")
    ground.set("name", "ground")
    ground.set("type", "plane")
    ground.set("size", "1 1 0.1")
    ground.set("material", "grid")
    ground.set("pos", "0 0 -0.5")
    
    # Add lighting
    light1 = ET.SubElement(worldbody, "light")
    light1.set("pos", "0.5 0.5 1")
    light1.set("dir", "-0.5 -0.5 -1")
    light1.set("diffuse", "0.8 0.8 0.8")
    
    light2 = ET.SubElement(worldbody, "light")
    light2.set("pos", "-0.5 -0.5 1")
    light2.set("dir", "0.5 0.5 -1")
    light2.set("diffuse", "0.4 0.4 0.4")
    
    # Add origin frame axes (world frame)
    x_axis = ET.SubElement(worldbody, "geom")
    x_axis.set("name", "origin_x")
    x_axis.set("type", "cylinder")
    x_axis.set("fromto", f"0 0 0 {frame_scale} 0 0")
    x_axis.set("size", "0.002")
    x_axis.set("rgba", "1 0 0 1")
    x_axis.set("group", "2")
    
    y_axis = ET.SubElement(worldbody, "geom")
    y_axis.set("name", "origin_y")
    y_axis.set("type", "cylinder")
    y_axis.set("fromto", f"0 0 0 0 {frame_scale} 0")
    y_axis.set("size", "0.002")
    y_axis.set("rgba", "0 1 0 1")
    y_axis.set("group", "2")
    
    z_axis = ET.SubElement(worldbody, "geom")
    z_axis.set("name", "origin_z")
    z_axis.set("type", "cylinder")
    z_axis.set("fromto", f"0 0 0 0 0 {frame_scale}")
    z_axis.set("size", "0.002")
    z_axis.set("rgba", "0 0 1 1")
    z_axis.set("group", "2")
    
    origin_sphere = ET.SubElement(worldbody, "geom")
    origin_sphere.set("name", "origin_sphere")
    origin_sphere.set("type", "sphere")
    origin_sphere.set("size", "0.005")
    origin_sphere.set("pos", "0 0 0")
    origin_sphere.set("rgba", "1 1 1 1")
    origin_sphere.set("group", "2")
    
    # Copy object worldbody contents
    if obj_worldbody is not None:
        for child in obj_worldbody:
            worldbody.append(child)
    
    # Add frame axes at object origin (on the object body)
    # Find the main object body and add frame visualization
    for body in worldbody.findall(".//body[@name='object']"):
        obj_x_axis = ET.SubElement(body, "geom")
        obj_x_axis.set("name", "obj_frame_x")
        obj_x_axis.set("type", "cylinder")
        obj_x_axis.set("fromto", f"0 0 0 {frame_scale} 0 0")
        obj_x_axis.set("size", "0.0015")
        obj_x_axis.set("rgba", "1 0 0 0.8")
        obj_x_axis.set("group", "2")
        
        obj_y_axis = ET.SubElement(body, "geom")
        obj_y_axis.set("name", "obj_frame_y")
        obj_y_axis.set("type", "cylinder")
        obj_y_axis.set("fromto", f"0 0 0 0 {frame_scale} 0")
        obj_y_axis.set("size", "0.0015")
        obj_y_axis.set("rgba", "0 1 0 0.8")
        obj_y_axis.set("group", "2")
        
        obj_z_axis = ET.SubElement(body, "geom")
        obj_z_axis.set("name", "obj_frame_z")
        obj_z_axis.set("type", "cylinder")
        obj_z_axis.set("fromto", f"0 0 0 0 0 {frame_scale}")
        obj_z_axis.set("size", "0.0015")
        obj_z_axis.set("rgba", "0 0 1 0.8")
        obj_z_axis.set("group", "2")
        
        obj_origin = ET.SubElement(body, "geom")
        obj_origin.set("name", "obj_origin")
        obj_origin.set("type", "sphere")
        obj_origin.set("size", "0.004")
        obj_origin.set("pos", "0 0 0")
        obj_origin.set("rgba", "1 1 1 0.9")
        obj_origin.set("group", "2")
    
    # Convert to string
    return ET.tostring(scene_root, encoding='unicode')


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
    import mujoco
    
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