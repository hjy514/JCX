"""Generate Gazebo SDF from URDF calibration without copying mounting numbers."""
import math
import xml.etree.ElementTree as ET
from vehicle_sim.geometry import sdf_pose


def box(link, name, pose, size, color, collision=True):
    if collision:
        element = ET.SubElement(link, "collision", name=name)
        ET.SubElement(element, "pose").text = pose
        geometry = ET.SubElement(element, "geometry")
        ET.SubElement(ET.SubElement(geometry, "box"), "size").text = size
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = pose
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(ET.SubElement(geometry, "box"), "size").text = size
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color


def vehicle_sdf(part, geometry, sensor_from_lidar, rings=32, columns=512, rate=5):
    if part not in ("front", "rear") or rings < 2 or columns < 8 or rate <= 0:
        raise ValueError("Invalid model/sensor settings")
    root = ET.Element("sdf", version="1.6")
    model = ET.SubElement(root, "model", name=part + "_vehicle")
    # Kinematic ideal plant: Gazebo provides geometry/ray tracing, not tire dynamics.
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", name="body")
    if part == "front":
        mount, frame, topic = geometry.front_sensor, "front_os_sensor", "/front/ouster/points"
        box(link, "front_chassis", "-0.25 0 0.45 0 0 0", "2.2 1.8 0.9", "0.95 0.65 0.1 1")
        box(link, "bucket", "1.2 0 -0.1 0 0 0", "1.0 2.1 0.35", "0.3 0.3 0.3 1")
    else:
        mount, frame, topic = geometry.rear_sensor, "rear_os_sensor", "/rear/ouster/points"
        box(link, "rear_chassis", "-0.3 0 0.45 0 0 0", "4.1 1.8 0.9", "0.8 0.35 0.08 1")
    for index, y in enumerate((-0.95, 0.95)):
        visual = ET.SubElement(link, "visual", name="wheel_%s" % index)
        ET.SubElement(visual, "pose").text = "0 %s 0 1.5707963267949 0 0" % y
        cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.6"
        ET.SubElement(cylinder, "length").text = "0.3"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = "0.08 0.08 0.08 1"
    box(link, "sensor_housing", sdf_pose(mount), "0.12 0.12 0.08", "0.1 0.3 0.7 1", False)
    sensor = ET.SubElement(link, "sensor", name=part + "_ouster", type="ray")
    ET.SubElement(sensor, "pose").text = sdf_pose(mount.dot(sensor_from_lidar))
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "visualize").text = "false"
    ET.SubElement(sensor, "update_rate").text = str(rate)
    ray = ET.SubElement(sensor, "ray")
    scan = ET.SubElement(ray, "scan")
    for name, count, low, high in (
        ("horizontal", columns, -math.pi, math.pi - 2*math.pi/columns),
        ("vertical", rings, -math.radians(21.5), math.radians(21.5)),
    ):
        scan_axis = ET.SubElement(scan, name)
        for key, value in (("samples", count), ("resolution", 1), ("min_angle", low), ("max_angle", high)):
            ET.SubElement(scan_axis, key).text = str(value)
    distances = ET.SubElement(ray, "range")
    for key, value in (("min", 0.3), ("max", 40), ("resolution", 0.01)):
        ET.SubElement(distances, key).text = str(value)
    noise = ET.SubElement(ray, "noise")
    ET.SubElement(noise, "type").text = "gaussian"
    ET.SubElement(noise, "mean").text = "0"
    ET.SubElement(noise, "stddev").text = "0.01"
    plugin = ET.SubElement(sensor, "plugin", name=part + "_ouster_ros", filename="libvehicle_sim_ouster.so")
    ET.SubElement(plugin, "topicName").text = topic
    ET.SubElement(plugin, "frameName").text = frame
    ET.SubElement(plugin, "cloudPose").text = sdf_pose(sensor_from_lidar)
    return ET.tostring(root, encoding="unicode")
