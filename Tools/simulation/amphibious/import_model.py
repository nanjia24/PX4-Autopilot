"""Import the CAD assembly into the PX4 Gazebo frame (+X forward, +Y left)."""
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

MODEL = "amphibious"
# SP-15D at 7.4 V, assuming a 1:1 hinge drive. Static shaft torque ceiling in N m.
ARM_EFFORT = 1.471
NAMES = {
    "base_link": "base_link", "LEFTarm_Link": "left_arm", "RIGHTarm_Link": "right_arm",
    "主体_link": "base_link", "L臂_Link": "left_arm", "R臂_Link": "right_arm",
}
for index, prefix in enumerate(("YQ", "ZH", "ZQ", "YH")):
    NAMES[prefix + "J_Link"] = f"rotor_{index}"
    NAMES[prefix + "L_Link"] = f"wheel_{index}"


def child(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def pose(origin, rotate):
    x, y, z = map(float, origin.get("xyz").split())
    roll, pitch, azimuth = map(float, origin.get("rpy").split())
    if rotate:
        x, y, azimuth = y, -x, azimuth - 1.5707963267948966
    return " ".join(map(str, (x, y, z, roll, pitch, azimuth)))


def write(tree, path):
    ET.indent(tree, space="  ")
    ET.ElementTree(tree).write(path, encoding="utf-8", xml_declaration=True)


def convert(urdf, power, gz_models, destination, motor_delay_ms, motor_tau, right_arm_speed):
    robot = ET.parse(urdf)
    motors = ET.parse(power)
    sdf = ET.Element("sdf", version="1.9")
    model = ET.SubElement(sdf, "model", name=MODEL, canonical_link="base_link")
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    (destination / "meshes").mkdir(parents=True, exist_ok=True)
    for source in robot.findall("link"):
        old = source.get("name")
        name = NAMES[old]
        base = name == "base_link"
        link = ET.SubElement(model, "link", name=name)
        if not base:
            j = joints[old]
            parent = NAMES[j.find("parent").get("link")]
            ET.SubElement(link, "pose", relative_to=parent).text = pose(j.find("origin"), parent == "base_link")
            joint = ET.SubElement(model, "joint", name=name + "_joint", type="revolute")
            child(joint, "parent", parent)
            child(joint, "child", name)
            axis = ET.SubElement(joint, "axis")
            child(axis, "xyz", j.find("axis").get("xyz"))
            limit = ET.SubElement(axis, "limit")
            if name.endswith("arm"):
                for bound in ("lower", "upper"):
                    child(limit, bound, j.find("limit").get(bound))
                # Fixture assumptions for SITL, independent of the URDF's zero drive limits.
                child(limit, "velocity", right_arm_speed if name == "right_arm" else 0.8)
                child(limit, "effort", ARM_EFFORT)
            else:
                # Spinning wheels and propellers require continuous rotation in Gazebo.
                child(limit, "lower", "-1e16")
                child(limit, "upper", "1e16")
        inertial = ET.SubElement(link, "inertial")
        child(inertial, "pose", pose(source.find("inertial/origin"), base))
        child(inertial, "mass", source.find("inertial/mass").get("value"))
        tensor = ET.SubElement(inertial, "inertia")
        for key, value in source.find("inertial/inertia").attrib.items():
            child(tensor, key, value)
        for tag in ("visual", "collision"):
            element = ET.SubElement(link, tag, name=name + "_" + tag)
            child(element, "pose", pose(source.find(tag + "/origin"), base))
            mesh = ET.SubElement(ET.SubElement(element, "geometry"), "mesh")
            filename = Path(source.find(tag + "/geometry/mesh").get("filename")).name
            shutil.copyfile(urdf.parent.parent / "meshes" / filename, destination / "meshes" / (name + ".stl"))
            child(mesh, "uri", f"model://{MODEL}/meshes/{name}.stl")
        if base:
            for sensor in ET.parse(gz_models / "x500_base/model.sdf").findall(".//link[@name='base_link']/sensor"):
                link.append(sensor)
    lidar = ET.parse(gz_models / "x500_lidar_down/model.sdf").find(".//link[@name='lidar_sensor_link']")
    lidar.find("pose").text = "0 0 -0.045 0 1.57079633 0"
    lidar.find(".//range/min").text = "0.005"
    lidar.find(".//visualize").text = "false"
    model.append(lidar)
    joint = ET.SubElement(model, "joint", name="lidar_fixed", type="fixed")
    child(joint, "parent", "base_link")
    child(joint, "child", "lidar_sensor_link")
    for plugin in motors.findall(".//model/plugin"):
        if plugin.find("motorNumber") is not None:
            for tag in ("timeConstantUp", "timeConstantDown"):
                plugin.find(tag).text = str(motor_tau)
        elif plugin.get("name") == "fpv5::BenchCurve":
            child(plugin, "command_delay_ms", motor_delay_ms)
        model.append(plugin)
    initial = ET.SubElement(model, "plugin", filename="libfpv5_bench_curve.so", name="amphibious::InitialArmPose")
    child(initial, "angle", 1.05)
    states = ET.SubElement(model, "plugin", filename="gz-sim-joint-state-publisher-system",
                           name="gz::sim::systems::JointStatePublisher")
    for side in ("left", "right"):
        name = side + "_arm_joint"
        child(states, "joint_name", name)
        controller = ET.SubElement(model, "plugin", filename="gz-sim-joint-position-controller-system",
                                   name="gz::sim::systems::JointPositionController")
        for tag, value in (("joint_name", name), ("sub_topic", f"arm/{side}"), ("p_gain", 30),
                           ("d_gain", 0.08), ("cmd_max", ARM_EFFORT), ("cmd_min", -ARM_EFFORT), ("initial_position", 1.05)):
            child(controller, tag, value)
    write(sdf, destination / "model.sdf")
    config = ET.Element("model")
    child(config, "name", MODEL)
    child(config, "version", "1.0")
    ET.SubElement(config, "sdf", version="1.9").text = "model.sdf"
    child(config, "description", f"Articulated four-rotor PX4 simulation imported from {urdf.name}.")
    write(config, destination / "model.config")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("urdf", "power", "gz_models", "destination"):
        parser.add_argument(arg, type=Path)
    parser.add_argument("--motor-delay-ms", type=int, default=0)
    parser.add_argument("--motor-tau", type=float, default=0.025)
    parser.add_argument("--right-arm-speed", type=float, default=0.8)
    args = parser.parse_args()
    if not (0 <= args.motor_delay_ms <= 1000 and 0 < args.motor_tau <= 1 and 0 < args.right_arm_speed <= 0.8):
        parser.error("invalid actuator test profile")
    convert(**vars(args))
