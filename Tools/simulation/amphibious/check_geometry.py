"""Check a symmetric static trim against the supplied URDF and motor bench model."""
import argparse
import csv
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

# Front-right, rear-left, front-left, rear-right in the CAD frame (+Y forward).
ROTORS = ("YQJ_Link", "ZHJ_Link", "ZQJ_Link", "YHJ_Link")


def vector(text):
    return np.fromstring(text, sep=" ")


def transform(origin):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", vector(origin.get("rpy"))).as_matrix()
    result[:3, 3] = vector(origin.get("xyz"))
    return result


def mesh_vertices(link, directory):
    mesh = link.find("collision/geometry/mesh")
    filename = directory / "meshes" / Path(mesh.get("filename")).name
    triangle = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attributes", "<u2")])
    points = np.fromfile(filename, dtype=triangle, offset=84)["points"].reshape(-1, 3)
    pose = transform(link.find("collision/origin"))
    return points @ pose[:3, :3].T + pose[:3, 3]


def static_sweep(urdf, motors, output):
    robot = ET.parse(urdf)
    links = {link.get("name"): link for link in robot.findall("link")}
    joints = robot.findall("joint")
    parents = {joint.find("child").get("link"): joint.find("parent").get("link") for joint in joints}
    base, = links.keys() - parents.keys()
    arms = {parents[rotor] for rotor in ROTORS}
    meshes = {name: mesh_vertices(link, urdf.parent.parent) for name, link in links.items()}
    masses = {name: float(link.find("inertial/mass").get("value")) for name, link in links.items()}
    com = {name: vector(link.find("inertial/origin").get("xyz")) for name, link in links.items()}
    model = ET.parse(motors)
    curve = model.find(".//plugin[@name='fpv5::BenchCurve']")
    capacity = float(curve.findall("point")[-1].get("gf")) * 0.00980665
    motor_models = sorted(model.findall(".//plugin[motorNumber]"), key=lambda p: int(p.findtext("motorNumber")))
    # The Gazebo model applies a negative air-reaction torque for a CCW rotor.
    drag = [float(p.findtext("momentConstant")) * (-1 if p.findtext("turningDirection") == "ccw" else 1)
            for p in motor_models]
    mass = sum(masses.values())
    writer = csv.writer(output)
    writer.writerow(("arm_rad", "mass_kg", "cg_x", "cg_y", "cg_z", "max_vertical_N", "weight_N",
                     "trim_peak_fraction", "trim_min_fraction", "trim_lateral_force_N",
                     "lowest_support", "support_z_m", "prop_disk_ground_clearance_m"))
    for angle in np.linspace(0, 1.05, 106):
        poses = {base: np.eye(4)}
        for joint in joints:
            pose = poses[joint.find("parent").get("link")] @ transform(joint.find("origin"))
            if joint.find("child").get("link") in arms:
                axis = vector(joint.find("axis").get("xyz"))
                pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(angle * axis).as_matrix()
            poses[joint.find("child").get("link")] = pose
        center = sum(masses[n] * (p[:3, :3] @ com[n] + p[:3, 3]) for n, p in poses.items()) / mass
        axes = np.array([poses[n][:3, 2] for n in ROTORS])
        offsets = np.array([poses[n][:3, 3] - center for n in ROTORS])
        moments = np.cross(offsets, axes) + axes * np.array(drag)[:, None]
        effectiveness = np.vstack((moments.T, axes[:, 2]))
        thrusts = np.linalg.solve(effectiveness, [0, 0, 0, mass * 9.80665])
        heights = {n: np.min(v @ poses[n][2, :3]) + poses[n][2, 3] for n, v in meshes.items() if n not in ROTORS}
        support = min(heights, key=heights.get)
        tip_z = min(poses[n][2, 3] + np.min(meshes[n][:, 2] * poses[n][2, 2]
                    - np.linalg.norm(meshes[n][:, :2], axis=1) * math.sin(angle)) for n in ROTORS)
        writer.writerow([round(angle, 4), *np.round([mass, *center, capacity * sum(axes[:, 2]),
                         mass * 9.80665, max(thrusts) / capacity, min(thrusts) / capacity,
                         np.linalg.norm(thrusts @ axes[:, :2])], 6), support, round(heights[support], 6),
                         round(tip_z - heights[support], 6)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("motors", type=Path)
    args = parser.parse_args()
    static_sweep(args.urdf, args.motors, sys.stdout)
