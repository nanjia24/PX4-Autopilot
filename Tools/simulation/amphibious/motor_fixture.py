"""Measure rotor forces on a rigid, zero-gravity Gazebo fixture using a virtual load cell."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import time
import xml.etree.ElementTree as ET

from gz.msgs10.actuators_pb2 import Actuators
from gz.msgs10.wrench_pb2 import Wrench
from gz.transport13 import Node


def run(build, directory, out, angle, delay, tau):
    out.mkdir(parents=True)
    root = ET.Element("sdf", version="1.9")
    world = ET.SubElement(root, "world", name="motor_bench")
    ET.SubElement(world, "gravity").text = "0 0 0"
    physics = ET.SubElement(world, "physics", type="ignored", name="bench")
    ET.SubElement(physics, "max_step_size").text = "0.002"
    ET.SubElement(physics, "real_time_factor").text = "1"
    for filename, system in (("physics", "Physics"), ("forcetorque", "ForceTorque")):
        ET.SubElement(world, "plugin", filename=f"gz-sim-{filename}-system", name=f"gz::sim::systems::{system}")
    model = ET.parse(directory / "model.sdf").find("model")
    world.append(model)
    for link in model.findall("link"):
        for element in list(link):
            if element.tag in ("collision", "visual", "sensor"):
                link.remove(element)
    for plugin in list(model.findall("plugin")):
        if "Joint" in plugin.get("name") or plugin.get("name") == "amphibious::InitialArmPose":
            model.remove(plugin)
    for side, sign in (("left", -1), ("right", 1)):
        joint = model.find(f"joint[@name='{side}_arm_joint']")
        joint.set("type", "fixed")
        joint.remove(joint.find("axis"))
        pose = model.find(f"link[@name='{side}_arm']/pose")
        values = pose.text.split()
        values[4] = str(sign * angle)
        pose.text = " ".join(values)
    ET.SubElement(model, "link", name="fixture_mount")
    for name, parent, child in (("support", "world", "fixture_mount"), ("load_cell", "fixture_mount", "base_link")):
        joint = ET.SubElement(model, "joint", type="fixed", name=name)
        ET.SubElement(joint, "parent").text = parent
        ET.SubElement(joint, "child").text = child
    sensor = ET.SubElement(joint, "sensor", type="force_torque", name="measured_wrench")
    ET.SubElement(sensor, "topic").text = "/fixture/wrench"
    ET.SubElement(sensor, "update_rate").text = "250"
    ft = ET.SubElement(sensor, "force_torque")
    ET.SubElement(ft, "frame").text = "child"
    ET.SubElement(ft, "measure_direction").text = "child_to_parent"
    curve = model.find("plugin[@name='fpv5::BenchCurve']")
    curve.find("command_delay_ms").text = str(delay)
    for motor in model.findall("plugin[motorNumber]"):
        motor.find("timeConstantUp").text = str(tau)
        motor.find("timeConstantDown").text = str(tau)
    scene = out / "fixture.sdf"
    ET.ElementTree(root).write(scene, encoding="utf-8")
    os.environ.update(GZ_IP="127.0.0.1", GZ_PARTITION=f"motor_bench_{os.getpid()}")
    env = dict(os.environ, GZ_SIM_SYSTEM_PLUGIN_PATH=str(build / "src/modules/simulation/gz_plugins"))
    data = []

    def sample(w):
        data.append((w.header.stamp.sec + w.header.stamp.nsec * 1e-9, w.force.x, w.force.y, w.force.z,
                     w.torque.x, w.torque.y, w.torque.z))

    with (out / "gazebo.log").open("w") as log:
        proc = subprocess.Popen(["gz", "sim", "-s", "-r", str(scene)], env=env, start_new_session=True,
                                stdout=log, stderr=subprocess.STDOUT)
        try:
            node = Node()
            node.subscribe(Wrench, "/fixture/wrench", sample)
            pub = node.advertise("/amphibious/command/motor_speed", Actuators)
            deadline = time.monotonic() + 20
            while not (data and pub.has_connections()):
                if time.monotonic() >= deadline or proc.poll() is not None:
                    raise RuntimeError("missing load cell or motor transport")
                time.sleep(.03)
            rows = []
            for index, esc, gf in [(i, 600, 913) for i in range(4)] + [(0, int(p.get("esc")), float(p.get("gf"))) for p in curve.findall("point")]:
                for level in (0, esc):
                    commands = [0] * 4
                    commands[index] = level
                    start = data[-1][0]
                    pub.publish(Actuators(velocity=commands))
                    deadline = time.monotonic() + 8
                    while data[-1][0] < start + .65:
                        if time.monotonic() > deadline:
                            raise RuntimeError("Gazebo stopped advancing")
                        time.sleep(.005)
                window = [s for s in data if start + .45 <= s[0] <= start + .65]
                fx, fy, fz, tx, ty, tz = [statistics.mean(v) for v in list(zip(*window))[1:]]
                thrust = gf * .00980665
                magnitude = math.sqrt(fx**2 + fy**2 + fz**2)
                sign = -1 if index in (0, 3) else 1
                onset = next(s[0] - start for s in data if s[0] >= start and s[3] > .05 * thrust)
                response = next(s[0] - start for s in data if s[0] >= start and s[3] >= .4 * fz)
                rows.append([index, esc, gf, fx, fy, fz, tx, ty, tz, onset, response])
                with (out / "forces.csv").open("w") as f:
                    writer = csv.writer(f)
                    writer.writerow("motor esc gf fx fy fz mx my mz onset_s rise40_s".split())
                    writer.writerows(rows)
                assert abs(magnitude - thrust) < 0.025 * thrust, rows[-1]
                assert abs(fy - sign * math.sin(angle) * thrust) < .025 * thrust, rows[-1]
                assert abs(fz - math.cos(angle) * thrust) < .025 * thrust, rows[-1]
                assert delay * .001 - .008 <= onset <= delay * .001 + .05, rows[-1]
                # CAD hub offsets relative to the load-cell origin, expressed in FLU.
                x = 0.0012335 + (0.11 if index in (0, 2) else -0.11)
                y = sign * (0.081452 + 0.015 * math.cos(angle) + 0.00485 * math.sin(angle))
                z = -0.015602 - 0.015 * math.sin(angle) + 0.00485 * math.cos(angle)
                reaction = -0.015 if index in (0, 1) else 0.015
                moments = (y * fz - z * fy, -x * fz + reaction * fy, x * fy + reaction * fz)
                assert max(abs(a-b) for a, b in zip((tx, ty, tz), moments)) < .003 * thrust, rows[-1]
            print(f"PASS {len(rows)} force measurements at {angle} rad with {delay} ms delay", flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("build", "model", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--angle", type=float, default=0.45)
    parser.add_argument("--delay", type=int, default=0)
    parser.add_argument("--tau", type=float, default=0.025)
    args = parser.parse_args()
    run(args.build.resolve(), args.model.resolve(), args.output.resolve(), args.angle, args.delay, args.tau)
