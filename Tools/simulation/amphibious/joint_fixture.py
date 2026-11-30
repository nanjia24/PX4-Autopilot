"""Headless, disarmed PX4 joint command/measurement regression on a fixed base."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import time

from pyulog import ULog
import xml.etree.ElementTree as ET


def check_matrices(output):
    # PX4 prints matrix values in the server log and status labels on the CLI.
    console = (output / "console.log").read_text()
    rows = [list(map(float, line.split("|")[1].split())) for line in console.splitlines()
            if re.match(r"^ [0-3]\|", line) and len(line.split("|")[1].split()) == 6]
    assert len(rows) >= 12, rows
    for stage, q in enumerate((1.05, .30, .85)):
        for motor in range(4):
            side = 1 if motor in (0, 3) else -1
            x = .0012335 + (.11 if motor in (0, 2) else -.11)
            y = side * (.081452 + .015 * math.cos(q) + .00485 * math.sin(q))
            z = .015602 + .015 * math.sin(q) - .00485 * math.cos(q)
            fy, fz = side * math.sin(q), -math.cos(q)
            km = .015 if motor in (0, 1) else -.015
            expected = [y*fz - z*fy, -x*fz - km*fy, x*fy - km*fz, 0., 0., fz]
            measured = rows[4 * stage + motor]
            # A 0.035 rad tracking tolerance also bounds variations in the effective column.
            assert all(abs(a / 6.5 - b) < .037 for a,b in zip(measured, expected)), (q, motor, measured, expected)


def run(build, source, output, instance, profile):
    output.mkdir(parents=True)
    models = output / "models"
    model = models / "amphibious"
    shutil.copytree(source, model)
    p = model / "model.sdf"
    sdf = ET.parse(p)
    root = sdf.find("model")
    anchor = ET.SubElement(root, "joint", type="fixed", name="fixture")
    ET.SubElement(anchor, "parent").text = "world"
    ET.SubElement(anchor, "child").text = "base_link"
    # The physical arm fixture supports each arm's weight, isolating transport from the CAD inertials.
    # Match that bench condition by suppressing gravity on the suspended links.
    for link in root.findall("link"):
        ET.SubElement(link, "gravity").text = "false"
    sdf.write(p, encoding="utf-8")
    (output / "gz_env.sh").write_text(f'. {shlex.quote(str(build / "rootfs/gz_env.sh"))}\n'
                                     f'export PX4_GZ_MODELS={shlex.quote(str(models))}\n'
                                     'export GZ_SIM_RESOURCE_PATH="$PX4_GZ_MODELS:$GZ_SIM_RESOURCE_PATH"\n')
    env = dict(os.environ, HEADLESS="1", PX4_SIM_MODEL="gz_amphibious", PX4_GZ_WORLD="default",
               GZ_IP="127.0.0.1", GZ_PARTITION=f"morph_fixture_{os.getpid()}", PX4_GZ_MODEL_POSE="0,0,1,0,0,0",
               PX4_PARAM_MORPH_MODE="1", PX4_PARAM_MORPH_BENCH="1.05", PX4_PARAM_SDLOG_MODE="1", PX4_PARAM_SDLOG_PROFILE="129",
               LIBGL_ALWAYS_SOFTWARE="1")

    lag = {"nominal": 0, "combined": 50, "stale": 240}[profile]
    if profile != "nominal":
        env.update(PX4_PARAM_SIM_MORPH_FB_MS=str(lag), PX4_PARAM_SIM_MORPH_RG_N="5", PX4_PARAM_SIM_MORPH_DROP_N="7")

    def cli(tool, *args):
        result = subprocess.run([build / "bin" / ("px4-" + tool), "--instance", str(instance), *args],
                                cwd=output, capture_output=True, text=True, timeout=4)
        return result.stdout + result.stderr

    samples = []
    with (output / "console.log").open("w") as log:
        proc = subprocess.Popen([build / "bin/px4", "-i", str(instance), "-d", "-w", output, build / "etc"],
                                cwd=output, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            if profile == "stale":
                deadline = time.monotonic() + 45
                while time.monotonic() < deadline:
                    fb = cli("listener", "morph_arm_feedback")
                    source_stamp = re.search(r"timestamp_sample:\s*(\d+)", fb)
                    stamp = re.search(r"timestamp:\s*(\d+)", fb)
                    if stamp and source_stamp and int(stamp[1]) - int(source_stamp[1]) >= 220000:
                        break
                    time.sleep(.25)
                else:
                    raise RuntimeError("injected feedback delay was not observed")
                time.sleep(1)
                sp = cli("listener", "morph_arm_setpoint")
                (output / "stale.txt").write_text(fb + sp)
                assert "never published" in sp.lower(), sp
                pair = re.search(r"angle:\s*\[\s*([-+.\d]+),\s*([-+.\d]+)", fb)
                assert pair and all(abs(float(v) - 1.05) < .035 for v in pair.groups()), fb
                print("PASS: delayed feedback retained its sample time and blocked movement", flush=True)
            for goal in (() if profile == "stale" else (1.05, 0.30, 0.85)):
                start = time.monotonic()
                consecutive = 0
                configured = False
                while time.monotonic() - start < 55:
                    if proc.poll() is not None:
                        raise RuntimeError("PX4 exited; see console.log")
                    if not configured:
                        cli("param", "set", "MORPH_BENCH", str(goal))
                        try:
                            configured = abs(float(cli("param", "show", "-q", "MORPH_BENCH").strip()) - goal) < .001
                        except ValueError:
                            pass
                    fb = cli("listener", "morph_arm_feedback")
                    sp = cli("listener", "morph_arm_setpoint")
                    pattern = r"angle:\s*\[\s*([-+.\d]+),\s*([-+.\d]+)"
                    angles, targets = re.search(pattern, fb), re.search(pattern, sp)
                    if angles and targets:
                        pair = list(map(float, angles.groups()))
                        sample = dict(goal=goal, measured=pair, target=list(map(float, targets.groups())),
                                      feedback=fb, setpoint=sp)
                        samples.append(sample)
                        (output / "samples.json").write_text(json.dumps(samples, indent=2))
                        ok = (re.search(r"valid_mask:\s*3", fb) and re.search(r"phase:\s*6", sp)
                              and all(abs(v - goal) < 0.035 for v in pair + sample["target"]))
                        consecutive = consecutive + 1 if ok else 0
                        if consecutive >= 3:
                            (output / f"allocation-{goal}.txt").write_text(cli("control_allocator", "status"))
                            print(goal, pair, flush=True)
                            break
                    time.sleep(0.15)
                else:
                    raise RuntimeError(f"target {goal} timeout; feedback={fb}, setpoint={sp}")
            (output / "allocation.txt").write_text(cli("control_allocator", "status"))
            (output / "range.txt").write_text(cli("listener", "distance_sensor"))
        finally:
            try:
                cli("shutdown")
            finally:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=10)

    if profile != "stale":
        check_matrices(output)
    topics = ULog(str(next((output / "log").rglob("*.ulg"))))
    ranges = topics.get_dataset("distance_sensor").data
    distances = ranges["current_distance"]
    assert any(abs(v - .955) < .02 for v in distances)
    feedback = topics.get_dataset("morph_arm_feedback").data
    age = sorted(int(t) - int(sample) for t, sample in zip(feedback["timestamp"], feedback["timestamp_sample"]))
    assert abs(age[len(age) // 2] - lag * 1000) < 12000, age[:5]
    if profile != "nominal":
        assert any(abs(v - .01) < .001 for v in distances)
        times = ranges["timestamp"]
        assert any(30000 < int(b)-int(a) < 55000 for a, b in zip(times, times[1:]))
    print("PASS", profile, "feedback_age_us", age[len(age) // 2], "range_samples", len(distances), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--instance", type=int, default=5)
    parser.add_argument("--profile", choices=("nominal", "combined", "stale"), default="nominal")
    args = parser.parse_args()
    run(args.build.resolve(), args.model.resolve(), args.output.resolve(), args.instance, args.profile)
