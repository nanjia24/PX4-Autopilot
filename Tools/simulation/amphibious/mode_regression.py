"""Run a morph flight using an emulated RC receiver, or the GCS mode selector."""
import argparse
import json
import os
from pathlib import Path
import shutil
import shlex
import xml.etree.ElementTree as ET
import signal
import subprocess
import time

import numpy as np
from pymavlink import mavutil
from pyulog import ULog


def run(build, out, instance, source, scenario="nominal"):
    out.mkdir(parents=True)
    shutil.copyfile(__file__, out/"runner.py")
    import hashlib
    (out/"binary.sha256").write_text(hashlib.sha256((build/"bin/px4").read_bytes()).hexdigest()+"\n")
    shutil.copy(build / "rootfs/gz_env.sh", out)
    if scenario in ("blind", "timeout", "combined"):
        model = out / "models/amphibious"
        source_model = build.parents[1] / "Tools/simulation/amphibious/models/amphibious"
        shutil.copytree(source_model, model)
        tree = ET.parse(model / "model.sdf")
        if scenario in ("blind", "timeout"):
            tree.find(".//sensor[@name='lidar']/ray/range/min").text = ".24" if scenario == "blind" else ".42"
        if scenario == "combined":
            tree.find(".//plugin[@name='fpv5::BenchCurve']/command_delay_ms").text = "20"
        tree.write(model / "model.sdf")
        (out / "gz_env.sh").write_text(f". {shlex.quote(str(build / 'rootfs/gz_env.sh'))}\n"
              f"export PX4_GZ_MODELS={shlex.quote(str(model.parent))}\n"
              'export GZ_SIM_RESOURCE_PATH="$PX4_GZ_MODELS:$GZ_SIM_RESOURCE_PATH"\n')
    params = dict(COM_RC_IN_MODE=0, RC_CHAN_CNT=6, RC_MAP_ROLL=1, RC_MAP_PITCH=2, RC_MAP_THROTTLE=3,
                  RC_MAP_YAW=4, RC_MAP_FLTMODE=5, RC_MAP_ARM_SW=6, COM_FLTMODE1=2, COM_FLTMODE4=10,
                  COM_FLTMODE6=11, SDLOG_MODE=2, SDLOG_PROFILE=129)
    if scenario in ("low", "abort"):
        params.update(MIS_TAKEOFF_ALT=1.2, MORPH_RATE=.05, NAV_MC_ALT_RAD=.4, MPC_Z_P=3.0)
    if scenario in ("delayed", "combined"):
        params.update(SIM_MORPH_FB_MS=40, SIM_MORPH_DROP_N=3, SIM_MORPH_RG_N=13)
    if source == "joystick":
        params["COM_RC_IN_MODE"] = 1
    (out / "parameters.json").write_text(json.dumps(params, indent=2))
    env = dict(os.environ, HEADLESS="1", PX4_SIM_MODEL="gz_amphibious", GZ_IP="127.0.0.1",
               GZ_DISCOVERY_MSG_PORT=str(16000+2*instance), GZ_DISCOVERY_SRV_PORT=str(16001+2*instance),
               GZ_PARTITION=f"morph_slots_{os.getpid()}", LP_NUM_THREADS="2")
    env.update({"PX4_PARAM_" + name: str(v) for name, v in params.items()})
    link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570+instance}", source_system=255)
    mode, arm = 1000, 1000
    height, boot, armed, nav = 0., 0, False, 0
    marks = {}
    acks = {}

    def wait(predicate, description, timeout=85):
        nonlocal height, boot, armed, nav
        until = time.monotonic() + timeout
        while time.monotonic() < until and sim.poll() is None:
            link.mav.heartbeat_send(6, 8, 0, 0, 0)
            if source == "joystick":
                link.mav.manual_control_send(instance+1, 0, 0, 0, 0, 0)
            else:
                link.mav.rc_channels_override_send(instance+1, 1, 1500, 1500, 1000, 1500, mode, arm, 65535, 65535)
            while (msg := link.recv_match()) is not None:
                if msg.get_srcSystem() != instance + 1:
                    continue
                if msg.get_type() == "COMMAND_ACK":
                    acks[msg.command] = msg.result
                if msg.get_type() == "HEARTBEAT":
                    armed = bool(msg.base_mode & 128)
                    nav = msg.custom_mode >> 24
                elif msg.get_type() == "LOCAL_POSITION_NED":
                    boot, height = msg.time_boot_ms, -msg.z
            if predicate():
                marks[description] = [boot, height, armed, nav]
                print(description, marks[description], flush=True)
                return
            time.sleep(.035)
        raise RuntimeError(f"{description}: {boot=} {height=} {armed=} {nav=}")

    def select_mode(pwm, submode):
        nonlocal mode
        if source == "rc":
            mode = pwm
        elif source == "nav" and submode == 2:
            # Ground-station takeoff slider sends MAV_CMD_NAV_TAKEOFF.
            checked_command(22, 0, 0, 0, 0, float("nan"), float("nan"), float("nan"), 2.5)
        elif source == "nav" and submode == 6:
            # Ground-station land slider sends MAV_CMD_NAV_LAND.
            checked_command(21, 0)
        else:
            # A standard MAVLink SET_MODE is the ground-station flight mode selector.
            link.mav.set_mode_send(instance+1, 1, (submode << 24) | (4 << 16))

    def checked_command(command, expected, *values):
        acks.pop(command, None)
        link.mav.command_long_send(instance+1, 1, command, 0, *values, *([0]*(7-len(values))))
        wait(lambda: command in acks, f"ack_{command}_{len(marks)}", 5)
        assert acks[command] == expected, (command, acks)

    def set_param(name, value):
        result = subprocess.run([build/"bin/px4-param", "--instance", str(instance), "set", name, str(value)],
                                cwd=out, capture_output=True, text=True, timeout=4)
        assert result.returncode == 0, result.stderr
        (out/"parameter_changes.log").open("a").write(result.stdout+result.stderr)

    with (out / "console.log").open("w") as console:
        sim = subprocess.Popen([build / "bin/px4", "-i", str(instance), "-d", "-w", out, build / "etc"],
                               cwd=out, env=env, stdout=console, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait(lambda: boot > 10000 and "Ready for takeoff!" in (out/"console.log").read_text(), "ready")
            if scenario == "guards":
                for main_mode in (1, 5, 7, 6): # Manual, Acro, Stabilized, Offboard
                    checked_command(176, 1, 1, main_mode, 0)
            if source != "nav":
                select_mode(1500, 2)
                before = boot
                wait(lambda: boot > before+1500, "disarmed_takeoff_switch")
                assert not armed and nav != 2 and abs(height) < .3
                if source == "rc": mode = 1000
                before = boot
                wait(lambda: boot > before+500, "switch_reset")
            if source == "joystick":
                link.mav.set_mode_send(instance+1, 1, 3 << 16)  # Position, as in the reported failure
                before = boot
                wait(lambda: boot > before+1200, "position_before_arm")
                link.mav.command_long_send(instance+1, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)
            else:
                arm = 2000
            wait(lambda: armed, "armed", 14)
            if scenario == "guards":
                set_param("MORPH_LIFT", -1)
                before = boot
                wait(lambda: boot > before+1500, "uncalibrated")
                checked_command(176, 1, 1, 4, 2)
                checked_command(22, 1, 0, 0, 0, float("nan"), float("nan"), float("nan"), 2.5)
                set_param("MORPH_LIFT", 1.05)
                before = boot
                wait(lambda: boot > before+1500, "calibration_restored")
            select_mode(1500, 2)
            wait(lambda: nav == 2 and armed, "takeoff_mode")
            wait(lambda: height > (.4 if scenario in ("low", "abort") else 1.5) and nav == 3 and armed, "hover")
            before = boot
            if scenario == "abort":
                select_mode(1000, 3)  # explicit pilot Hold must cancel continued opening
            wait(lambda: boot > before+(25000 if scenario == "low" else (9500 if scenario == "abort" else 2000)), "settled")
            select_mode(2000, 6)
            wait(lambda: nav == 6 and armed, "land_mode")
            wait(lambda: not armed and abs(height) < .35, "landed_disarmed")
            before = boot
            wait(lambda: boot > before+1000, "end")
        finally:
            (out / "marks.json").write_text(json.dumps(marks, indent=2))
            try:
                subprocess.run([build/"bin/px4-shutdown", "--instance", str(instance)], cwd=out, timeout=6)
            finally:
                # The Gazebo child can outlive PX4's graceful shutdown.
                try:
                    os.killpg(sim.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                sim.wait(timeout=10)
                # Some Gazebo workers can hang in graceful shutdown. Bound cleanup
                # to this Popen's dedicated process group before another case starts.
                time.sleep(.5)
                try:
                    os.killpg(sim.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                link.close()

    log = ULog(str(next(out.rglob("*.ulg"))))
    data = lambda topic: log.get_dataset(topic).data
    pos, fb, setpoint = (data(name) for name in ("vehicle_local_position_groundtruth","morph_arm_feedback","morph_arm_setpoint"))
    ground = data("vehicle_land_detected")
    h = pos["z"][0] - pos["z"]
    first_rise = pos["timestamp"][np.flatnonzero(h > .12)[0]]
    def angles(t):
        return np.array([np.interp(t, fb["timestamp_sample"], fb[f"angle[{i}]"]) for i in (0, 1)])
    phases = setpoint["phase"]
    phase_times = [setpoint["timestamp"][np.flatnonzero(phases == state)[0]] for state in [1,2,3,4]]
    assert np.all(np.diff(np.array(phase_times, dtype=float)) > 0)
    touchdown = ground["timestamp"][np.flatnonzero(ground["landed"] == 0)[-1]+1]
    assert first_rise < phase_times[2] < phase_times[3] < touchdown
    rise, hover, touch = (np.degrees(angles(t)) for t in (first_rise, marks["settled"][0]*1000, touchdown))
    assert min(rise)>57, rise
    if scenario != "timeout": assert min(touch)>57, touch
    if scenario != "abort":
        assert max(abs(hover)) < np.degrees(.035)+.1, hover
    else:
        assert min(hover) > 5, hover
    operation = data("morph_operation")
    assert all(np.any(operation["action"] == action) for action in (0, 1, 2))
    assert operation["action"][-1] == 0
    if scenario in ("low", "abort"):
        hold_idx = np.flatnonzero(operation["takeoff_hold"] == 1)
        assert len(hold_idx), "normal Takeoff-to-Hold authorization was not observed"
        # Verify the actual navigation-state transition against measured arm angles.
        status = data("vehicle_status")
        idx = np.flatnonzero((status["nav_state"] == 4) & (status["timestamp"] > phase_times[1]))[0]
        hold_at = status["timestamp"][idx]
        assert min(angles(hold_at)) > .1, angles(hold_at)
        if scenario == "abort":
            after = (setpoint["timestamp"] > (marks["hover"][0]+500)*1000) & (setpoint["timestamp"] < marks["settled"][0]*1000)
            assert np.all(setpoint["phase"][after] == 5)
            assert np.ptp(setpoint["angle[0]"][after]) < .01
        else:
            after = (setpoint["timestamp"] > hold_at) & (setpoint["timestamp"] < marks["settled"][0]*1000)
            assert np.any(setpoint["phase"][after] == 2) and np.any(setpoint["phase"][after] == 5)
    att = data("vehicle_attitude_groundtruth")
    tilt = np.degrees(np.arccos(np.clip(1-2*(att["q[1]"]**2+att["q[2]"]**2), -1, 1)))
    airborne = (att["timestamp"] >= first_rise) & (att["timestamp"] <= touchdown)
    peak_tilt = float(tilt[airborne].max())
    assert peak_tilt < 25, peak_tilt
    if scenario in ("delayed", "combined"):
        assert np.median(fb["timestamp"].astype(float)-fb["timestamp_sample"]) >= 35000
        rng = data("distance_sensor")
        assert np.max(np.diff(rng["timestamp"])) >= 35000
    if scenario in ("blind", "timeout"):
        rng = data("distance_sensor")
        invalid = ~np.isfinite(rng["current_distance"]) | (rng["current_distance"] < rng["min_distance"]) | (rng["signal_quality"] == 0)
        invalid &= (rng["timestamp"] > phase_times[3]) & (rng["timestamp"] < touchdown)
        assert np.any(invalid), "blind range not observed in FINAL"
        blind_at = rng["timestamp"][np.flatnonzero(invalid)[0]]
        after = (setpoint["timestamp"] > blind_at+120000) & (setpoint["timestamp"] < min(blind_at+650000,touchdown)) & (setpoint["phase"] == 4)
        assert np.any(after) and np.any(setpoint["rate_limit"][after] > 0), "no bounded extrapolation"
        if scenario == "timeout":
            late = (setpoint["timestamp"] > blind_at+850000) & (setpoint["timestamp"] < touchdown) & (setpoint["phase"] == 4)
            assert np.any(late) and np.all(setpoint["rate_limit"][late] == 0), "outage did not stop at timeout"
    if source == "rc":
        req = data("action_request")
        for state in (17,18):
            assert np.any((req["source"]==3) & (req["action"]==5) & (req["mode"]==state))
    if source == "joystick":
        status = data("vehicle_status")
        index = np.flatnonzero(status["arming_state"] == 2)[0]
        assert status["nav_state"][index] == 2
        manual = data("manual_control_setpoint")
        assert np.any((manual["valid"] == 1) & (manual["data_source"] >= 2))
    assert data("vehicle_status")["failsafe"].max() == 0
    assert data("vehicle_status")["arming_state"][-1] == 1
    result = dict(source=source, scenario=scenario, peak_tilt_deg=round(peak_tilt,2), rise_deg=rise.round(1).tolist(), hover_deg=hover.round(1).tolist(),
                  touchdown_deg=touch.round(1).tolist(), peak_height_m=round(float(h.max()),2))
    (out/"result.json").write_text(json.dumps(result, indent=2))
    print("PASS",result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--source", choices=["rc","gcs","joystick","nav"], default="rc")
    parser.add_argument("--instance", type=int, default=6)
    parser.add_argument("--build", type=Path, default=Path(__file__).resolve().parents[3] / "build/px4_sitl_default")
    parser.add_argument("--scenario", choices=["nominal","low","abort","delayed","blind","timeout","combined","guards"], default="nominal")
    args = parser.parse_args()
    run(args.build.resolve(), args.output.resolve(), args.instance, args.source, args.scenario)
