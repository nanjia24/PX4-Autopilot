#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Drive a headless PX4 x500 SITL via simulated RC and verify the flight in ULog."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import tempfile
import time

import numpy as np
from pymavlink import mavutil
from pyulog import ULog


ALTITUDE, POSITION, ACRO, STABILIZED = 2, 3, 5, 7  # PX4 MAVLink custom main modes
NAV_STATE = {ALTITUDE: 1, POSITION: 2, ACRO: 10, STABILIZED: 15}
FINISHED, ABANDON, RECOVERY_FAILED = 7, 6, 8
MAV = mavutil.mavlink
MANUAL_COMPARISON = {"stabilized": STABILIZED, "acro": ACRO}
POSITION_CASES = ("position", "position-moving", "position-stick")
CASES = ("altitude", "stabilized", "acro", *POSITION_CASES, "nominal", "cancel", "stick-cancel", "mode-change",
         "rc-loss", "timeout", "gps-loss", "height-gate", "controller-loss")


class X500:
    def __init__(self, build, output, instance, console, flip_rate=None, gz_model="x500"):
        self.bin = build / "bin"
        self.output = output
        self.instance = instance
        self.target = instance + 1
        self.console = console
        self.rc = [1500, 1500, 1000, 1500, 1500, 1500, 1000, 1500]
        self.messages = {}
        self.parameter_values = {}
        self.heartbeat_at = 0.0
        self.link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570 + instance}", source_system=255)
        parameters = {
            "RC_CHAN_CNT": 8, "RC_MAP_ROLL": 1, "RC_MAP_PITCH": 2, "RC_MAP_THROTTLE": 3,
            "RC_MAP_YAW": 4, "RC_MAP_AUX1": 7, "COM_RC_IN_MODE": 0, "MC_FLIP_AUX": 1,
            "SDLOG_BACKEND": 0,  # The test starts the file logger with a larger buffer.
        }
        if flip_rate is not None:
            parameters["MC_FLIP_RATE"] = flip_rate

        env = dict(os.environ, HEADLESS="1", PX4_SIM_MODEL=f"gz_{gz_model}", PX4_GZ_WORLD="default",
                   PX4_GZ_MODEL_POSE="0,0,0.25,0,0,0", GZ_IP="127.0.0.1", GZ_PARTITION=f"px4_flip_{os.getpid()}_{instance}",
                   XDG_CACHE_HOME=str(output.parent / "cache"))
        env.update({f"PX4_PARAM_{name}": str(value) for name, value in parameters.items()})
        if gz_model == "fpv5":
            profile = Path(__file__).with_name("fpv5_vx2207_flip.params")
            for line in profile.read_text().splitlines():
                if line and not line.startswith("#"):
                    _, _, name, value, _ = line.split()
                    env.setdefault(f"PX4_PARAM_{name}", value)

        rootfs = build / "rootfs"
        shutil.copy(rootfs / "gz_env.sh", output)
        self.process = subprocess.Popen(
            [self.bin / "px4", "-i", str(instance), "-d", "-w", output, build / "etc"],
            cwd=output, env=env, stdout=console, stderr=subprocess.STDOUT, start_new_session=True,
        )

    def stop(self):
        if self.process.poll() is None:
            for module, args in (("perf", ()), ("logger", ("stop",)), ("shutdown", ())):
                try:
                    subprocess.run([self.bin / f"px4-{module}", "--instance", str(self.instance), *args],
                                   cwd=self.output, stdout=self.console, stderr=subprocess.STDOUT,
                                   timeout=8, check=False)
                except subprocess.TimeoutExpired:
                    break
        # rcS starts Gazebo in the same process group as the SITL instance.
        try:
            os.killpg(self.process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        self.process.wait(timeout=10)
        self.link.close()

    def send_pilot_input(self):
        # Ensure rc_update samples each commanded input in lockstep when
        # two simulator packets arrive at the same PX4 timestamp.
        self.rc[7] ^= 1  # Unmapped channel
        self.link.mav.rc_channels_override_send(self.target, 1, *self.rc)

    def pump(self, duration, done=None, send_rc=True):
        deadline = time.monotonic() + duration

        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise RuntimeError(f"SITL exited with status {self.process.returncode}")

            if time.monotonic() >= self.heartbeat_at:
                self.link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                self.heartbeat_at = time.monotonic() + 0.8

            if send_rc:
                self.send_pilot_input()

            while (message := self.link.recv_match()) is not None:
                if message.get_srcSystem() == self.target:
                    self.messages[message.get_type()] = message
                    if message.get_type() == "PARAM_VALUE":
                        self.parameter_values[message.param_id] = message

            if done and done():
                return

            time.sleep(0.025)

        if done:
            recent = {name: str(self.messages.get(name)) for name in
                      ("HEARTBEAT", "LOCAL_POSITION_NED", "ATTITUDE", "STATUSTEXT", "COMMAND_ACK")}
            raise RuntimeError(f"Timed out waiting for SITL. Last messages: {recent}")

    def flight_time(self):
        return self.messages["LOCAL_POSITION_NED"].time_boot_ms

    def advance(self, seconds, send_rc=True):
        end = self.flight_time() + round(seconds * 1000)
        self.pump(5 + 3 * seconds, lambda: self.flight_time() >= end, send_rc=send_rc)

    def command(self, number, *args):
        self.link.mav.command_long_send(self.target, 1, number, 0, *args, *([0] * (7 - len(args))))

    def mode(self, main):
        self.command(MAV.MAV_CMD_DO_SET_MODE, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main)
        self.pump(5, lambda: self.messages["HEARTBEAT"].custom_mode >> 16 == main)

    def parameter(self, name, value):
        self.parameter_values.pop(name, None)
        # PX4 uses bytewise encoding for integer MAVLink parameters.
        if isinstance(value, int):
            wire_value = struct.unpack("<f", struct.pack("<i", value))[0]
            kind = MAV.MAV_PARAM_TYPE_INT32
        else:
            wire_value = value
            kind = MAV.MAV_PARAM_TYPE_REAL32

        self.link.mav.param_set_send(self.target, 1, name.encode(), wire_value, kind)
        self.pump(5, lambda: name in self.parameter_values)
        return self.parameter_values[name]

    def armed(self):
        return bool(self.messages["HEARTBEAT"].base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)

    def height(self):
        position = self.messages.get("LOCAL_POSITION_NED")
        return -position.z if position else -math.inf

    def takeoff(self, check_ground=False):
        self.pump(40, lambda: "HEARTBEAT" in self.messages and "LOCAL_POSITION_NED" in self.messages)
        subprocess.run([self.bin / "px4-logger", "--instance", str(self.instance), "start",
                        "-m", "file", "-b", "8192", "-t", "-f", "-p", "ekf2_timestamps"],
                       cwd=self.output, stdout=self.console, stderr=subprocess.STDOUT, timeout=8, check=True)
        self.pump(10)

        if check_ground:
            self.rc[6] = 2000
            self.pump(0.5)
            self.rc[6] = 1000
            self.pump(0.5)

        self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self.pump(6, self.armed)
        self.command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, 24)
        self.pump(28, lambda: self.height() >= 21)
        self.rc[2] = 1500
        self.advance(0.8)
        self.mode(ALTITUDE)
        self.advance(1.5)

    def park_for_next_flip(self):
        self.rc[2] = 1500
        self.mode(POSITION)
        self.advance(1.4)

        if self.height() < 22:
            self.rc[2] = 1850
            self.pump(25, lambda: self.height() >= 23)
            self.rc[2] = 1500
            self.advance(1.2)

    def trigger(self, roll=1610, pitch=1500, resume_sticks=(1500, 1500)):
        # Older scenario tables use (1500, 1500) to denote a right roll.
        # Send an explicit right stick after standby for that named maneuver.
        if roll == pitch == 1500:
            roll = 1610
        self.rc[0] = self.rc[1] = 1500
        self.rc[6] = 2000
        self.advance(0.16)
        self.rc[0], self.rc[1] = roll, pitch
        self.advance(0.16)
        self.rc[0], self.rc[1] = resume_sticks

    def lower_aux(self):
        self.rc[0] = self.rc[1] = 1500
        self.rc[6] = 1000
        self.advance(0.55)

    def land(self):
        # Center inputs before landing to avoid manual override.
        self.rc[2] = 1500
        self.pump(0.5)
        self.command(MAV.MAV_CMD_NAV_LAND)
        self.pump(40, lambda: not self.armed())


def run_case(sim, case, direction_offset=0, delayed_acro_throttle=False):
    sim.takeoff(check_ground=case == "nominal")

    if case == "altitude":
        directions = [(1500, 1500), (1390, 1500), (1500, 1610), (1500, 1390)]
        for roll, pitch in directions[direction_offset:] + directions[:direction_offset]:
            sim.park_for_next_flip()
            sim.mode(ALTITUDE)
            sim.rc[2] = 1500
            sim.advance(2)
            sim.pump(10, lambda: abs(sim.messages["LOCAL_POSITION_NED"].vz) < .12)
            sim.trigger(roll, pitch)
            sim.advance(5)
            sim.lower_aux()

    elif case in POSITION_CASES:
        directions = [(1610, 1500), (1390, 1500), (1500, 1610), (1500, 1390)]
        for roll, pitch in directions[direction_offset:] + directions[:direction_offset]:
            def horizontal_speed():
                position = sim.messages["LOCAL_POSITION_NED"]
                return math.hypot(position.vx, position.vy)

            sim.park_for_next_flip()
            sim.pump(18, lambda: horizontal_speed() < .15 and abs(sim.messages["LOCAL_POSITION_NED"].vz) < .12)
            if case != "position":
                sim.rc[0], sim.rc[1] = roll, pitch
                sim.pump(12, lambda: horizontal_speed() > .45)

            # The held-stick test changes the commanded translation to the other axis after AUX.
            resume = (1500, 1500)
            if case == "position-stick":
                resume = (1610, 1500) if pitch != 1500 else (1500, 1610)
            sim.trigger(roll, pitch, resume)
            sim.advance(5)
            sim.lower_aux()

    elif case in MANUAL_COMPARISON:
        mode = MANUAL_COMPARISON[case]
        directions = [(1500, 1500), (1390, 1500), (1500, 1610), (1500, 1390)]
        for roll, pitch in directions[direction_offset:] + directions[:direction_offset]:
            sim.rc[2] = 1500
            sim.mode(POSITION)
            sim.advance(1.5)
            if sim.height() < 32:
                sim.rc[2] = 1850
                sim.pump(30, lambda: sim.height() >= 33)
                sim.rc[2] = 1500
            sim.advance(2)
            sim.pump(15, lambda: abs(sim.messages["LOCAL_POSITION_NED"].vz) < .12)
            if mode == ACRO and not delayed_acro_throttle:
                sim.messages.pop("ATTITUDE_TARGET", None)
                sim.pump(5, lambda: "ATTITUDE_TARGET" in sim.messages and abs(sim.messages["LOCAL_POSITION_NED"].vz) < .12)
            target = sim.messages.get("ATTITUDE_TARGET")
            hover = target.thrust if target else None
            if mode == ACRO and (hover is None or not .1 < hover < .9):
                raise RuntimeError("Missing hover thrust before Acro entry")
            if mode == ACRO and not delayed_acro_throttle:
                sim.rc[2] = round(1000 + 1000 * hover)
            sim.mode(mode)
            if mode == ACRO and delayed_acro_throttle:
                sim.rc[2] = round(1000 + 1000 * hover)
            sim.trigger(roll, pitch)
            sim.advance(2.85)
            sim.lower_aux()
        sim.rc[2] = 1500
        sim.mode(POSITION)

    elif case == "nominal":
        for mode, roll, pitch in ((ALTITUDE, 1500, 1500), (STABILIZED, 1390, 1500),
                                  (POSITION, 1500, 1610), (ACRO, 1500, 1390)):
            sim.park_for_next_flip()
            if mode == ACRO:
                target = sim.messages.get("ATTITUDE_TARGET")
                hover = target.thrust if target else 0.6
                sim.rc[2] = round(1000 + 1000 * min(max(hover, 0.5), 0.85))
            sim.mode(mode)
            sim.trigger(roll, pitch)
            sim.advance(2.0 if mode == ALTITUDE else 1.6)
            sim.lower_aux()

        sim.mode(ALTITUDE)

    elif case == "controller-loss":
        sim.trigger()
        client = [sim.bin / "px4-mc_att_control", "--instance", str(sim.instance)]
        subprocess.run([*client, "stop"], cwd=sim.output, stdout=sim.console, stderr=subprocess.STDOUT,
                       timeout=5, check=True)
        sim.advance(.3)
        subprocess.run([*client, "start"], cwd=sim.output, stdout=sim.console, stderr=subprocess.STDOUT,
                       timeout=5, check=True)
        sim.advance(2)

    elif case == "height-gate":
        sim.parameter("MC_FLIP_MIN_ALT", 50.0)
        sim.trigger()
        sim.advance(.4)
        sim.parameter("MC_FLIP_MIN_ALT", 15.0)
        sim.advance(.5)  # Raising eligibility while AUX is held must not start a flip.
        sim.lower_aux()
        sim.trigger()
        sim.advance(2)

    elif case == "gps-loss":
        sim.parameter("EKF2_GPS_CTRL", 0)
        # The default EKF loses horizontal aiding about four seconds after fusion stops.
        sim.advance(3.4)
        sim.trigger()
        sim.advance(2)

    else:
        if case == "timeout":
            sim.parameter("MC_ROLLRATE_K", 0.0)

        sim.trigger()

        if case == "rc-loss":
            sim.advance(1.9, send_rc=False)
            sim.rc[6] = 1000
            sim.advance(1.4)

        else:
            sim.advance(0.34)

            if case == "cancel":
                sim.lower_aux()
            elif case == "stick-cancel":
                sim.rc[0] = 2000
                sim.advance(0.15)
                sim.rc[0] = 1500
            elif case == "mode-change":
                sim.mode(POSITION)

            sim.advance(1.65)

        if case == "timeout":
            sim.parameter("MC_ROLLRATE_K", 1.0)

    if case == "gps-loss":
        sim.parameter("EKF2_GPS_CTRL", 7)
        sim.advance(2)

    sim.lower_aux()
    sim.land()


def summarize(path, case):
    ulog = ULog(str(path))
    dataset = lambda name: ulog.get_dataset(name).data
    status = dataset("mc_flip_status")
    rates = dataset("mc_flip_rates_setpoint")
    gyro = dataset("vehicle_angular_velocity")
    position = dataset("vehicle_local_position")
    attitude = dataset("vehicle_attitude")
    modes = dataset("vehicle_control_mode")
    nav = dataset("vehicle_status")
    motors = dataset("actuator_motors")
    failsafe = dataset("failsafe_flags")
    fault = dataset("failure_detector_status")
    summaries = []
    traces = []

    for start in sorted(set(status["started"])):
        rows = status["started"] == start
        phases = list(map(int, status["state"][rows]))
        history = [phase for i, phase in enumerate(phases) if i == 0 or phase != phases[i - 1]]
        end = status["timestamp"][rows][-1]
        axis = int(status["axis"][rows][0])
        sign = int(status["direction"][rows][0])
        reason = int(status["reason"][rows][-1])
        in_position = (position["timestamp"] >= start - 100000) & (position["timestamp"] <= end)
        before_position = np.searchsorted(position["timestamp"], start, side="right") - 1
        in_motors = (motors["timestamp"] >= start) & (motors["timestamp"] <= end)
        motor_output = np.stack([motors[f"control[{index}]"][in_motors] for index in range(4)])
        in_rates = (rates["timestamp"] >= start) & (rates["timestamp"] <= end)
        in_gyro = (gyro["timestamp"] >= start) & (gyro["timestamp"] <= end)
        actual_rate = sign * np.rad2deg(gyro[f"xyz[{axis}]"][in_gyro])
        desired_rate = sign * np.rad2deg(rates[("roll", "pitch")[axis]][in_rates])
        in_fault = (fault["timestamp"] >= start) & (fault["timestamp"] <= end)
        # Compare actual and held target rates after the initial 150 ms and before recovery.
        gyro_time = gyro["timestamp"][in_gyro]
        phase_time = status["timestamp"][rows]
        phase = np.array(phases)
        spin_start = phase_time[phase == 1]
        spin_origin = spin_start[0] if phases[0] == 0 and spin_start.size else start
        sampled_phase = phase[np.maximum(np.searchsorted(phase_time, gyro_time, side="right") - 1, 0)]
        spin = (gyro_time >= spin_origin + 150000) & (sampled_phase > 0) & (sampled_phase < 5)
        target_index = np.maximum(np.searchsorted(rates["timestamp"], gyro_time[spin], side="right") - 1, 0)
        target_rate = sign * np.rad2deg(rates[("roll", "pitch")[axis]][target_index])
        rate_rmse = float(np.sqrt(np.mean((actual_rate[spin] - target_rate) ** 2))) if np.any(spin) else None
        in_failsafe = (failsafe["timestamp"] >= start) & (failsafe["timestamp"] <= end)
        last_failsafe = max(np.searchsorted(failsafe["timestamp"], start, side="right") - 1, 0)
        invalid_on_entry = bool(failsafe["local_position_invalid"][last_failsafe])
        invalid_during = bool(np.any(failsafe["local_position_invalid"][in_failsafe]))
        releases = np.flatnonzero((modes["timestamp"] >= end) & (modes["flag_control_mc_flip_enabled"] == 0))
        assert len(releases) != 0, "Commander did not relinquish Flip control"
        entered = max(np.searchsorted(nav["timestamp"], start, side="right") - 1, 0)
        released = np.searchsorted(nav["timestamp"], modes["timestamp"][releases[0]], side="right") - 1
        def tilt_at(timestamp):
            i = np.argmin(abs(attitude["timestamp"].astype(float) - float(timestamp)))
            cosine = 1 - 2 * (attitude["q[1]"][i] ** 2 + attitude["q[2]"][i] ** 2)
            return float(np.rad2deg(np.arccos(np.clip(cosine, -1, 1))))

        released_at = modes["timestamp"][releases[0]]
        after = (position["timestamp"] >= start) & (position["timestamp"] <= released_at + 1000000)
        abandoned = phase_time[np.array(phases) == ABANDON]
        metrics = {
            "release_delay_after_last_status_ms": (int(released_at) - int(end)) / 1e3,
            "axis": ("roll", "pitch")[axis],
            "direction": sign,
            "states": history,
            "reason": reason,
            "duration_s": float((int(end) - int(start)) / 1e6),
            "rotation_deg": float(np.rad2deg(status["rotation_rad"][rows][-1])),
            "peak_actual_rate_deg_s": float(max(actual_rate)),
            "spin_tracking_rmse_deg_s": rate_rmse,
            "release_tilt_deg": tilt_at(modes["timestamp"][releases[0]]),
            "abort_tilt_deg": tilt_at(abandoned[0]) if len(abandoned) else None,
            "peak_target_rate_deg_s": float(max(desired_rate)),
            "altitude_loss_m": float(max(position["z"][in_position]) - position["z"][before_position]),
            "altitude_loss_through_1s_after_release_m": float(max(position["z"][after]) - position["z"][before_position]),
            "max_horizontal_drift_m": float(max(np.hypot(position["x"][in_position] - position["x"][before_position],
                                                       position["y"][in_position] - position["y"][before_position]))),
            "max_motor_command": float(np.nanmax(motor_output)),
            "min_motor_command": float(np.nanmin(motor_output)),
            "upper_saturation_fraction": float(np.mean(np.nanmax(motor_output, axis=0) >= .999)),
            "attitude_protection_triggered": bool(np.any(fault["fd_roll"][in_fault] | fault["fd_pitch"][in_fault])),
            "entry_nav_state": int(nav["nav_state"][entered]),
            "release_nav_state": int(nav["nav_state"][released]),
            "position_invalid_on_entry": invalid_on_entry,
            "position_invalid": invalid_on_entry or invalid_during,
            "log_rate_gap_max_ms": float(np.max(np.diff(rates["timestamp"][in_rates]), initial=0) / 1e3),
        }
        summaries.append(metrics)
        traces.append({
            "start": int(start),
            "status_time": status["timestamp"][rows],
            "rotation": np.rad2deg(status["rotation_rad"][rows]),
            "gyro_time": gyro["timestamp"][in_gyro],
            "actual_rate": actual_rate,
            "rate_time": rates["timestamp"][in_rates],
            "desired_rate": desired_rate,
            "position_time": position["timestamp"][in_position],
            "height_change": position["z"][before_position] - position["z"][in_position],
            "motors_time": motors["timestamp"][in_motors],
            "motors": motor_output,
        })

    return summaries, traces, len(ulog.dropouts)


def assert_case(case, summaries, console, direction_offset=0, flip_rate=400):
    if case in ("nominal", "altitude", *MANUAL_COMPARISON, *POSITION_CASES):
        if case == "nominal":
            assert console.count("Flip rejected: flight state") == 1
        expected = [("roll", 1), ("roll", -1), ("pitch", -1), ("pitch", 1)]
        if case != "nominal":
            expected = expected[direction_offset:] + expected[:direction_offset]
        assert [(row["axis"], row["direction"]) for row in summaries] == expected, summaries
        mode = POSITION if case in POSITION_CASES else MANUAL_COMPARISON.get(case, ALTITUDE)
        expected_modes = [NAV_STATE[mode]] * 4 if case != "nominal" else [
            NAV_STATE[ALTITUDE], NAV_STATE[STABILIZED], NAV_STATE[POSITION], NAV_STATE[ACRO],
        ]
        assert [row["entry_nav_state"] for row in summaries] == expected_modes, summaries
        for row in summaries:
            states = row["states"]
            if row["entry_nav_state"] == NAV_STATE[POSITION] and states[0] == 0:
                states = states[1:]
            assert states == ([1, 2, 5, FINISHED] if row["axis"] == "roll" else
                              [1, 3, 4, 5, FINISHED]), row
            assert row["reason"] == 0 and 350 <= row["rotation_deg"] <= 370, row
            assert abs(row["peak_target_rate_deg_s"] - flip_rate) < 1, row
            assert flip_rate - 70 <= row["peak_actual_rate_deg_s"] < flip_rate + 130, row
            assert row["spin_tracking_rmse_deg_s"] < 40, row
            assert row["entry_nav_state"] == row["release_nav_state"], row

    elif case == "controller-loss":
        assert len(summaries) == 1 and "Flip stopped (8, recovered: 0)" in console
        row = summaries[0]
        # Stopping the module also removes its publisher. Commander can see that
        # loss before the 120 ms heartbeat deadline. ULog decimates status by 20 ms.
        assert FINISHED not in row["states"] and 0 <= row["release_delay_after_last_status_ms"] <= 160, row
        assert row["release_nav_state"] == NAV_STATE[ALTITUDE] and "Disarmed by landing" in console

    else:
        assert len(summaries) == 1, summaries
        row = summaries[0]
        expected_reason = {"cancel": 1, "stick-cancel": 2, "rc-loss": 3, "mode-change": 4,
                           "timeout": 5, "gps-loss": 0, "height-gate": 0}[case]
        assert row["reason"] == expected_reason, row
        assert row["states"][-1] == FINISHED, row

        if case == "height-gate":
            assert console.count("Flip rejected: height") == 1 and ABANDON not in row["states"], row
        elif case != "gps-loss":
            assert ABANDON in row["states"], row
        else:
            assert not row["position_invalid_on_entry"] and row["position_invalid"] and row["rotation_deg"] >= 350, row

        if case == "mode-change":
            assert row["release_nav_state"] == NAV_STATE[POSITION], row

    assert all(not row["attitude_protection_triggered"] for row in summaries), summaries


def plot(path, summaries, traces):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(traces), 4, figsize=(15, 2.6 * len(traces)), squeeze=False, layout="constrained")

    for row, trace, label in zip(axes, traces, summaries):
        start = trace["start"]
        time_s = lambda key: (trace[key].astype(float) - start) / 1e6
        row[0].plot(time_s("status_time"), trace["rotation"])
        row[0].set_ylabel(f"{label['axis']} {label['direction']:+d}\nAngle (deg)")
        row[1].plot(time_s("rate_time"), trace["desired_rate"], label="Target")
        row[1].plot(time_s("gyro_time"), trace["actual_rate"], label="Measured")
        row[2].plot(time_s("position_time"), trace["height_change"])
        row[3].plot(time_s("motors_time"), trace["motors"].T)
        for ax in row:
            ax.set_xlabel("Time (s)")
            ax.grid(alpha=0.3)

    for ax, title in zip(axes[0], ("Rotation", "Body rate (deg/s)", "Height change (m)", "Motor commands")):
        ax.set_title(title)
    axes[0][1].legend()
    fig.savefig(path, dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=CASES + ("all",))
    parser.add_argument("--build", type=Path, default=Path("build/px4_sitl_default"))
    parser.add_argument("--output", type=Path, default=Path("build/flip-validation"))
    parser.add_argument("--instance", type=int, default=8, choices=range(1, 10))
    parser.add_argument("--direction-offset", type=int, default=0, choices=range(4), help="first direction in the Altitude comparison")
    parser.add_argument("--delayed-acro-throttle", action="store_true", help="reproduce the initial Acro mode-switch timing experiment")
    parser.add_argument("--gz-model", default="x500", help="Gazebo model name for the selected SITL build")
    parser.add_argument("--flip-rate", type=int, help="Flip target in deg/s (60 through 1000)")
    args = parser.parse_args()
    if args.flip_rate is not None and not 60 <= args.flip_rate <= 1000:
        parser.error("--flip-rate must be from 60 through 1000 deg/s")
    args.output.mkdir(parents=True, exist_ok=True)

    results = {}
    for case in CASES if args.case == "all" else (args.case,):
        output = Path(tempfile.mkdtemp(prefix=f"{case}-", dir=args.output)).resolve()
        print(f"{case}: {output}", flush=True)
        console_file = output / "console.log"
        error = None
        with console_file.open("w") as console:
            sim = X500(args.build.resolve(), output, args.instance, console, args.flip_rate, args.gz_model)
            try:
                run_case(sim, case, args.direction_offset, args.delayed_acro_throttle)
            except Exception as exc:
                error = exc
            finally:
                sim.stop()

        try:
            log = max((output / "log").rglob("*.ulg"), key=lambda item: item.stat().st_size)
            report, traces, dropouts = summarize(log, case)
            (output / "results.json").write_text(json.dumps({
                "case": case, "ulg": str(log.relative_to(output)), "dropouts": dropouts, "flips": report,
            }, indent=2) + "\n")
            if traces:
                plot(output / "curves.png", report, traces)
            assert_case(case, report, console_file.read_text(errors="replace"), args.direction_offset, args.flip_rate or 400)
        except Exception as exc:
            error = error or exc

        if error:
            results[case] = str(error)
            print(f"{case}: FAIL ({error})", flush=True)
        else:
            results[case] = "pass"
            print(f"{case}: PASS", flush=True)

    return int(any(result != "pass" for result in results.values()))


if __name__ == "__main__":
    raise SystemExit(main())
