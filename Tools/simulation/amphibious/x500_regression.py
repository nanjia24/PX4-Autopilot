"""Exercise stock auto takeoff and landing using an isolated localhost SITL instance."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from pymavlink import mavutil

MAV = mavutil.mavlink


def run(build, out, instance):
    out.mkdir(parents=True)
    shutil.copy(build / "rootfs/gz_env.sh", out)
    env = dict(os.environ, HEADLESS="1", PX4_SIM_MODEL="gz_x500", PX4_GZ_WORLD="default",
               GZ_IP="127.0.0.1", GZ_PARTITION=f"morph_native_{os.getpid()}",
               PX4_PARAM_COM_RC_IN_MODE="4", PX4_PARAM_SDLOG_MODE="1")
    link = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570 + instance}", source_system=255)
    state = {}
    rows = []

    def command(number, *args):
        link.mav.command_long_send(instance + 1, 1, number, 0, *args, *([0] * (7 - len(args))))

    def wait(until, timeout):
        deadline = time.monotonic() + timeout
        heartbeat_at = 0
        while time.monotonic() < deadline:
            if sim.poll() is not None:
                raise RuntimeError("SITL exited")
            if time.monotonic() >= heartbeat_at:
                link.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                heartbeat_at = time.monotonic() + .8
            while (msg := link.recv_match()) is not None:
                if msg.get_srcSystem() == instance + 1:
                    state[msg.get_type()] = msg
                    if msg.get_type() == "LOCAL_POSITION_NED":
                        rows.append((msg.time_boot_ms, -msg.z))
            if until():
                return
            time.sleep(.02)
        raise RuntimeError(f"timeout: {state.get('STATUSTEXT')} {state.get('COMMAND_ACK')}")

    def armed():
        return bool(state["HEARTBEAT"].base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)

    with (out / "console.log").open("w") as log:
        sim = subprocess.Popen([build / "bin/px4", "-i", str(instance), "-d", "-w", out, build / "etc"],
                               cwd=out, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            wait(lambda: "HEARTBEAT" in state and rows and rows[-1][0] > 10000, 50)
            command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            wait(armed, 12)
            command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), 4)
            wait(lambda: rows[-1][1] > 3.6, 30)
            command(MAV.MAV_CMD_NAV_LAND)
            wait(lambda: not armed() and rows[-1][1] < 0.35, 45)
            print("PASS", "peak_m", round(max(z for _, z in rows), 3), "landed_m", round(rows[-1][1], 3), flush=True)
        finally:
            (out / "height.json").write_text(json.dumps(rows))
            if sim.poll() is None:
                subprocess.run([build / "bin/px4-shutdown", "--instance", str(instance)], cwd=out,
                               stdout=log, stderr=log, timeout=8)
            try:
                os.killpg(sim.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            sim.wait(timeout=10)
            link.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--instance", type=int, default=4)
    args = parser.parse_args()
    run(args.build.resolve(), args.output.resolve(), args.instance)
