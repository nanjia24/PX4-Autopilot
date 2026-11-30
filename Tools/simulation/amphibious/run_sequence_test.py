"""Build the host regression using the exact board includes and definitions from SITL."""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("build", type=Path)
args = parser.parse_args()
db = json.loads((args.build / "compile_commands.json").read_text())
entry = next(row for row in db if row["file"].endswith("/MulticopterPositionControl.cpp"))
command = shlex.split(entry["command"])
flags = [s for s in command[1:] if s.startswith(("-D", "-I", "-std=")) and s != "-DNDEBUG"]
with tempfile.TemporaryDirectory() as work:
    exe = Path(work) / "sequence_test"
    subprocess.run([command[0], *flags, Path(__file__).with_name("sequence_test.cpp"), "-o", exe], check=True)
    subprocess.run([exe], check=True)
