"""Run a USB bench capture from RAM and save its output on the Mac."""
import argparse
import glob
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from urllib.request import Request, urlopen

PREPARE_BOARD = '''
import os
import sys
from machine import Pin

if sys.platform != "esp32" or "ESP32S3" not in os.uname().machine.upper().replace("-", ""):
    raise RuntimeError("Expected an ESP32-S3 running MicroPython")

# Rev C uses active-high DIS. Hold both STEP outputs low during IMU captures.
Pin(9, Pin.OUT, value=1)
Pin(5, Pin.OUT, value=0)
Pin(7, Pin.OUT, value=0)
'''


def capture(script, output, port=None, *, duration_us=None):
    script = Path(script).resolve(strict=True)
    if not script.is_file():
        raise ValueError(f"Expected a board script: {script}")
    output = Path(output)
    if output.exists():
        raise FileExistsError(f"Choose a new output file: {output}")
    if not output.parent.is_dir():
        raise FileNotFoundError(f"Output directory does not exist: {output.parent}")

    remote = shutil.which("mpremote")
    if not remote:
        raise RuntimeError("mpremote was not found on this Mac")
    if port is None:
        ports = glob.glob("/dev/cu.usbmodem*")
        if len(ports) != 1:
            raise RuntimeError("Connect one ESP32 USB device or specify --port")
        port = ports[0]
    command = [remote, "connect", port]
    prepare = PREPARE_BOARD
    if duration_us is not None:
        prepare += f"\nBENCH_CAPTURE_US = {int(duration_us)}\n"

    preview = os.environ.get("BALANCEBOT_CAPTURE_PREVIEW") if script.name == "capture_mpu6050.py" else None
    if preview:
        prepare += "\nBENCH_CAPTURE_PREVIEW = True\n"
    print(f"Starting {script.name} from RAM on {port}.", file=sys.stderr, flush=True)
    with output.open("xb") as recording:
        args = [*command, "resume", "exec", prepare, "run", str(script)]
        if preview:
            capture_with_preview(args, recording, preview)
        else:
            subprocess.run(args, stdout=recording, check=True)


def capture_with_preview(args, recording, origin):
    def dashboard(action, **fields):
        payload = json.dumps({"action": action, **fields}).encode()
        request = Request(origin + "/api/control", payload,
                          {"Origin": origin, "Content-Type": "application/json"})
        with urlopen(request, timeout=1):
            pass

    dashboard("start-preview")
    try:
        with subprocess.Popen(args, stdout=subprocess.PIPE,
                              env={**os.environ, "PYTHONUNBUFFERED": "1"}) as process:
            for line in process.stdout:
                if line.startswith(b"PREVIEW "):
                    try:
                        dashboard("preview-sample", sample=list(map(int, line.split()[1:])))
                    except OSError:
                        pass
                else:
                    recording.write(line)
            if code := process.wait():
                raise subprocess.CalledProcessError(code, args)
    finally:
        try:
            dashboard("stop-preview")
        except OSError:
            pass


def main(script=None):
    parser = argparse.ArgumentParser(description=__doc__)
    if script is None:
        parser.add_argument("script", type=Path, help="MicroPython script to run from RAM")
    parser.add_argument("output", type=Path, help="New local file for the capture output")
    parser.add_argument("--port", help="ESP32-S3 serial port when USB auto-selection is ambiguous")
    args = parser.parse_args()
    capture(script if script is not None else args.script, args.output, args.port)


if __name__ == "__main__":
    main()
