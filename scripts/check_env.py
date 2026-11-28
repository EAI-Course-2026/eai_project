"""Read-only software/serial check: does not open cameras or command motors."""
import argparse
import importlib
import importlib.metadata
import importlib.util
import json
import platform
import shutil
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--require-video', action='store_true', help='Also require the external FFmpeg executable')
args = parser.parse_args()

print(f"Python: {sys.version.split()[0]} ({sys.executable})")
print(f"Platform: {platform.system()} {platform.machine()}")
failed = not (3, 12) <= sys.version_info < (3, 13)
try:
    dist = importlib.metadata.distribution('lerobot')
    source = json.loads(dist.read_text('direct_url.json') or '{}')
    commit = source.get('vcs_info', {}).get('commit_id')
    print(f'LeRobot source commit: {commit or "not a Git installation"}')
    # The control environment uses the official release from the package index, not a checkout.
    failed = failed or dist.version != '0.7.0' or commit is not None
except Exception as exc:
    print(f'FAIL LeRobot source: {exc}')
    failed = True
# SCS215 register access goes through the plugin's own pyserial protocol (eai_scs215); no servo SDK.
for package, module in [("lerobot", "lerobot"), ("lerobot_robot_scs215", "lerobot_robot_scs215"), ("torch", "torch"), ("opencv-python-headless", "cv2"), ("pyserial", "serial"), ("av", "av")]:
    try:
        loaded = importlib.import_module(module)
        print(f"OK {package}: {importlib.metadata.version(package)}")
        if module == "torch":
            print(f"  MPS available: {loaded.backends.mps.is_available()}")
            print(f"  CUDA available: {loaded.cuda.is_available()}")
            if loaded.backends.mps.is_available():
                x = loaded.ones(4, device="mps")
                assert (x + x).sum().item() == 8
                print("  MPS tensor operation: OK")
    except Exception as exc:
        failed = True
        print(f"FAIL {package}: {type(exc).__name__}: {exc}")
try:
    import eai_scs215.protocol

    print("OK eai_scs215: shared SCS protocol (shipped inside lerobot_robot_scs215)")
except Exception as exc:
    failed = True
    print(f"FAIL eai_scs215: {type(exc).__name__}: {exc}")
if importlib.util.find_spec("scservo_sdk") is not None:
    failed = True
    print("FAIL feetech-servo-sdk: installed; the 0.7.0 control environment must not carry the servo SDK")
ffmpeg = shutil.which("ffmpeg")
print(f"FFmpeg: {ffmpeg or 'MISSING'}")
failed = failed or (args.require_video and ffmpeg is None)
try:
    from serial.tools import list_ports
    ports = sorted(port.device for port in list_ports.comports())
except ImportError:
    ports = []
print(f"Candidate robot serial ports: {ports or 'none; hardware not verified'}")
print("This check does not test camera capture or robot calibration/motion.")
sys.exit(1 if failed else 0)
