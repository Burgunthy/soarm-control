"""Read-only inventory for SO-101; does not open ports, cameras or motors."""
from pathlib import Path
import importlib.util
import json
import platform
import sys
from serial.tools import list_ports


def main():
    ports = [{"device": p.device, "description": p.description, "vid": p.vid, "pid": p.pid}
             for p in list_ports.comports()]
    calibration_roots = [Path.home()/'.cache/huggingface/lerobot/calibration/robots/so101_follower',
                         Path.home()/'.cache/huggingface/lerobot/calibration/teleoperators/so101_leader']
    calibration_files = [str(p) for root in calibration_roots if root.exists() for p in root.glob('*.json')]
    report = {"platform": platform.platform(), "python": sys.version.split()[0],
              "serial_ports": ports, "calibration_files_found": calibration_files,
              "packages": {n: importlib.util.find_spec(n) is not None
                           for n in ('lerobot', 'serial', 'cv2', 'numpy')},
              "hardware_opened": False, "motors_energized": False}
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
