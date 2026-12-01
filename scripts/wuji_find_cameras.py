"""List the colour V4L2 device of each connected camera, and print a `cameras` setting to start from.

    $RAX_PYTHON scripts/wuji_find_cameras.py            # list; opens nothing
    $RAX_PYTHON scripts/wuji_find_cameras.py --snap     # also save one frame per camera to /tmp

An Intel RealSense exposes several /dev/video devices (depth, infrared, colour and their
metadata); the colour one offers the YUYV format, and that is the device the backend
opens. Needs `v4l2-ctl` (package v4l-utils). Close other programs that use the cameras
first: a camera can be open in one process at a time.
"""
import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def cameras():
    """[(camera label, colour device)], one per physical camera that has a YUYV device."""
    out = subprocess.run(['v4l2-ctl', '--list-devices'], capture_output=True, text=True).stdout
    found, label, done = [], None, set()
    for line in out.splitlines():
        if line and not line.startswith('\t'):
            label = line.strip().rstrip(':')
        elif line.strip().startswith('/dev/video') and label and label not in done:
            device = line.strip()
            formats = subprocess.run(['v4l2-ctl', '-d', device, '--list-formats'], capture_output=True, text=True).stdout
            if "'YUYV'" in formats:
                found.append((label, device))
                done.add(label)
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--snap', action='store_true', help='save one frame per camera to /tmp/<name>.jpg')
    args = parser.parse_args()
    if not shutil.which('v4l2-ctl'):
        sys.exit('v4l2-ctl not found (install v4l-utils)')
    found = cameras()
    if not found:
        sys.exit('no camera with a YUYV (colour) device found')
    names = ['front', 'side'] + [f'cam{k}' for k in range(2, len(found))]
    setting = [{'name': name, 'device': device} for name, (_, device) in zip(names, found)]
    for (label, device), spec in zip(found, setting):
        print(f"{spec['name']:6s} {device:14s} {label}")
    print('\n"cameras":', json.dumps(setting))
    print('\nRename front / side to match what each camera actually shows (check with --snap).')
    if args.snap:
        import cv2 as cv
        from services.wuji.camera import V4l2Camera
        for spec in setting:
            camera = V4l2Camera(spec['device'])
            time.sleep(1.5)
            latest = camera.read()
            camera.close()
            if latest is None:
                print(f"{spec['name']}: no frame ({camera.error})")
                continue
            path = f"/tmp/{spec['name']}.jpg"
            cv.imwrite(path, latest[1][:, :, ::-1])
            print(f"{spec['name']}: saved {path}")


if __name__ == '__main__':
    main()