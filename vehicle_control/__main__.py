"""Run the manual mock dashboard, optionally with a read-only camera."""

import argparse
from contextlib import nullcontext
import os
import tkinter as tk

from .control import ControlLogger, MockTransport, SafetyController, Watchdog
from .dashboard import Dashboard
from .model import CalibrationProfile, VehicleConfig
from .transport import LinkConfig, ReferenceTransport


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--camera', action='store_true', help='Enable RTSP preview only')
    mode.add_argument('--protocol-preview', choices=('steering', 'manual'),
                      help='Inspect encoded commands in memory, without camera or network')
    parser.add_argument('--max-throttle', type=float, default=.30, help='Normalized magnitude (0, 1]')
    parser.add_argument('--max-steering', type=float, default=.60, help='Normalized magnitude (0, 1]')
    parser.add_argument('--acceleration', type=float, default=.60, help='Normalized units per second')
    parser.add_argument('--check-profile', metavar='JSON', help='Validate local calibration notes and exit')
    args = parser.parse_args()
    try:
        if args.check_profile:
            profile = CalibrationProfile.load(args.check_profile)
            print('Format OK. Unverified measurement fields supplied:',
                  sum(value is not None for value in vars(profile).values()))
            return
        config = VehicleConfig(args.max_throttle, args.max_steering, args.acceleration)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    camera = nullcontext()
    if args.camera:
        from physical_camera.feed import CameraConfig, CameraFeed
        url = os.getenv('EX4_RTSP_URL')
        camera = CameraFeed(CameraConfig(url=url) if url else CameraConfig())
    link = MockTransport()
    if args.protocol_preview:
        link = ReferenceTransport(LinkConfig(steering_only=args.protocol_preview == 'steering'))
        link.open()
    root = tk.Tk()
    log = ControlLogger(config, mode=link.mode)
    print(f'{link.mode}. Physical output disabled. Log: {log.path}', flush=True)
    try:
        control = SafetyController(link, config, logger=log)
        with camera as feed, Watchdog(control):
            window = Dashboard(root, control, feed)
            root.mainloop()
            if window.error:
                raise window.error
    finally:
        root.destroy()
        log.close()


if __name__ == '__main__':
    main()
