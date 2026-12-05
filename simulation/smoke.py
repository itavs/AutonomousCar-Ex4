"""Repeatable open-loop DonkeySim experiment. No lane detector or driving policy."""

import argparse
from collections import deque
import hashlib
import html
import importlib.metadata
import json
import logging
import math
import os
from pathlib import Path
import platform
import socket
import subprocess
import threading
import time

import gymnasium as gym
import gym_donkeycar  # Registers the environments.
import numpy as np
from PIL import Image

from .prepare import CONFIG, DEFAULT_PLAYER, ROOT


def yaw_delta(a, b):
    return (a - b + 180) % 360 - 180


def image_difference(a, b):
    return float(np.abs(a.astype(np.float32) - b.astype(np.float32)).mean())


class Capture:
    """Snapshot image and pose from the same received telemetry message."""

    def __init__(self, handler):
        self.frames = deque(maxlen=2000)
        original = handler.fns["telemetry"]

        def receive(message):
            original(message)
            image = handler.image_array.copy()
            self.frames.append({
                "received": time.perf_counter(), "image": image,
                "hash": hashlib.sha256(image.tobytes()).hexdigest(),
                "pos": (handler.x, handler.y, handler.z), "yaw": handler.yaw,
                "speed": handler.speed, "steering_angle": message.get("steering_angle"),
            })

        handler.fns["telemetry"] = receive

    def since(self, start, stop=float("inf")):
        return [frame for frame in list(self.frames) if start <= frame["received"] <= stop]


def save_animation(frames, path):
    images = [Image.fromarray(frame["image"]) for frame in frames[::2]]
    if images:
        images[0].save(path, save_all=True, append_images=images[1:],
                       duration=100, loop=0)


def settled_reset(env, capture):
    env.reset()
    # reset() applies the brake. Allow fresh stopped messages to arrive before testing.
    end = time.perf_counter() + .35
    while time.perf_counter() < end:
        env.unwrapped.viewer.observe()
    if not capture.frames:
        raise RuntimeError("No camera telemetry after reset.")
    return capture.frames[-1]


def drive(env, steering, throttle, duration):
    start = time.perf_counter()
    action = np.array([steering, throttle], dtype=np.float32)
    while time.perf_counter() - start < duration:
        env.step(action)  # Gymnasium: observation, reward, terminated, truncated, info.
    return start, time.perf_counter()


def run_case(env, capture, label, steering, throttle, duration, output):
    initial = settled_reset(env, capture)
    Image.fromarray(initial["image"]).save(output / f"{label}_start.png")
    start, stop = drive(env, steering, throttle, duration)
    frames = capture.since(start, stop)
    if len(frames) < 2:
        raise RuntimeError(f"Insufficient received frames in {label}.")
    final = frames[-1]
    Image.fromarray(final["image"]).save(output / f"{label}_end.png")
    save_animation(frames, output / f"{label}.gif")
    response = None
    if steering:
        for frame in frames:
            if (abs(yaw_delta(frame["yaw"], initial["yaw"])) > 1 and
                    image_difference(frame["image"], initial["image"]) > 1):
                response = frame["received"] - start
                break
    result = {
        "case": label, "steering": steering, "throttle": throttle,
        "duration_s": stop - start, "received_frames": len(frames),
        "start_pos": initial["pos"], "end_pos": final["pos"],
        "displacement_scene_units": math.dist(initial["pos"], final["pos"]),
        "yaw_change_deg": yaw_delta(final["yaw"], initial["yaw"]),
        "image_change_mae_0_255": image_difference(initial["image"], final["image"]),
        "distinct_images": len({frame["hash"] for frame in frames}),
        "command_to_observed_yaw_and_image_s": response,
    }
    print(json.dumps(result), flush=True)
    return result, final["image"]


def write_report(output, result):
    cards = []
    for row in result["cases"]:
        label = row["case"]
        cards.append(f'<section><h2>{html.escape(label)}</h2>'
                     f'<p>steering {row["steering"]}; throttle {row["throttle"]}</p>'
                     f'<img src="{label}.gif" width="640" alt="Rendered FPV motion">'
                     f'<p>yaw {row["yaw_change_deg"]:.2f} degrees; '
                     f'displacement {row["displacement_scene_units"]:.3f} scene units</p></section>')
    checks = "".join(f'<li>{html.escape(name)}: {"PASS" if passed else "FAIL"}</li>'
                     for name, passed in result["checks"].items())
    (output / "report.html").write_text(
        '<!doctype html><meta charset="utf-8"><title>Ex4 FPV smoke test</title>'
        '<style>body{font:17px system-ui;max-width:1400px;margin:30px auto;background:#141922;'
        'color:#eee}main{display:flex;flex-wrap:wrap;gap:20px}section{background:#232c39;'
        'padding:15px}img{max-width:100%;image-rendering:auto}a{color:#9ed3ff}</style>'
        '<h1>Ex4: DonkeySim open-loop smoke test</h1>'
        '<p>Freshly generated simulator frames. These are fixed input traces, not autonomous driving.</p>'
        f'<p>Received image rate: {result["frame_rate"]["fps"]:.2f} FPS over '
        f'{result["frame_rate"]["duration_s"]:.3f} seconds.</p><ul>{checks}</ul>'
        '<p><a href="results.json">Measurements</a> | <a href="curve.gif">Fixed corner trace</a></p>'
        '<main>' + "".join(cards) + '</main>', encoding="utf-8")


def open_report(path):
    """Open a browser directly, without changing Windows file associations."""
    if os.name == "nt":
        import winreg
        for browser in ["chrome.exe", "msedge.exe"]:
            for hive in [winreg.HKEY_CURRENT_USER, winreg.HKEY_LOCAL_MACHINE]:
                try:
                    with winreg.OpenKey(hive, rf"Software\Microsoft\Windows\CurrentVersion\App Paths\{browser}") as key:
                        executable = winreg.QueryValue(key, None)
                    subprocess.Popen([executable, "--new-window", str(path)],
                                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, close_fds=True)
                    return
                except OSError:
                    continue
    print("Open runs/simulation-smoke/report.html in a web browser to view the FPV replay.")


def run(args):
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    player = args.player.resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if not player.is_file():
        raise RuntimeError("Player missing. Run scripts/setup_simulation.ps1 first.")
    log_path = output / "unity.log"
    log_path.write_text("", encoding="utf-8")
    # Do not interfere with an existing server or silently test the wrong process.
    with socket.socket() as probe:
        probe.bind((config["host"], config["port"]))
    startup = None
    if os.name == "nt":
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = 1 if args.show else 0
    command = [str(player), "--host", config["host"], "--port", str(config["port"]),
               "-screen-fullscreen", "0", "-screen-width", "960", "-screen-height", "540",
               "-logFile", str(output / "unity.log")]
    if not args.show:
        command.append("-batchmode")
    process = subprocess.Popen(command, startupinfo=startup)

    def timed_out():
        process.terminate()
        print("FAIL: simulator probe exceeded 150 seconds.", flush=True)
        os._exit(124)

    watchdog = threading.Timer(150, timed_out)
    watchdog.daemon = True
    watchdog.start()
    env = None
    try:
        # Reading the player's readiness log avoids opening a second dummy client.
        deadline = time.perf_counter() + 30
        while time.perf_counter() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Player exited during startup; inspect runs/simulation-smoke/unity.log.")
            if log_path.exists() and "Server Listening on:" in log_path.read_text(errors="replace"):
                break
            time.sleep(.1)
        else:
            raise RuntimeError("Simulator did not become ready within 30 seconds.")
        conf = {key: config[key] for key in ["host", "port", "cam_config", "car_config"]}
        conf.update(cam_resolution=tuple(config["cam_resolution"]), max_cte=100.,
                    log_level=logging.ERROR)
        env = gym.make(config["environment"], conf=conf, disable_env_checker=True)
        capture = Capture(env.unwrapped.viewer.handler)
        settled_reset(env, capture)

        print("Measuring actual received camera rate...", flush=True)
        start, stop = drive(env, 0, 0, config["frame_rate_seconds"])
        received = capture.since(start, stop)
        rate = {"received_frames": len(received), "duration_s": stop - start,
                "fps": len(received) / (stop - start)}
        print(json.dumps(rate), flush=True)

        cases, endpoints = [], {}
        for label, steering, throttle in [("straight", 0, .12), ("left", -.5, .12),
                                          ("right", .5, .12), ("slow", 0, .08),
                                          ("fast", 0, .2), ("straight_repeat", 0, .12)]:
            row, image = run_case(env, capture, label, steering, throttle,
                                  config["case_seconds"], output)
            cases.append(row)
            endpoints[label] = image

        # Extra preset trace for the visual corner/neighboring-road comparison only.
        settled_reset(env, capture)
        trace_start, _ = drive(env, 0, .2, 1.2)
        drive(env, -1., .12, 1.5)
        curve_frames = capture.since(trace_start)
        save_animation(curve_frames, output / "curve.gif")
        for index, fraction in enumerate([0, .4, .7, 1]):
            frame = curve_frames[min(int(fraction * (len(curve_frames) - 1)), len(curve_frames) - 1)]
            Image.fromarray(frame["image"]).save(output / f"curve_{index}.png")

        by_name = {row["case"]: row for row in cases}
        reset_error = max(math.dist(cases[0]["start_pos"], row["start_pos"]) for row in cases)
        repeat_difference = abs(by_name["straight"]["displacement_scene_units"] -
                                by_name["straight_repeat"]["displacement_scene_units"])
        checks = {
            "camera_shape": list(endpoints["straight"].shape) == config["cam_resolution"],
            "left_turn": by_name["left"]["yaw_change_deg"] < -2,
            "right_turn": by_name["right"]["yaw_change_deg"] > 2,
            "straight_heading": abs(by_name["straight"]["yaw_change_deg"]) < 3,
            "higher_throttle_more_progress": by_name["fast"]["displacement_scene_units"] >
                                             1.25 * by_name["slow"]["displacement_scene_units"],
            "motion_visible": all(row["image_change_mae_0_255"] > 1 and
                                  row["distinct_images"] > 2 for row in cases),
            "opposite_inputs_different_images": image_difference(endpoints["left"], endpoints["right"]) > 2,
            "reset_pose_repeatable": reset_error < .005,
            "straight_repeat_comparable": repeat_difference < .25 * by_name["straight"]["displacement_scene_units"],
        }
        log = log_path.read_text(errors="replace")
        result = {
            "player_release": config["player_release"], "environment": config["environment"],
            "python": platform.python_version(), "os": platform.platform(),
            "packages": {name: importlib.metadata.version(name) for name in
                         ["gym_donkeycar", "gymnasium", "numpy", "pillow", "UnityPy"]},
            "renderer": next((line.strip() for line in log.splitlines() if "Renderer:" in line), "unknown"),
            "camera": config["cam_config"], "frame_rate": rate, "cases": cases,
            "corner_trace": {"inputs": [[0, .2, 1.2], [-1., .12, 1.5]],
                             "end_pos": curve_frames[-1]["pos"],
                             "end_yaw": curve_frames[-1]["yaw"]},
            "reset_max_position_error_scene_units": reset_error,
            "straight_repeat_displacement_difference_scene_units": repeat_difference,
            "left_right_endpoint_image_mae": image_difference(endpoints["left"], endpoints["right"]),
            "checks": checks,
            "timing_note": "Response interval starts immediately before the first env.step sends the case input and ends after decoding the first telemetry image with >1 degree yaw change AND image MAE >1 from the stopped reset image. Includes acceleration and threshold accumulation; not pure actuation/camera latency.",
        }
        (output / "results.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        write_report(output, result)
        for name, passed in checks.items():
            print(f'{"PASS" if passed else "FAIL"}: {name}', flush=True)
        print(f'Report: {output.relative_to(ROOT) if output.is_relative_to(ROOT) else output.name}/report.html', flush=True)
        if not all(checks.values()):
            raise RuntimeError("Smoke test failed; inspect results.json and rendered images.")
    finally:
        if env is not None:
            env.close()
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=10)
        watchdog.cancel()
    print("Player closed; experiment completed.", flush=True)
    if args.show:
        open_report(output / "report.html")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--player", type=Path, default=DEFAULT_PLAYER)
    parser.add_argument("--output", type=Path, default=ROOT / "runs/simulation-smoke")
    parser.add_argument("--show", action="store_true", help="Show the player, then open the FPV replay report.")
    run(parser.parse_args())
