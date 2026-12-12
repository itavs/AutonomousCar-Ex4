"""Bounded player lifetime and fresh camera delivery for the autonomous demo."""

from contextlib import contextmanager
import json
import logging
import os
import socket
import subprocess
import threading
import time
from unittest.mock import patch

import gymnasium as gym
import gym_donkeycar
from gym_donkeycar.envs.donkey_sim import DonkeyUnitySimContoller

from .prepare import CONFIG, variant_player
from .tracks import DEFAULT_TRACK, track_configuration


class CameraFeed:
    def __init__(self, handler):
        self.condition = threading.Condition()
        self.sequence = 0
        self.latest = None
        self.disconnected = False
        original = handler.fns["telemetry"]

        def receive(message):
            original(message)
            with self.condition:
                self.sequence += 1
                self.latest = {
                    "sequence": self.sequence, "received": time.perf_counter(),
                    "image": handler.image_array.copy(),
                    "evaluation": {"pos": [handler.x, handler.y, handler.z],
                                   "yaw": handler.yaw, "cte": handler.cte,
                                   "native_laps": handler.lap_count,
                                   "hit": getattr(handler, 'hit', None)},
                    "terminated": bool(handler.over),
                }
                self.condition.notify_all()
        handler.fns["telemetry"] = receive

        def disconnected(message):
            # The pinned wrapper's default callback joins its own receiver
            # thread. Defer cleanup to our main thread instead.
            with self.condition:
                self.disconnected = True
                self.condition.notify_all()
        handler.fns['aborted'] = disconnected

    def next(self, previous, timeout=1.):
        with self.condition:
            if not self.condition.wait_for(lambda: self.sequence > previous or self.disconnected, timeout):
                return None
            if self.disconnected:
                return None
            return self.latest


@contextmanager
def player_session(player, output, show=False, track=DEFAULT_TRACK):
    config = track_configuration(json.loads(CONFIG.read_text()), track)
    if not player.is_file():
        raise RuntimeError("Run scripts/setup_simulation.ps1 first.")
    with socket.socket() as check:
        check.bind((config["host"], config["port"]))
    if 'project_layout' in config:
        player = variant_player(player, track)
    log = output / "unity.log"
    log.write_text("")
    startup = None
    if os.name == "nt":
        startup = subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = 1 if show else 0
    command = [str(player.resolve()), "--host", config["host"], "--port", str(config["port"]),
               "-screen-fullscreen", "0", "-screen-width", "960", "-screen-height", "540",
               "-logFile", str(log.resolve())]
    if not show:
        command.append("-batchmode")
    process = subprocess.Popen(command, startupinfo=startup)
    env = None
    try:
        deadline = time.perf_counter() + 30
        while time.perf_counter() < deadline:
            if process.poll() is not None:
                raise RuntimeError("Player exited during startup; inspect unity.log.")
            if "Server Listening on:" in log.read_text(errors="replace"):
                break
            time.sleep(.1)
        else:
            raise RuntimeError("Player readiness timeout.")
        conf = {key: config[key] for key in ["host", "port", "cam_config", "car_config"]}
        conf.update(cam_resolution=tuple(config["cam_resolution"]), max_cte=100.,
                    log_level=logging.ERROR)
        def wait_loaded(viewer):
            deadline = time.perf_counter() + 30
            while not viewer.handler.loaded:
                if process.poll() is not None or time.perf_counter() >= deadline:
                    viewer.quit()
                    raise RuntimeError('Car initialization timeout; inspect unity.log.')
                time.sleep(.1)

        # The pinned wrapper's original wait has no deadline.
        with patch.object(DonkeyUnitySimContoller, 'wait_until_loaded', wait_loaded):
            env = gym.make(config["environment"], conf=conf, disable_env_checker=True)
        feed = CameraFeed(env.unwrapped.viewer.handler)
        handler = env.unwrapped.viewer.handler
        # Same brake/reset sequence as Gymnasium reset, without its unbounded
        # observe() call. Fresh camera delivery below has an explicit timeout.
        handler.send_control(0., 0., 1.)
        time.sleep(.1)
        handler.reset()
        handler.send_control(0., 0., 1.)
        sequence = feed.sequence
        # Keep the reset brake while fresh stopped images arrive.
        packet = feed.next(sequence)
        deadline = time.perf_counter() + .35
        while packet and time.perf_counter() < deadline:
            packet = feed.next(packet["sequence"])
        if packet is None:
            raise RuntimeError("No fresh camera after reset.")
        yield env, feed, packet
    finally:
        try:
            if env is not None:
                try:
                    env.unwrapped.viewer.handler.blocking_send(
                        {"msg_type": "control", "steering": "0", "throttle": "0", "brake": "1"})
                    time.sleep(.15)
                except OSError:
                    logging.warning('Player connection closed; cleanup brake could not be delivered.')
                finally:
                    env.close()
        finally:
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=10)
