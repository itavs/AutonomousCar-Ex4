"""Patch only the verified downloaded player's local track asset, with a backup."""

import argparse
import hashlib
import json
from pathlib import Path

import UnityPy

from .track import make_texture

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PLAYER = ROOT / ".local/donkey/DonkeySimWin/donkey_sim.exe"
CONFIG = Path(__file__).with_name("config.json")


def prepare(player):
    player = Path(player).resolve()
    asset = player.parent / "donkey_sim_Data/sharedassets6.assets"
    backup = asset.with_suffix(".assets.original")
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    original = backup.read_bytes() if backup.exists() else asset.read_bytes()
    if hashlib.sha256(original).hexdigest() != config["original_track_asset_sha256"]:
        raise RuntimeError("Unexpected asset version; refusing to modify it. Re-run setup.")
    if not backup.exists():
        backup.write_bytes(original)
    env = UnityPy.load(str(backup))
    matches = []
    for obj in env.objects:
        if obj.type.name == "Texture2D":
            data = obj.parse_as_object()
            if data.m_Name == "waveshare_track":
                matches.append(data)
    if len(matches) != 1:
        raise RuntimeError("Expected exactly one waveshare_track texture; no patch written.")
    texture = matches[0]
    texture.image = make_texture()
    texture.save()
    temporary = asset.with_suffix(".assets.pending")
    temporary.write_bytes(env.file.save())
    temporary.replace(asset)
    print("Prepared the synthetic mat in the local player; original backup retained.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--player", type=Path, default=DEFAULT_PLAYER)
    prepare(parser.parse_args().player)
