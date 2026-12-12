"""Patch only the verified downloaded player's local track asset, with a backup."""

import argparse
import hashlib
import json
from pathlib import Path
import os
import shutil
from tempfile import TemporaryDirectory

import UnityPy

from .track import make_texture

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PLAYER = ROOT / ".local/donkey/DonkeySimWin/donkey_sim.exe"
CONFIG = Path(__file__).with_name("config.json")


def prepare(player, track='waveshare'):
    player = Path(player).resolve()
    asset = player.parent / "donkey_sim_Data/sharedassets6.assets"
    backup = asset.with_suffix(".assets.original")
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    original = backup.read_bytes() if backup.exists() else asset.read_bytes()
    if hashlib.sha256(original).hexdigest() != config["original_track_asset_sha256"]:
        raise RuntimeError("Unexpected asset version; refusing to modify it. Re-run setup.")
    if not backup.exists():
        backup.write_bytes(original)
    env = UnityPy.load(original)
    matches = []
    for obj in env.objects:
        if obj.type.name == "Texture2D":
            data = obj.parse_as_object()
            if data.m_Name == "waveshare_track":
                matches.append(data)
    if len(matches) != 1:
        raise RuntimeError("Expected exactly one waveshare_track texture; no patch written.")
    texture = matches[0]
    texture.image = make_texture(track)
    texture.save()
    temporary = asset.with_suffix(".assets.pending")
    temporary.write_bytes(env.file.save())
    temporary.replace(asset)
    print("Prepared the synthetic mat in the local player; original backup retained.")


def variant_player(player, track):
    """Build a local player directory with a private generated track asset."""
    player = player.resolve()
    original = player.parent/'donkey_sim_Data/sharedassets6.assets.original'
    if not original.exists():
        original = original.with_suffix('')
    expected = json.loads(CONFIG.read_text())['original_track_asset_sha256']
    if hashlib.sha256(original.read_bytes()).hexdigest() != expected:
        raise RuntimeError('Prepare the verified DonkeySim player before using another project track.')
    digest = hashlib.sha256(make_texture(track).tobytes() + player.read_bytes()).hexdigest()[:16]
    cache = ROOT/'.local/donkey-layouts'
    cached = cache/f'{track}-{digest}'
    if (cached/player.name).is_file():
        return cached/player.name
    cache.mkdir(parents=True, exist_ok=True)

    def link_or_copy(source, target):
        try:
            os.link(source, target)
        except OSError:
            shutil.copy2(source, target)

    with TemporaryDirectory(prefix='build-', dir=cache) as temporary:
        staging = Path(temporary)/'player'
        shutil.copytree(player.parent, staging, copy_function=link_or_copy,
                        ignore=shutil.ignore_patterns('sharedassets6.assets', 'sharedassets6.assets.original',
                                                      'sharedassets6.assets.pending'))
        shutil.copy2(original, staging/'donkey_sim_Data/sharedassets6.assets')
        prepare(staging/player.name, track)
        try:
            staging.rename(cached)
        except OSError:
            if not (cached/player.name).is_file():
                raise
    return cached/player.name


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--player", type=Path, default=DEFAULT_PLAYER)
    prepare(parser.parse_args().player)
