"""Install only pinned vision and controller sources. No vehicle connection."""
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]/'.local'/'anchor'
PIN = 'b768ecc3cab95fab3d219dfde86426827418dee9'
BASE = f'https://raw.githubusercontent.com/Maycaspi110/mobilcar/{PIN}/'


def verify(install=False):
    entries = Path(__file__).with_name('anchor.lock').read_text(encoding='ascii').splitlines()
    for line in entries:
        digest, name = line.split()
        path = ROOT/name
        if not path.resolve().is_relative_to(ROOT.resolve()):
            raise ValueError('Invalid dependency path')
        if not path.is_file():
            if not install:
                raise RuntimeError('Missing files. Run python -m vehicle_control.install_anchor')
            with urlopen(BASE+name, timeout=20) as response:
                data = response.read()
            if sha256(data).hexdigest() != digest:
                raise RuntimeError(f'Download verification failed for {name}')
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open('xb') as output:
                output.write(data)
        if sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f'Unexpected local source for {name}')


if __name__ == '__main__':
    verify(install=True)
    print('Anchor source verified', PIN)
