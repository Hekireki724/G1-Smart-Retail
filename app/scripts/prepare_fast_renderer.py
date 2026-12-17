"""Prepare a private Gazebo 8 renderer for the Linux simulation instance."""
import argparse
import hashlib
import io
from pathlib import Path
import platform
import subprocess
import tarfile
import tempfile
import urllib.request
import zipfile

APP = Path(__file__).resolve().parents[1]
CACHE = APP / 'runtime/cache/render-8.3.0'
URL = 'https://conda.anaconda.org/conda-forge/linux-64/libgz-rendering8-8.3.0-hee9eb32_0.conda'
SHA256 = 'd80437c7bca67094c9775011396ea6315f3081bd04d1abf7a64fdfce0cc6bc4b'
PLUGINS = 'lib/gz-rendering-8/engine-plugins'
LIBRARIES = {
    'lib/libgz-rendering8.so.8': '4559a792d9c4e79bb753bff31600f536d34401564b3872328702df4492659280',
    PLUGINS + '/libgz-rendering8-ogre2.so': 'b0be8b473f5bf0a322af958f37b908eb98498969cb933bbcf6b727389da0600e',
}


def verify(folder):
    for name, digest in LIBRARIES.items():
        path = (folder / name).resolve(strict=True)
        if not path.is_relative_to(folder.resolve()) or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('Unexpected rendering library ' + name)
    if not (folder / 'share/gz/gz-rendering8/ogre2').is_dir():
        raise ValueError('Missing Ogre2 resources')


def install(data, target):
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise ValueError('Renderer package checksum mismatch')
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp, zipfile.ZipFile(io.BytesIO(data)) as z:
        stage = Path(tmp) / 'render'
        for name in z.namelist():
            if name.endswith('.tar.zst'):
                raw = subprocess.check_output(['zstd', '-dc'], input=z.read(name))
                with tarfile.open(fileobj=io.BytesIO(raw)) as archive:
                    archive.extractall(stage, filter='data')
        verify(stage)
        stage.rename(target)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--package', type=Path, help='Previously downloaded .conda archive')
    source.add_argument('--download', action='store_true')
    args = parser.parse_args()
    if (APP.parent / 'tools/team/snapshot.json').exists():
        parser.error('Run from a configured instance')
    if platform.system() != 'Linux' or platform.machine() != 'x86_64':
        parser.error('This optional package requires Linux x86_64')
    if not CACHE.exists():
        if args.package:
            data = args.package.read_bytes()
        elif args.download:
            with urllib.request.urlopen(URL, timeout=60) as response:
                data = response.read(8 * 1024 * 1024)
        else:
            parser.error('Prepare the cache with --download or --package first')
        install(data, CACHE)
    verify(CACHE)
    print('Verified', CACHE)
