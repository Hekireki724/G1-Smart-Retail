#!/usr/bin/env python3
"""Prepare B-owned generated files; shared scene inputs are read only."""
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

def main():
    config = json.loads((ROOT / 'config/b_runtime.json').read_text())
    scene = Path(config['scene_dir'])
    worlds = ROOT / 'runtime/worlds'
    if not (worlds / 'g1_supermarket.sdf').is_file():
        from codex_g1.map_builder import build
        build(scene / 'supermarket_items_obstacles.sdf',
              scene / 'inventory.csv', ROOT / 'data')
    materials = worlds / 'materials'
    if not materials.exists():
        shutil.copytree(scene / 'materials', materials)
    fast = worlds / 'g1_supermarket_fast.sdf'
    if not fast.exists():
        # Fast profile is not enabled by the default B development launcher.
        print('Only normal world profile is prepared.')
    manifest_path = ROOT / 'data/manifest.json'
    manifest = json.loads(manifest_path.read_text())
    manifest['runtime_world'] = str(worlds / 'g1_supermarket.sdf')
    manifest['runtime_g1_model'] = str(ROOT / 'runtime/models/g1_navigation_planar.sdf')
    manifest['sensor_profiles'] = {
        key: str(ROOT / 'runtime/models' / Path(value).name)
        for key, value in manifest['sensor_profiles'].items()
    }
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    print('B runtime prepared:', ROOT / 'runtime')

if __name__ == '__main__':
    main()
