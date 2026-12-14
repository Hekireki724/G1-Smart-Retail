#!/usr/bin/env python3
"""Build all deterministic S4 data products."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from codex_g1.map_builder import build  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--scene",
        type=Path,
        default=Path("@G1_SCENE@/supermarket_items_obstacles.sdf"),
    )
    parser.add_argument(
        "--inventory",
        type=Path,
        default=Path("@G1_SCENE@/inventory.csv"),
    )
    parser.add_argument("--output", type=Path, default=ROOT / "data")
    args = parser.parse_args()
    result = build(args.scene, args.inventory, args.output)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
