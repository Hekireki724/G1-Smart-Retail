"""Local endpoints for the course simulator and its single browser tunnel."""
import json
import os
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
CONFIG = json.loads((APP / 'config/b_runtime.json').read_text(encoding='utf-8'))
API_BASE = f"http://127.0.0.1:{CONFIG['api_port']}"
OBSERVER_BASE = f"http://127.0.0.1:{CONFIG['observer_port']}"
WEB_PORT = CONFIG['local_web_port']
WEB_BASE = f'http://127.0.0.1:{WEB_PORT}'
STATE_ROOT = Path(os.environ.get('G1_COURSE_WEB_RUNTIME', APP / 'runtime/web'))
