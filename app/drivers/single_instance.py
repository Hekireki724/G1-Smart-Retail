"""Project-local lock helper; this integration never writes locks to /tmp."""
import fcntl
import os
from pathlib import Path
import re

_LOCKS = []


def acquire(component):
    runtime_dir = Path(os.environ.get(
        "G1_RUNTIME_DIR",
        str(Path(__file__).resolve().parent.parent / "runtime"),
    ))
    lock_dir = runtime_dir / "locks"
    lock_dir.mkdir(parents=True, exist_ok=True)
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    partition = os.environ.get("GZ_PARTITION", "default")
    key = re.sub(r"[^A-Za-z0-9_-]", "_",
                 f"{os.getuid()}_{domain}_{partition}_{component}")
    path = lock_dir / f"{key}.lock"
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise SystemExit(f"another {component} process owns this ROS domain")
    _LOCKS.append(fd)
