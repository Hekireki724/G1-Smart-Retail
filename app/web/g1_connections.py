"""Windows compatibility entry point for the single course web tunnel."""
import subprocess
import sys
from pathlib import Path

if __name__ == '__main__':
    launcher = Path(__file__).resolve().parents[1] / 'scripts/start_b_windows.ps1'
    raise SystemExit(subprocess.call(['powershell.exe', '-NoProfile', '-ExecutionPolicy',
                                     'Bypass', '-File', str(launcher), *sys.argv[1:]]))
