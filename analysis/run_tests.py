"""Run the preserved source tests in their original working directory."""
from pathlib import Path
import subprocess
import sys

if __name__=='__main__':
    root=Path(__file__).resolve().parents[1]
    result=subprocess.run([sys.executable,'-m','unittest','discover','-s','tests','-v'],cwd=root/'input')
    raise SystemExit(result.returncode)
