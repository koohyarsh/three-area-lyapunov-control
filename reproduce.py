"""Run from any directory; fail immediately if a simulation or stability check fails."""
import subprocess, sys
from pathlib import Path
root=Path(__file__).resolve().parent
for script in ['sim/simulate.py','proof/check_stability.py','sim/initial_offset.py','charts/response_figures.py']:
    subprocess.run([sys.executable,str(root/script)],check=True)
