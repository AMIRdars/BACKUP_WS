"""Read-only desktop/window evidence; no simulation or robot commands."""
import json
from pathlib import Path
import re
import subprocess
import time
from PIL import ImageGrab

root = Path(__file__).resolve().parent
while True:
    try:
        summary = json.loads((root/'summary.json').read_text())
    except (OSError, ValueError):
        time.sleep(2)
        continue
    if summary.get('completed_at'):
        break
    for case in summary['cases']:
        if case['state'] != 'running':
            continue
        directory = root/case['name']
        if (directory/'gui_actual_windows.txt').exists():
            continue
        tree = subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=10).stdout
        if re.search(r'\("ign-gazebo-gui" "Gazebo GUI"\)', tree):
            (directory/'gui_actual_windows.txt').write_text(tree)
            ImageGrab.grab().save(directory/'gui_actual.png')
            print(case['name']+' GUI class verified',flush=True)
    time.sleep(3)
