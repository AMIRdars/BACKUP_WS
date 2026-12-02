"""Capture only this experiment's Gazebo window at measured progress milestones."""
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from amir_gazebo_window_video import window, capture
import cv2


def main():
    out = Path(__file__).resolve().parent / 'optimized_gui'
    case = out / 'case/trial'
    partition = json.loads((case / 'command.json').read_text())['env']['IGN_PARTITION']
    target = out / 'screenshots'; target.mkdir(exist_ok=True)
    available = os.sched_getaffinity(0)
    if available.intersection({20, 21}): os.sched_setaffinity(0, available.intersection({20, 21}))
    manifest = target/'manifest.json'
    records = json.loads(manifest.read_text()) if manifest.exists() else []
    seen = {record['label'] for record in records}
    while not (out / 'completion.json').exists():
        data = json.loads((case / 'motion_progress.json').read_text())
        fraction = data.get('measured_object_progress_fraction')
        label = data.get('display_state', 'PREPARATION')
        if fraction is not None:
            label = f'{min(100, int(fraction * 10) * 10):03d}_percent'
            if fraction >= .999: label = '100_percent'
        if data.get('display_state') in ('STOPPED', 'SAFE_STOP_GUI_PAUSED_REVIEW', 'FINISHED'):
            label = data['display_state']
        elif data.get('phase') == 'HOLD':
            label = 'HOLD_endpoint'
        if label not in seen:
            owned = window(partition)
            if owned:
                cv2.imwrite(str(target / (label + '.png')), capture(owned[0]))
                records.append({'label': label, 'window': owned[0], 'pid': owned[1], 'measurements': data})
                (target / 'manifest.json').write_text(json.dumps(records, indent=2))
                seen.add(label)
        time.sleep(2)


if __name__ == '__main__': main()
