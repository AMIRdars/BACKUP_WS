"""Read-only process/window lifecycle evidence; no GUI control."""
from pathlib import Path
import json,time,subprocess
import psutil
D=Path(__file__).resolve().parent;previous={}
with (D/'gui_lifecycle.jsonl').open('w',buffering=1) as f:
 while True:
  try:summary=json.loads((D/'summary.json').read_text())
  except (OSError,ValueError):time.sleep(1);continue
  case=summary['cases'][-1]['name']
  active={}
  for p in psutil.process_iter(['pid','ppid','name','cmdline','status']):
   try:
    info=p.info;cmd=' '.join(info['cmdline'] or [])
    if not ('ign gazebo -g ' in cmd or info['name']=='ign-gazebo-gui'):continue
    if 'watch_gui.py' in cmd:continue
    active[info['pid']]=info
   except (psutil.Error,OSError):continue
  for pid,info in active.items():
   if pid not in previous:f.write(json.dumps({'event':'gui_process_seen','case':case,'wall_time':time.time(),**info})+'\n')
  for pid,info in previous.items():
   if pid not in active:f.write(json.dumps({'event':'gui_process_disappeared','case':case,'wall_time':time.time(),**info})+'\n')
  previous=active
  directory=D/case
  if not (directory/'gui_actual_windows.txt').exists():
   w=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True).stdout
   if '("ign-gazebo-gui" "Gazebo GUI")' in w:
    (directory/'gui_actual_windows.txt').write_text(w)
  if summary.get('completed_at'):break
  time.sleep(2)
