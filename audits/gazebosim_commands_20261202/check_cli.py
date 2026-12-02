"""Exercise documented read-only ROS CLI calls during the long lower trial."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import time

root=Path(__file__).resolve().parent
while True:
    summary=json.loads((root/'summary.json').read_text())
    case=next((c for c in summary['cases'] if c['name']=='lower_full_fast_gui'),None)
    if case and case['state']=='running' and case.get('elapsed_s',0)>120:
        break
    if summary.get('completed_at'):
        raise SystemExit('Long GUI trial was not available for ROS CLI verification')
    time.sleep(5)
blocks=re.findall(r'```bash\n(.*?)```',(root/'gazebosim_tested.md').read_text(),re.S)
commands=[shlex.split(line) for line in blocks[24].splitlines() if line.startswith('ros2 ')]
env=dict(os.environ,ROS_DOMAIN_ID='229',ROS_LOCALHOST_ONLY='1')

def execute(entry):
    index,command=entry
    try:
        result=subprocess.run(command,capture_output=True,text=True,timeout=15,env=env)
        data={'command':command,'returncode':result.returncode,'stdout':result.stdout,'stderr':result.stderr}
    except subprocess.TimeoutExpired as error:
        data={'command':command,'returncode':'timeout','stdout':str(error.stdout),'stderr':str(error.stderr)}
    (root/('cli_'+str(index)+'.json')).write_text(json.dumps(data,indent=2))
    print(shlex.join(command)+': '+str(data['returncode']),flush=True)
    return data

with ThreadPoolExecutor(max_workers=2) as pool:
    data=list(pool.map(execute,enumerate(commands)))
(root/'cli_checks.json').write_text(json.dumps(data,indent=2))
