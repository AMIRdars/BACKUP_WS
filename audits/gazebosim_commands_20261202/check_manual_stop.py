"""After nominal trials, verify the documented shared stop in a separate run."""
from pathlib import Path
import json
import os
import re
import shlex
import signal
import subprocess
import time

OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1]
while not json.loads((OUT/'summary.json').read_text()).get('completed_at'):
    time.sleep(5)
directory=OUT/'manual_stop';directory.mkdir(exist_ok=True)
block=re.findall(r'```bash\n(.*?)```',(OUT/'gazebosim_tested.md').read_text(),re.S)[3]
line=next(v for v in block.replace('\\\n',' ').splitlines() if v.startswith('ros2 launch '))
argv=shlex.split(line)+['output_directory:='+str(directory/'case')]
(directory/'command.json').write_text(json.dumps(argv,indent=2))
called=False;service=None;start=time.monotonic();env=dict(os.environ,ROS_DOMAIN_ID='229',ROS_LOCALHOST_ONLY='1')
with (directory/'launch.log').open('w') as log:
    process=subprocess.Popen(argv,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    while process.poll() is None:
        text=(directory/'launch.log').read_text()
        if not called and 'Z_PROGRESS ' in text and '"phase": "leader_translation"' in text:
            listing=subprocess.run(['ros2','service','list','-t'],env=env,capture_output=True,text=True,timeout=15)
            (directory/'services.txt').write_text(listing.stdout+listing.stderr)
            if '/transport/safety/stop' in listing.stdout:
                command=['ros2','service','call','/transport/safety/stop','std_srvs/srv/Trigger','{}']
                response=subprocess.run(command,env=env,capture_output=True,text=True,timeout=15)
                service={'command':command,'returncode':response.returncode,'stdout':response.stdout,'stderr':response.stderr}
                (directory/'service_response.json').write_text(json.dumps(service,indent=2))
            called=True
        if time.monotonic()-start>600:
            process.send_signal(signal.SIGINT)
            break
        time.sleep(1)
    process.wait(timeout=180)
result_path=directory/'case/trial/result.json'
result=json.loads(result_path.read_text()) if result_path.exists() else {}
checks={
    'stop_service_called':called and service is not None,
    'service_success':service is not None and service['returncode']==0 and 'success=True' in service['stdout'],
    'nominal_completion_not_claimed':result.get('passed') is False,
    'safe_stop_verified':result.get('safe_stop_verified') is True,
    'grasp_held_after_stop':result.get('grasp_held_after_stop') is True,
    'gripper_hold_verified':result.get('gripper_hold_verified') is True,
    'owned_process_cleanup':result.get('remaining_owned_pids')==[],
}
(directory/'verification.json').write_text(json.dumps({'passed':all(checks.values()),'checks':checks,
    'error':result.get('error'),'returncode':process.returncode,'elapsed_s':time.monotonic()-start},indent=2))
print(json.dumps(checks),flush=True)
