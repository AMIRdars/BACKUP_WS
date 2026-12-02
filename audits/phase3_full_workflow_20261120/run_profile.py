"""Read-only external /proc sampler for the complete, GUI-enabled public launch."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]


def processes():
    result = {}
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            text = path.read_text()
            fields = text[text.rindex(')') + 2:].split()
            pid = int(path.parent.name)
            result[pid] = (int(fields[1]), int(fields[11]) + int(fields[12]),
                           int(fields[21]) * os.sysconf('SC_PAGE_SIZE'),
                           int(fields[19]))
        except (OSError, ValueError, IndexError):
            continue
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('name')
    args = parser.parse_args()
    out = Path(__file__).resolve().parent / args.name
    out.mkdir(exist_ok=False)
    command = f'''source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \\
phase:=3 arm_only_trial:=dual_arm_xy enable_base_assist:=true \\
phase3_extended_travel:=true arm_xy_world_x_m:=1.0 arm_xy_world_y_m:=0.5 \\
leader_base_world_x_m:=0.8 leader_base_world_y_m:=0.5 arm_xy_speed_m_s:=0.002 \\
dual_arm_virtual_damping_ns_m:=0.5 phase3_y_damping_ns_m:=0.05 \\
follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \\
headless:=false gui_nvidia_offload:=true record_data:=true keep_gui_open:=false \\
ros_domain_id:=209 output_directory:={out / 'case'}'''
    (out / 'command.bash').write_text(command + '\n')
    # The launch and child controls inherit the original CPU affinity. Move only
    # this read-only sampler to spare cores after spawning the launch.
    with (out / 'launch.log').open('w') as log, (out / 'resources.csv').open('w', buffering=1) as file:
        child = subprocess.Popen(['bash', '-c', command], cwd=ROOT,
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        (out / 'pids.json').write_text(json.dumps({'launcher': child.pid, 'sampler': os.getpid()}))
        available = os.sched_getaffinity(0)
        if available.intersection(range(16, 24)):
            os.sched_setaffinity(0, available.intersection(range(16, 24)))
        writer = csv.DictWriter(file, fieldnames=['wall_s', 'phase', 'sim_s', 'motion_sim_s',
            'rtf', 'object_progress', 'pid', 'ppid', 'role', 'cpu_percent', 'rss_bytes'])
        writer.writeheader()
        previous = {}; start = time.monotonic(); previous_time = start
        roles = {}; stage = None; stages = []
        while True:
            now = time.monotonic(); table = processes(); owned = {child.pid}
            while True:
                added = {pid for pid, values in table.items() if values[0] in owned} - owned
                if not added: break
                owned.update(added)
            progress = {}
            try: progress = json.loads((out / 'case/trial/motion_progress.json').read_text())
            except (OSError, ValueError): pass
            current = progress.get('phase', 'launcher')
            if current != stage:
                stage = current
                stages.append({'phase': stage, 'wall_s': now-start, 'sim_s': progress.get('sim_time')})
                (out / 'stages.json').write_text(json.dumps(stages, indent=2))
            for pid in sorted(owned.intersection(table)):
                parent, ticks, rss, born = table[pid]
                if (pid, born) not in roles:
                    try: roles[pid, born] = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                    except OSError: roles[pid, born] = ''
                old = previous.get(pid)
                cpu = (ticks-old[1])/os.sysconf('SC_CLK_TCK')/(now-previous_time)*100 if old and old[3] == born else ''
                writer.writerow(dict(wall_s=now-start, phase=stage, sim_s=progress.get('sim_time'),
                    motion_sim_s=progress.get('motion_elapsed_sim_s'), rtf=progress.get('real_time_factor'),
                    object_progress=progress.get('measured_object_progress_fraction'), pid=pid, ppid=parent,
                    role=roles[pid, born], cpu_percent=cpu, rss_bytes=rss))
            previous = table; previous_time = now
            if child.poll() is not None: break
            time.sleep(2)
        (out / 'completion.json').write_text(json.dumps({'returncode': child.returncode,
            'wall_s': time.monotonic()-start, 'stages': stages}, indent=2))
    return child.returncode


if __name__ == '__main__':
    raise SystemExit(main())
