"""Run the documented launch commands serially; never publish motion commands."""
from pathlib import Path
import csv
import hashlib
import html
import os
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DOCUMENT = ROOT / 'gazebosim.md'
BLOCKS = re.findall(r'```bash\n(.*?)```', DOCUMENT.read_text(), re.S)
CASES = [('xy_phase3_medium',12,'xy3',93), ('upper250_gui',6,'z',229), ('xy_phase3_extended',13,'xy3',93)]


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


def save(path, data):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2))
    temp.replace(path)


def run_command(command, logfile, timeout=180):
    with logfile.open('w') as stream:
        try:
            p = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                               timeout=timeout)
            return p.returncode
        except subprocess.TimeoutExpired:
            return 'timeout'


def windows():
    p = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True, timeout=10)
    return p.stdout


def snapshot(path):
    from PIL import ImageGrab
    ImageGrab.grab().save(path)


def scene_checks(status, robots):
    if not status:
        return {}
    row = status['latest']
    result = {
        'payload_height_matches': abs((row.get('payload_z_m') or 0) - .650) < .001,
        'payload_bottom_matches': abs((row.get('payload_lowest_z_m') or 0) - .635) < .001,
        'supported_by_start_table': row.get('start_support_payload_contact') is True,
        'pose_fresh': row.get('payload_pose_age_s') is not None and row['payload_pose_age_s'] < .5,
        'automatic_transport_disabled': status.get('automatic_transport') is False,
    }
    if robots:
        result.update({
            'all_controllers_active': row.get('all_robot_controllers_active') is True,
            'leader_joints': row.get('leader_joints_present') is True,
            'follower_joints': row.get('follower_joints_present') is True,
            'leader_ft': row.get('leader_ft_present') is True,
            'follower_ft': row.get('follower_ft_present') is True,
        })
        for robot in ('leader', 'follower'):
            for suffix in ('rover_twist', 'arm_controller/joint_trajectory',
                           'mecanum_drive_controller/reference_unstamped'):
                key = '/' + robot + '/' + suffix
                result['no_duplicate_writer_' + key] = len(status['command_and_sensor_publishers'].get(key, [])) <= 1
    return result


def render(summary):
    rows = []
    for item in summary['cases']:
        name = item['name']
        links = f'<a href="{name}/launch.log">launch log</a>'
        if item.get('report_html'):
            links += f' / <a href="{name}/case/trial/{item["report_html"]}">measured HTML</a>'
        rows.append('<tr>' + ''.join('<td>' + str(v) + '</td>' for v in (
            name, html.escape(str(item.get('state'))),
            round(item.get('elapsed_s', 0), 1), html.escape(str(item.get('error', ''))), links)) + '</tr>')
    page = '''<!doctype html><html lang="ja"><meta charset="utf-8"><title>gazebosim.md 実行確認</title>
<style>body{font:16px/1.6 sans-serif;max-width:1300px;margin:25px auto}td,th{border:1px solid #bbb;padding:8px}table{border-collapse:collapse}pre{white-space:pre-wrap}</style>
<h1>gazebosim.md コマンドの実行確認</h1><p>実際の搬送・GUI・停止・ログ解析の結果。実行中はページを再読み込みしてください。</p>
<p>試験ではログを保全するためoutput_directoryだけ追加。速度・距離・安全条件は記載コマンドのままです。検証ワールドは静止配置確認後にCtrl+C相当で終了します。</p>
<table><tr><th>Case</th><th>Result</th><th>Wall seconds</th><th>Error</th><th>Evidence</th></tr>'''
    page += ''.join(rows) + '</table><p><a href="summary.json">Full JSON</a> / <a href="build.log">Build log</a></p></html>'
    (HERE / 'index.html').write_text(page)


def main():
    summary = {'document_sha256': hashlib.sha256(DOCUMENT.read_bytes()).hexdigest(),
               'started_at': time.strftime('%Y-%m-%d %H:%M:%S %z'), 'cases': []}
    if (HERE / 'summary.json').exists():
        summary = read_json(HERE / 'summary.json')
    for name, block, kind, domain in CASES:
        previous = next((v for v in summary['cases'] if v['name'] == name), None)
        if previous and previous.get('state') not in ('running', 'pending'):
            continue
        directory = HERE / name
        directory.mkdir(exist_ok=True)
        command = next(v for v in BLOCKS[block].replace('\\\n', ' ').splitlines()
                       if v.startswith('ros2 launch '))
        argv = shlex.split(command) + ['output_directory:=' + str(directory / 'case')]
        item = {'name': name, 'block': block, 'kind': kind, 'domain': domain,
                'documented_command': command, 'executed_argv': argv, 'state': 'running'}
        if previous:
            summary['cases'].remove(previous)
        summary['cases'].append(item)
        save(directory / 'command.json', item)
        save(HERE / 'summary.json', summary)
        render(summary)
        print('START ' + name, flush=True)
        start = time.monotonic()
        gui = 'headless:=true' not in argv
        window_seen = False
        healthy_since = None
        stopped_world = False
        expired = False
        last_snapshot = False
        with (directory / 'launch.log').open('w') as stream:
            process = subprocess.Popen(argv, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            item['launch_pid'] = process.pid
            observer_log=(directory/'ft_observer.log').open('w')
            observer_env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1')
            observer=subprocess.Popen(['/usr/bin/python3',str(HERE/'observe_fingers.py'),'--output',str(directory/'finger_source.csv')],cwd=ROOT,env=observer_env,stdout=observer_log,stderr=subprocess.STDOUT,start_new_session=True)
            item['observer_pid']=observer.pid
            while process.poll() is None:
                elapsed = time.monotonic() - start
                item['elapsed_s'] = elapsed
                if gui and not window_seen:
                    tree = windows()
                    if '("ign-gazebo-gui" "Gazebo GUI")' in tree:
                        window_seen = True
                        (directory / 'gui_windows.txt').write_text(tree)
                        snapshot(directory / 'gui_start.png')
                if kind in ('world', 'scene'):
                    status = read_json(directory / 'case/scene_status.json')
                    checks = scene_checks(status, kind == 'world')
                    item['scene_checks'] = checks
                    good = bool(checks) and all(checks.values()) and (window_seen or not gui)
                    healthy_since = (healthy_since or time.monotonic()) if good else None
                    if healthy_since and time.monotonic() - healthy_since > 8:
                        save(directory / 'measured_scene.json', status)
                        snapshot(directory / 'gui_ready.png')
                        process.send_signal(signal.SIGINT)
                        stopped_world = True
                        break
                    if elapsed > 150:
                        process.send_signal(signal.SIGINT)
                        expired = True
                        break
                else:
                    held = read_json(directory / 'case/trial/held_result.json')
                    if held and not last_snapshot and gui:
                        snapshot(directory / 'gui_stopped.png')
                        last_snapshot = True
                    if elapsed > (9000 if name == 'xy_phase3_extended' else 5400):
                        process.send_signal(signal.SIGINT)
                        expired = True
                        break
                save(HERE / 'summary.json', summary)
                render(summary)
                time.sleep(3)
            try:
                process.wait(timeout=180)
            except subprocess.TimeoutExpired:
                # The launch owns cleanup. Escalate only this launch process.
                process.terminate()
                process.wait(timeout=60)
        observer.send_signal(signal.SIGINT)
        try:observer.wait(timeout=15)
        except subprocess.TimeoutExpired:
            observer.terminate();observer.wait(timeout=10)
        observer_log.close()
        item['observer_returncode']=observer.returncode
        item.update(returncode=process.returncode, elapsed_s=time.monotonic()-start,
                    gui_window_seen=window_seen, timed_out=expired)
        if kind in ('world', 'scene'):
            cleanup = read_json(directory / 'case/gazebo_cleanup.json')
            item['cleanup'] = cleanup
            item['state'] = 'passed' if stopped_world and not expired and all(item['scene_checks'].values()) and cleanup and not cleanup.get('remaining_owned_pids', cleanup.get('remaining_pids', [])) else 'failed'
        else:
            result = read_json(directory / 'case/trial/result.json')
            item['runtime_result'] = {key: result.get(key) for key in (
                'passed', 'error', 'safe_stop_verified', 'grasp_held_after_stop',
                'gripper_hold_verified', 'remaining_owned_pids')} if result else None
            item['state'] = 'passed' if result and process.returncode == 0 and result.get('passed') and result.get('safe_stop_verified') and result.get('grasp_held_after_stop') and not result.get('remaining_owned_pids') and (window_seen or not gui) else 'failed'
            if result:
                item['error'] = result.get('error', '')
            report = {'z': ('amir_z_report.py', 'z_index.html', 'z_plot_summary.json', 'overall_passed'),
                      'xy1': ('amir_xy_report.py', 'xy_index.html', 'xy_evidence.json', 'passed'),
                      'xy2': ('amir_phase2_xy_report.py', 'phase2_index.html', 'phase2_evidence.json', 'passed'),
                      'xy3': ('amir_phase3_xy_report.py', 'phase3_index.html', 'phase3_evidence.json', 'passed')}.get(kind)
            if result and report:
                filename, page, evidence, key = report
                rc = run_command(['/usr/bin/python3', str(ROOT/'tools'/filename), '--case', str(directory/'case/trial')], directory/'report.log', timeout=900)
                data = read_json(directory/'case/trial'/evidence)
                item['report_returncode'] = rc
                item['independent_analysis_passed'] = data.get(key) if data else None
                if (directory/'case/trial'/page).exists():
                    item['report_html'] = page
                if item['state'] == 'passed' and (rc != 0 or item['independent_analysis_passed'] is not True):
                    item['state'] = 'analysis_failed'
        save(directory/'verification.json', item)
        save(HERE/'summary.json', summary)
        render(summary)
        print('DONE ' + name + ' ' + item['state'] + ' ' + str(item.get('error', '')), flush=True)
    summary['completed_at'] = time.strftime('%Y-%m-%d %H:%M:%S %z')
    save(HERE/'summary.json', summary)
    render(summary)


if __name__ == '__main__':
    main()
