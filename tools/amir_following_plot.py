#!/usr/bin/env python3
"""Offline world-displacement comparison in an existing posture HTML.

Never connects to ROS or writes original trial results. Uses observer rows,
without reconstructing absent GT source timestamps or interpolating samples.
"""
import argparse
import csv
import hashlib
import html
import json
from pathlib import Path
import re

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

PHASES = {'leader_translation', 'pull_hold', 'leader_push', 'HOLD'}
PREFIX = {'leader': 'leader_tcp_world_evaluation',
          'follower': 'follower_tcp_world_evaluation', 'object': 'payload_model_gt_position'}
COLORS = {'leader': '#2563eb', 'follower': '#d97706', 'object': '#0f766e'}
BEGIN = '<!-- WORLD_FOLLOWING_BEGIN -->'
END = '<!-- WORLD_FOLLOWING_END -->'
JS_BEGIN = '<!-- WORLD_FOLLOWING_SCRIPT_BEGIN -->'
JS_END = '<!-- WORLD_FOLLOWING_SCRIPT_END -->'
GRIP_CHANNELS = [(robot, side) for robot in ('leader', 'follower') for side in ('left', 'right')]
GRIP_COLORS = ['#2563eb', '#d97706', '#0f766e', '#dc2626']
# Existing NativeGraspMonitor.holding() simulation band; never a new limit.
GRIP_BAND_N = [8., 26.]


def compare(rows, end_time=None):
    """Compare all three displacement vectors at the same observer rows."""
    selected = [r for r in rows if r.get('admittance_enabled') in (True, 'True') and r.get('phase') in PHASES
                and not r.get('stop_reason') and not r.get('follower_reason')
                and (end_time is None or float(r['sim_time']) <= end_time)]
    keys = [p + '_' + str(i) for p in PREFIX.values() for i in range(3)]
    invalid = [i for i, r in enumerate(selected)
               if any(r.get(k) in (None, '') or not np.isfinite(float(r[k])) for k in keys)]
    if invalid:
        raise ValueError(f'missing/nonfinite world coordinates in {len(invalid)} active rows')
    if len(selected) < 2 or selected[0]['phase'] != 'leader_translation':
        raise ValueError('at least two active samples beginning with the pull leg required')
    t = np.array([float(r['sim_time']) for r in selected])
    if not np.all(np.isfinite(t)) or np.any(np.diff(t) < 0):
        raise ValueError('finite monotonic observer time required')
    positions = {name: np.array([[float(r[prefix + '_' + str(i)]) for i in range(3)]
                                for r in selected]) for name, prefix in PREFIX.items()}
    delta = {name: p - p[0] for name, p in positions.items()}
    error_vector = delta['follower'] - delta['leader']
    error = np.linalg.norm(error_vector, axis=1)
    return selected, t, positions, delta, error_vector, error


def grip_samples(rows):
    """Saved monitor |finger sensor Fx|; preserve missing values separately from zero."""
    forces, contacts = [], []
    for row in rows:
        force_row, contact_row = [], []
        for robot, side in GRIP_CHANNELS:
            raw = row.get(robot+'_native_'+side+'_force_N')
            try:
                value = float(raw)
                value = value if np.isfinite(value) and value >= 0 else None
            except (TypeError, ValueError):
                value = None
            state = row.get(robot+'_native_'+side+'_contact')
            state = True if state is True or state == 'True' else False if state is False or state == 'False' else None
            force_row.append(value); contact_row.append(state)
        forces.append(force_row); contacts.append(contact_row)
    return forces, contacts


def export_grip(out, rows, t, spans, source_digest):
    forces, contacts = grip_samples(rows)
    channel_summary = {}
    for j, (robot, side) in enumerate(GRIP_CHANNELS):
        valid = [f[j] for f in forces if f[j] is not None]
        channel_summary[robot+'_'+side] = {
            'range_N': [min(valid), max(valid)] if valid else None,
            'missing_force_rows': sum(f[j] is None for f in forces),
            'contact_false_rows': sum(c[j] is False for c in contacts),
            'contact_unknown_rows': sum(c[j] is None for c in contacts),
            'outside_inherited_band_rows': sum(v < GRIP_BAND_N[0] or v > GRIP_BAND_N[1] for v in valid)}
    summary = {'source_csv_sha256': source_digest, 'samples': len(rows),
        't0_sim_s': float(t[0]), 'end_sim_s': float(t[-1]),
        'definition': 'NativeGraspMonitor own_forces_N = abs(local finger force sensor Fx), separately for left/right; N',
        'time_basis': 'latest monitor values in each observer sim-time CSV row; no interpolation',
        'finger_force_source_timestamps': 'not saved in this timeseries CSV; do not infer freshness from joint or observer timestamps',
        'contact_source_timestamps': 'Bool API has no source timestamp',
        'inherited_simulation_monitor_band_N': GRIP_BAND_N,
        'band_source': 'amir_compliance_control/native_grasp.py NativeGraspMonitor.holding; not a hardware force rating',
        'missing_values': 'JSON null / empty CSV field; never replaced with zero', 'channels': channel_summary}
    with (out/'gripper_forces.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['observer_sim_s','time_from_motion_start_s','phase']+
                        [r+'_'+side+'_force_N' for r,side in GRIP_CHANNELS]+
                        [r+'_'+side+'_contact' for r,side in GRIP_CHANNELS])
        for i, row in enumerate(rows):
            writer.writerow([t[i],t[i]-t[0],row['phase'],*forces[i],*contacts[i]])
    fig, axes = plt.subplots(2,1,figsize=(12,7),sharex=True,constrained_layout=True)
    for robot_index, robot in enumerate(('leader','follower')):
        ax=axes[robot_index]
        for side_index, side in enumerate(('left','right')):
            j=2*robot_index+side_index
            values=[np.nan if v[j] is None else v[j] for v in forces]
            ax.step(t-t[0],values,where='post',label=robot+' '+side+' finger |Fx|',
                    color=GRIP_COLORS[j],linestyle='--' if side_index else '-')
        ax.axhspan(*GRIP_BAND_N,color='#16a34a',alpha=.06,label='inherited simulation monitor band 8..26 N')
        for bound in GRIP_BAND_N:ax.axhline(bound,color='#15803d',linestyle=':',linewidth=.8)
        for span in spans:
            ax.axvspan(span['start_s'],span['end_s'],color='#d97706' if span['phase']=='leader_push' else '#2563eb',alpha=.035)
        ax.set_ylabel('Finger normal-force magnitude [N]');ax.set_ylim(bottom=0)
        ax.grid(alpha=.2);ax.legend(fontsize=8,loc='lower left')
    axes[-1].set_xlabel(f'Observer simulation time from motion start t0={t[0]:.3f} s [s]')
    fig.suptitle('Recorded local finger forces; latest monitor value at each observer row\n'
                 'Sensor-specific source timestamps absent from original CSV; no resampling/interpolation')
    for suffix in ('png','pdf'):fig.savefig(out/('gripper_forces.'+suffix),dpi=150)
    plt.close(fig)
    (out/'gripper_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
    return forces, contacts


def phase_spans(rows, t):
    spans = []
    first = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i]['phase'] != rows[first]['phase']:
            spans.append({'phase': rows[first]['phase'], 'start_s': float(t[first]-t[0]),
                          'end_s': float(t[i-1]-t[0])})
            first = i
    return spans


def augment(case, out):
    case, out = Path(case).resolve(), Path(out).resolve()
    page = out / 'index.html'
    original = page.read_text()
    if 'id="time"' not in original or 'const frames=' not in original:
        raise ValueError('existing measured posture viewer required')
    source = case / 'timeseries.csv'
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    posture_summary = json.loads((out / 'summary.json').read_text())
    if posture_summary['source_csv_sha256'] != digest or Path(posture_summary['case']).resolve() != case:
        raise ValueError('posture viewer and world comparison must use the identical source CSV')
    rows = list(csv.DictReader(source.open()))
    result_name = 'held_result.json' if (case / 'held_result.json').exists() else 'result.json'
    result = json.loads((case / result_name).read_text())
    end_time = result.get('pull_push_evidence', {}).get('legs', {}).get('final_position', {}).get('measurement_sim_s')
    if end_time is not None and not np.isfinite(float(end_time)):
        raise ValueError('finite original evaluation end time required')
    rows, t, positions, delta, error_vector, error = compare(rows, end_time=end_time)
    tolerance = float(result['follower_tracking_tolerance_m'])
    if not np.isfinite(tolerance) or not 0 < tolerance <= .01:
        raise ValueError('recorded positive follower tolerance <=10 mm required')
    spans = phase_spans(rows, t)
    forces, contacts = export_grip(out, rows, t, spans, digest)
    peak = int(np.argmax(error))
    receipts = {'leader': 'leader_gt_receipt_sim_time', 'follower': 'follower_gt_receipt_sim_time',
                'object': 'payload_model_gt_receipt_sim_time'}
    ages = {name: t-np.array([float(r[key]) for r in rows]) for name, key in receipts.items()}
    joint_ages = {name: t-np.array([float(r[name+'_joint_stamp_s']) for r in rows])
                  for name in ('leader', 'follower')}
    if any(not np.all(np.isfinite(a)) for a in (*ages.values(), *joint_ages.values())):
        raise ValueError('finite recorded receipt and joint timestamps required')
    if any(np.max(a) > .1 or np.min(a) < -.02 for a in ages.values()):
        raise ValueError('world evaluation receipt age outside inherited evaluation freshness envelope')
    recorded_peak = result.get('pull_push_evidence', {}).get('following', {}).get('peak_error_m')
    if recorded_peak is not None and not np.isclose(float(recorded_peak), error[peak], atol=1e-12, rtol=0):
        raise ValueError('world comparison differs from original measured acceptance')
    summary = {'case': str(case), 'source_csv_sha256': digest, 'samples': len(rows),
               't0_sim_s': float(t[0]), 'end_sim_s': float(t[-1]),
               'end_scope': 'recorded final-position evaluation time, excludes shared stop' if end_time is not None else 'active motion/hold rows before shared stop', 'reference': 'first active leader_translation observer row',
               'frame': 'world', 'definition': 'delta_i(t)=p_i_world(t)-p_i_world(t0); e=norm(delta_follower-delta_leader)',
               'tcp_source': 'measured q FK transformed by recorded base GT pose; evaluation only',
               'object_source': 'Gazebo payload model GT; evaluation only, never a follower control input',
               'time_basis': 'observer simulation time; latest recorded values, no interpolation or invented GT timestamps',
               'GT_receipt_age_range_s': {k: [float(a.min()), float(a.max())] for k, a in ages.items()},
               'joint_source_age_range_s': {k: [float(a.min()), float(a.max())] for k, a in joint_ages.items()},
               'object_GT_zero_source_stamp_rows': sum(float(r['payload_model_gt_source_stamp_s']) == 0 for r in rows),
               'initial_world_position_m': {k: a[0].tolist() for k, a in positions.items()},
               'final_world_displacement_m': {k: a[-1].tolist() for k, a in delta.items()},
               'peak_3D_following_error_m': float(error[peak]), 'peak_sim_s': float(t[peak]),
               'RMS_3D_following_error_m': float(np.sqrt(np.mean(error**2))),
               'RMS_basis': 'observer samples; not time-weighted or claimed independent measurements',
               'final_3D_following_error_m': float(error[-1]), 'tolerance_m': tolerance,
               'within_recorded_tolerance': bool(np.all(error <= tolerance)),
               'matches_original_peak': bool(recorded_peak is None or abs(float(recorded_peak)-error[peak]) <= 1e-12),
               'spans': spans}
    columns = ['observer_sim_s', 'time_from_motion_start_s', 'phase']
    columns += [name+'_delta_world_'+axis+'_mm' for name in PREFIX for axis in 'xyz']
    columns += ['follower_minus_leader_'+axis+'_mm' for axis in 'xyz'] + ['following_3D_error_mm']
    columns += ['leader_joint_source_stamp_s', 'follower_joint_source_stamp_s']
    columns += [name+'_GT_receipt_sim_s' for name in PREFIX] + ['object_GT_source_stamp_s']
    with (out/'following_timeseries.csv').open('w', newline='') as f:
        writer = csv.writer(f); writer.writerow(columns)
        for i, r in enumerate(rows):
            writer.writerow([t[i], t[i]-t[0], r['phase'], *[v for name in PREFIX for v in delta[name][i]*1000],
                             *error_vector[i]*1000, error[i]*1000, r['leader_joint_stamp_s'], r['follower_joint_stamp_s'],
                             *[r[receipts[name]] for name in PREFIX], r['payload_model_gt_source_stamp_s']])
    fig, axes = plt.subplots(4, 1, figsize=(12, 12), sharex=True, constrained_layout=True)
    styles = {'leader': '-', 'follower': '--', 'object': ':'}
    for j, axis in enumerate('xyz'):
        for name in PREFIX:
            axes[j].plot(t-t[0], delta[name][:, j]*1000, styles[name], color=COLORS[name], lw=1.6,
                         label=name + (' TCP: measured q FK + base GT' if name != 'object' else ' center: evaluation GT'))
        axes[j].set_ylabel('World delta '+axis+' [mm]')
        axes[j].axhline(0, color='#667085', lw=.6)
    axes[3].plot(t-t[0], error*1000, color='#7c3aed', label='norm(delta follower - delta leader), all xyz')
    axes[3].axhline(tolerance*1000, color='#dc2626', ls='--', label=f'recorded tolerance {tolerance*1000:g} mm')
    axes[3].plot(t[peak]-t[0], error[peak]*1000, 'o', color='#7c3aed')
    axes[3].set_ylabel('3D following error [mm]'); axes[3].set_ylim(bottom=0)
    for ax in axes:
        for span in spans:
            color = {'leader_translation': '#2563eb', 'leader_push': '#d97706'}.get(span['phase'], '#64748b')
            ax.axvspan(span['start_s'], span['end_s'], alpha=.045, color=color)
        ax.grid(alpha=.25); ax.legend(fontsize=8, loc='upper left')
    axes[-1].set_xlabel(f'Observer simulation time from motion start t0={t[0]:.3f} s [s]')
    fig.suptitle('Same world frame, independent initial positions subtracted\nMeasured evaluation data; original asynchronous source timestamps retained')
    for suffix in ('png', 'pdf'): fig.savefig(out/('following_world.'+suffix), dpi=150)
    plt.close(fig)
    (out/'following_summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False))
    packed = [[float(t[i]-t[0]), r['phase'], *[float(v) for name in PREFIX for v in delta[name][i]*1000],
               float(error[i]*1000), *forces[i], *contacts[i]] for i, r in enumerate(rows)]
    payload = {'rows': packed, 't0': float(t[0]), 'tolerance': tolerance*1000, 'peak': peak, 'spans': spans, 'grip_bounds': GRIP_BAND_N}
    section = SECTION.replace('INITIAL_POSITIONS', ''.join(
        f'<tr><th>{name}</th>'+''.join(f'<td>{x*1000:.3f}</td>' for x in a[0])+'</tr>' for name,a in positions.items()))
    section = section.replace('START_TIME', f'{t[0]:.3f}').replace('PEAK_ERROR', f'{error[peak]*1000:.3f}')
    section = section.replace('TOLERANCE', f'{tolerance*1000:g}').replace('ROW_MAX', str(len(rows)-1))
    section = section.replace('DATA_LINK', html.escape(str(source)))
    script = SCRIPT.replace('FOLLOWING_DATA', json.dumps(payload, ensure_ascii=False, separators=(',', ':'), allow_nan=False))
    original_clean = re.sub(re.escape(BEGIN)+r'.*?'+re.escape(END), '', original, flags=re.S)
    original_clean = re.sub(re.escape(JS_BEGIN)+r'.*?'+re.escape(JS_END), '', original_clean, flags=re.S)
    backup = out/'index.before_following.html'
    if not backup.exists(): backup.write_text(original)
    marker = '<section><h2>動作区間の姿勢</h2>'
    if marker not in original_clean: raise ValueError('posture viewer insertion point missing')
    updated = original_clean.replace(marker, BEGIN+section+END+'\n'+marker, 1)
    updated = updated.replace('</html>', JS_BEGIN+script+JS_END+'</html>', 1)
    page.write_text(updated)
    assert hashlib.sha256(source.read_bytes()).hexdigest() == digest
    (out/'FOLLOWING.md').write_text(
        '# world座標での変位追従\n\n'
        f'元CSV: `{source}`\n\n'
        f't0={t[0]:.3f} s。最初の引き動作から押し終端の保持まで{len(rows)}行を使用。\n\n'
        '各手先・物体のworld位置から、それぞれのt0位置を減算する。ローカルxの符号を単に反転した図ではない。'
        'TCPは実測関節角のFKと台車GT姿勢から算出、物体はGazebo GT。いずれも評価用。'
        '同じロガー行の直近記録を用い、同時刻補間やゼロGTスタンプの補完はしない。\n\n'
        f'最大3D追従誤差: {error[peak]*1000:.6f} mm（許容{tolerance*1000:g} mm）。元の合格判定の最大値とも一致。'
        '横軸は動作開始からの観測sim時間。既存の関節姿勢グラフの0秒基準とは異なるため、両方に絶対sim時刻を表示する。\n\n'
        'HTMLのX/Y/Z選択は変位グラフの表示軸だけを変える。誤差は常に3Dノルム。'
        '姿勢スライダ操作に追従してマーカーが移動し、追従グラフの時刻操作も姿勢表示を近傍記録へ合わせる。'
        '最終HOLDは元の姿勢スライダ範囲外のため、その区間では姿勢を同期せずその旨を表示する。\n\n'
        'グリッパー力は左右それぞれの指先F/Tセンサ座標の|Fx| [N]。各ロガー行の最新監視値であり、指センサ元時刻はCSVにない。欠測は0に置き換えない。時刻スライダを変位・姿勢図と連動し、接触状態も表示する。gripper_forces.csv/png/pdfとgripper_summary.jsonに保存。8..26 N線は既存のシミュレーション監視範囲。\n\n'
        '再生成:\n```bash\nPYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 tools/amir_following_plot.py '
        f'--case {case} --posture {out}\n```\n')
    return summary


SECTION = r'''
<style>
#world-following .wide {width:100%;height:auto;display:block;touch-action:pan-y}
#world-following .cards{display:flex;gap:12px;flex-wrap:wrap;margin:16px 0}
#world-following .card{padding:12px 16px;background:#f1f5f9;border-radius:8px;flex:1;min-width:150px}
#world-following .card strong{display:block;font-size:22px;margin-top:6px}
#world-following .controls{display:flex;gap:18px;align-items:center;flex-wrap:wrap}
#world-following input[type=checkbox]{width:auto}
#world-following .hint{font-size:14px;color:#475569}
#world-following td,#world-following th{font-variant-numeric:tabular-nums}
#world-following .math{padding:12px;background:#eff6ff;border-left:4px solid #2563eb}
</style>
<section id="world-following">
<h2>追従の確認：同じworld座標で開始位置からの変位を比較</h2>
<p>リーダー手先・フォロワー手先・物体中心が<strong>同じ方向へ、同じ量だけ動いたか</strong>を確認します。絶対位置や関節角の一致を比較するグラフではありません。</p>
<p class="math">Δpᵂᵢ(t) = pᵂᵢ(t) − pᵂᵢ(t₀)　／　e<sub>follow</sub>(t) = ‖Δpᵂ<sub>follower</sub>(t) − Δpᵂ<sub>leader</sub>(t)‖₂</p>
<div class="cards"><div class="card">比較の開始時刻 t₀<strong>START_TIME s</strong></div><div class="card">最大3D追従誤差<strong>PEAK_ERROR mm</strong></div><div class="card">記録された許容値<strong>TOLERANCE mm</strong></div></div>
<div class="controls"><label>World axis <select id="following-axis"><option value="0">X: Transport direction</option><option value="1">Y: Lateral direction</option><option value="2">Z: Vertical direction</option></select></label>
<label style="color:#2563eb"><input type="checkbox" data-following-series="0" checked> Leader end effector</label>
<label style="color:#d97706"><input type="checkbox" data-following-series="1" checked> Follower end effector</label>
<label style="color:#0f766e"><input type="checkbox" data-following-series="2" checked> Object center</label></div>
<p class="hint">3本が重なるほど搬送変位が一致しています。X/Y/Zを切り替えると小さい横ずれ・高さ変化も確認できます。線上をクリックして時刻を選べます。</p>
<svg id="following-displacement" class="wide" viewBox="0 0 1100 365" role="img" aria-label="world座標の開始位置からの変位比較"></svg>
<svg id="following-error" class="wide" viewBox="0 0 1100 265" role="img" aria-label="両手先の3次元変位追従誤差"></svg>
<label for="following-time">実測記録の時刻</label><input id="following-time" type="range" min="0" max="ROW_MAX" value="0" step="1">
<p id="following-when" aria-live="polite"></p><p class="hint" id="following-sync"></p>
<table><thead><tr><th>記録量</th><th>Δworld X [mm]</th><th>Δworld Y [mm]</th><th>Δworld Z [mm]</th></tr></thead><tbody id="following-values"></tbody></table>
<h3 id="gripper-forces">グリッパー把持力：各時刻の左右押付け反力</h3>
<p>指先F/Tセンサのセンサ座標X成分の大きさ <strong>|Fx| [N]</strong> を、左右別々に表示します。変位・姿勢と同じ時刻スライダで確認できます。</p>
<div class="controls">
<label style="color:#2563eb"><input type="checkbox" data-grip-series="0" checked> Leader left finger</label>
<label style="color:#d97706"><input type="checkbox" data-grip-series="1" checked> Leader right finger</label>
<label style="color:#0f766e"><input type="checkbox" data-grip-series="2" checked> Follower left finger</label>
<label style="color:#dc2626"><input type="checkbox" data-grip-series="3" checked> Follower right finger</label></div>
<svg id="gripper-force-plot" class="wide" viewBox="0 0 1100 365" role="img" aria-label="両機の左右グリッパー押付け反力の時系列"></svg>
<label for="gripper-time">把持力を確認する時刻（上の変位スライダと連動）</label><input id="gripper-time" type="range" min="0" max="ROW_MAX" value="0" step="1">
<p id="gripper-when" aria-live="polite"></p>
<table><thead><tr><th>ロボット</th><th>左指 |Fx| [N]</th><th>右指 |Fx| [N]</th><th>左接触</th><th>右接触</th></tr></thead><tbody id="gripper-values"></tbody></table>
<p class="hint">8〜26 Nの帯は既存のシミュレーション監視範囲です。横軸はCSVロガーの観測sim時刻で、各行に保存された最新監視値を表示します。指センサ固有の元時刻はこのCSVに保存されていません。欠測は「欠測」と表示し、線を切ります。数値を補間したり、欠測を0 Nに置き換えたりしません。</p>
<p><a href="gripper_forces.png">把持力グラフPNG</a> / <a href="gripper_forces.pdf">PDF</a> / <a href="gripper_forces.csv">各時刻の把持力CSV</a> / <a href="gripper_summary.json">値の定義・最小最大JSON</a></p>
<details><summary>開始時の絶対world位置（グラフでは各行の値を引いて0にそろえる）</summary>
<table><tr><th>対象</th><th>world X [mm]</th><th>world Y [mm]</th><th>world Z [mm]</th></tr>INITIAL_POSITIONS</table>
<p>両手先は異なる位置を把持しています。物理的な位置が一致しているという意味ではありません。</p></details>
<p class="hint">手先world位置：実測関節角のFK＋記録された台車GT姿勢。物体中心：Gazebo GT。どちらも評価専用で、フォロワー制御への入力ではありません。最初の引き動作から既存の最終保持判定までを表示し、停止処理中の値は含めません。同じロガー行の直近値を使用し、同期補間はしていません。元GTスタンプが0のデータは、受信sim時刻を別に保持しています。姿勢図は各台車のローカル座標です。</p>
<p class="hint">この直進試験の位置追従を示す図です。力覚による追従・把持維持の確認には、F/T・局所制御・接触・反力・ベース停止のログも併せて使います。</p>
<p><a href="following_world.png">全軸のグラフPNG</a> / <a href="following_world.pdf">PDF</a> / <a href="following_timeseries.csv">変位・誤差CSV</a> / <a href="following_summary.json">計算条件JSON</a> / <a href="FOLLOWING.md">定義と再生成手順</a></p>
</section>
'''

SCRIPT = r'''
<script>
(() => {
const data=FOLLOWING_DATA, rows=data.rows, colors=['#2563eb','#d97706','#0f766e'];
const names=['Leader end effector','Follower end effector','Object center'];
const gripNames=['Leader left finger','Leader right finger','Follower left finger','Follower right finger'];
const axis=document.getElementById('following-axis'), slider=document.getElementById('following-time');
const displacement=document.getElementById('following-displacement'), error=document.getElementById('following-error');
const gripPlot=document.getElementById('gripper-force-plot'),gripSlider=document.getElementById('gripper-time');
const gripSelected=[true,true,true,true],gripColors=['#2563eb','#d97706','#0f766e','#dc2626'];
const selected=[true,true,true], W=1100, left=85,right=24, top=25, bottom=45;
let current=0, maps={};
const maxT=rows[rows.length-1][0] || 1;
const phaseName=p=>({'leader_translation':'引く','leader_push':'押す','pull_hold':'折り返し保持','HOLD':'保持'}[p] || p);
function nearest(values,value,get){let lo=0,hi=values.length;while(lo<hi){const mid=(lo+hi)>>1;if(get(values[mid])<value)lo=mid+1;else hi=mid;}if(lo===0)return 0;if(lo===values.length)return lo-1;return Math.abs(get(values[lo])-value)<Math.abs(get(values[lo-1])-value)?lo:lo-1;}
function plot(svg,sets,yLabel,H,includeTolerance,showLegend=false,yTickStep=null){
 svg.setAttribute('viewBox',`0 0 ${W} ${H+(showLegend?50:0)}`);
 let vals=sets.flatMap(s=>s.values).filter(Number.isFinite);if(!vals.length)vals=[0];let mn=Math.min(...vals), mx=Math.max(...vals);
 if(includeTolerance==='grip'){mn=0;mx=Math.max(28,data.grip_bounds[1]*1.1,mx*1.1);}
 else if(includeTolerance===true){mn=0;mx=Math.max(mx,data.tolerance)*1.1;}else{const pad=Math.max((mx-mn)*.08,.01);mn-=pad;mx+=pad;}
 if(yTickStep){mn=Math.floor(mn/yTickStep)*yTickStep;mx=Math.ceil(mx/yTickStep)*yTickStep;if(mx<=mn)mx=mn+yTickStep;}
 const x=v=>left+v/maxT*(W-left-right), y=v=>top+(mx-v)/(mx-mn)*(H-top-bottom);
 let markup='';
 for(const span of data.spans){const fill=span.phase==='leader_translation'?'#2563eb':span.phase==='leader_push'?'#d97706':'#64748b';markup+=`<rect x="${x(span.start_s)}" y="${top}" width="${Math.max(0,x(span.end_s)-x(span.start_s))}" height="${H-top-bottom}" fill="${fill}" opacity=".045"/>`;}
 const yTicks=yTickStep?Array.from({length:Math.round((mx-mn)/yTickStep)+1},(_,i)=>mx-i*yTickStep):Array.from({length:5},(_,i)=>mx-i*(mx-mn)/4);
 for(const v of yTicks){const yy=y(v);markup+=`<line x1="${left}" x2="${W-right}" y1="${yy}" y2="${yy}" stroke="#e2e8f0"/><text class="y-tick" x="${left-10}" y="${yy+4}" text-anchor="end" font-size="12">${v.toFixed(yTickStep?0:Math.abs(mx-mn)<10?3:1)}</text>`;}
 for(let i=0;i<=5;i++){const v=maxT*i/5,xx=x(v);markup+=`<line x1="${xx}" x2="${xx}" y1="${top}" y2="${H-bottom}" stroke="#e2e8f0"/><text x="${xx}" y="${H-bottom+20}" text-anchor="middle" font-size="12">${v.toFixed(1)}</text>`;}
 markup+=`<text x="18" y="${H/2}" transform="rotate(-90 18 ${H/2})" text-anchor="middle" font-size="13">${yLabel}</text><text x="${W/2}" y="${H-5}" text-anchor="middle" font-size="12">Observer simulation time since motion start t₀ [s]</text>`;
 if(includeTolerance==='grip'){const [lo,hi]=data.grip_bounds;markup+=`<rect x="${left}" y="${y(hi)}" width="${W-left-right}" height="${y(lo)-y(hi)}" fill="#16a34a" opacity=".055"/>`;}
 if(includeTolerance===true)markup+=`<line x1="${left}" x2="${W-right}" y1="${y(data.tolerance)}" y2="${y(data.tolerance)}" stroke="#dc2626" stroke-dasharray="8 5"/><text x="${W-right-6}" y="${y(data.tolerance)-6}" text-anchor="end" fill="#dc2626" font-size="12">Tolerance: ${data.tolerance} mm (3D)</text>`;
 for(const series of sets){let pen=false;const pieces=[];series.values.forEach((v,i)=>{if(!Number.isFinite(v)){pen=false;return;}const xx=x(rows[i][0]).toFixed(2),yy=y(v).toFixed(3);pieces.push(pen?(series.step?'H'+xx+'V'+yy:'L'+xx+','+yy):'M'+xx+','+yy);pen=true;});const path=pieces.join('');markup+=`<path d="${path}" fill="none" stroke="${series.color}" stroke-width="2" ${series.dash?'stroke-dasharray="'+series.dash+'"':''}/>`;}
 markup+=`<line class="following-cursor" x1="${left}" x2="${left}" y1="${top}" y2="${H-bottom}" stroke="#334155" stroke-dasharray="3 3"/>`;
 if(showLegend){const entries=sets.filter(s=>s.label),itemWidth=220,start=(W-entries.length*itemWidth)/2;
  markup+='<g class="plot-legend" role="group" aria-label="Legend">';
  entries.forEach((series,k)=>{markup+=`<g transform="translate(${start+k*itemWidth},${H+25})"><line x1="0" x2="36" y1="0" y2="0" stroke="${series.color}" stroke-width="2" ${series.dash?'stroke-dasharray="'+series.dash+'"':''}/><text x="46" y="5" font-size="14" fill="#0f172a">${series.label}</text></g>`;});
  markup+='</g>';
 }
 svg.innerHTML=markup;return {x,y};
}
function render(){const j=Number(axis.value), sets=[];for(let k=0;k<3;k++)if(selected[k])sets.push({values:rows.map(r=>r[2+k*3+j]),color:colors[k],dash:['','8 4','2 4'][k],label:names[k]});
 if(!sets.length)sets.push({values:rows.map(()=>0),color:'transparent'});
 maps.disp=plot(displacement,sets,'World displacement '+['X','Y','Z'][j]+' [mm]',315,false,true,50);
 maps.err=plot(error,[{values:rows.map(r=>r[11]),color:'#7c3aed'}],'3D following error [mm]',265,true);update(current,false);}
function renderGrip(){const sets=[];for(let k=0;k<4;k++)if(gripSelected[k])sets.push({values:rows.map(r=>r[12+k]),color:gripColors[k],dash:k%2?'6 3':'',step:true,label:gripNames[k]});if(!sets.length)sets.push({values:rows.map(()=>0),color:'transparent'});maps.grip=plot(gripPlot,sets,'Finger normal-force magnitude |Fx| [N]',315,'grip',true,10);}
function update(index,syncPose){current=Math.max(0,Math.min(rows.length-1,index));slider.value=String(current);const r=rows[current],sim=data.t0+r[0];
 document.getElementById('following-when').textContent=`開始から ${r[0].toFixed(3)} s ／ 絶対sim ${sim.toFixed(3)} s ／ ${phaseName(r[1])} ／ 3D追従誤差 ${r[11].toFixed(3)} mm`;
 document.getElementById('following-values').innerHTML=names.map((name,k)=>`<tr><th style="color:${colors[k]}">${name}</th>${r.slice(2+k*3,5+k*3).map(v=>`<td>${v.toFixed(3)}</td>`).join('')}</tr>`).join('')+`<tr><th>Follower − Leader</th>${[0,1,2].map(j=>`<td>${(r[5+j]-r[2+j]).toFixed(3)}</td>`).join('')}</tr>`;
 for(const [svg,map] of [[displacement,maps.disp],[error,maps.err],[gripPlot,maps.grip]]){const line=svg.querySelector('.following-cursor');line.setAttribute('x1',map.x(r[0]));line.setAttribute('x2',map.x(r[0]));}
 const inRange=sim>=frames[0].time && sim<=frames[frames.length-1].time;
 if(syncPose && inRange){const i=nearest(frames,sim,f=>f.time);input.value=String(i);show();}
 const poseTime=frames[Number(input.value)].time;
 document.getElementById('following-sync').textContent=inRange?`姿勢図の近傍記録：sim ${poseTime.toFixed(3)} s（501点の姿勢記録と全観測行を補間せず対応）`:'最終保持は元の姿勢図の記録範囲外です。この区間では変位グラフだけを更新し、姿勢図は同期しません。';
 gripSlider.value=String(current);
 const forceText=v=>Number.isFinite(v)?v.toFixed(3):'欠測',contactText=v=>v===true?'接触あり':v===false?'接触なし':'欠測';
 document.getElementById('gripper-when').textContent=`開始から ${r[0].toFixed(3)} s ／ 絶対sim ${sim.toFixed(3)} s ／ ${phaseName(r[1])}`;
 document.getElementById('gripper-values').innerHTML=['Leader','Follower'].map((name,k)=>`<tr><th>${name}</th><td>${forceText(r[12+2*k])}</td><td>${forceText(r[13+2*k])}</td><td>${contactText(r[16+2*k])}</td><td>${contactText(r[17+2*k])}</td></tr>`).join('');
 window.amirGripperState={index:current,simTime:sim,forcesN:r.slice(12,16),contacts:r.slice(16,20)};
 window.amirFollowingState={index:current,simTime:sim,errorMm:r[11],axis:['X','Y','Z'][Number(axis.value)],samples:rows.length,peakErrorMm:rows[data.peak][11],inPoseRange:inRange};
}
axis.addEventListener('change',render);
for(const box of document.querySelectorAll('[data-following-series]'))box.addEventListener('change',()=>{selected[Number(box.dataset.followingSeries)]=box.checked;render();});
gripSlider.addEventListener('input',()=>update(Number(gripSlider.value),true));
for(const box of document.querySelectorAll('[data-grip-series]'))box.addEventListener('change',()=>{gripSelected[Number(box.dataset.gripSeries)]=box.checked;renderGrip();update(current,false);});
slider.addEventListener('input',()=>update(Number(slider.value),true));
input.addEventListener('input',()=>update(nearest(rows,frames[Number(input.value)].time-data.t0,r=>r[0]),false));
for(const svg of [displacement,error,gripPlot])svg.addEventListener('click',event=>{const rect=svg.getBoundingClientRect(),xx=(event.clientX-rect.left)*W/rect.width,t=Math.max(0,Math.min(maxT,(xx-left)/(W-left-right)*maxT));update(nearest(rows,t,r=>r[0]),true);});
renderGrip();render();document.getElementById('world-following').dataset.ready='true';
})();
</script>
'''


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--case', type=Path, required=True)
    p.add_argument('--posture', type=Path, required=True, help='existing posture output directory to augment')
    a = p.parse_args()
    print(json.dumps(augment(a.case, a.posture), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
