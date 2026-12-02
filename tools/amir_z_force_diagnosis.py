"""Offline force/kinematics comparison. Never run in the control loop."""
import argparse
import csv
import html
import json
import os
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

PHASES = {'leader_translation', 'HOLD', 'z_lowering', 'z_lower_settle', 'z_lower_hold'}


def review(case, output):
    case = Path(case).resolve()
    result = json.loads((case/'result.json').read_text())
    fields = ['sim_time', 'wall_time', 'adm_delta_Fz_N', 'adm_v_z_adm_m_s',
              'native_object_rotation_since_grasp_rad']
    fields += [f'adm_e_track_xyz_m_{i}' for i in range(3)]
    fields += [f'{r}_tcp_world_evaluation_{i}' for r in ('leader', 'follower') for i in range(3)]
    fields += [f'{r}_native_{s}_force_N' for r in ('leader', 'follower') for s in ('left', 'right')]
    fields += [f'payload_model_gt_orientation_xyzw_{i}' for i in range(4)]
    samples, phases, contacts, drives, direction_history, pending_history = [], [], [], [], [], []
    with (case/'timeseries.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['phase'] not in PHASES:
                continue
            try:
                values = [float(row[k]) for k in fields]
            except (KeyError, ValueError):
                continue
            if np.isfinite(values).all():
                samples.append(values)
                phases.append(row['phase'])
                drives.append(float(row.get('adm_z_admittance_drive_Fz_N') or 'nan'))
                direction_history.append(float(row.get('adm_z_reference_motion_direction') or 'nan'))
                pending_history.append(float(row.get('adm_z_reversal_pending_s') or 'nan'))
                contacts.append(all(row[f'{r}_native_{s}_contact'].lower() in ('true', '1', '1.0')
                                    for r in ('leader', 'follower') for s in ('left', 'right')))
    if len(samples) < 2:
        raise ValueError('No measured transport; preparation failures are separate')
    a = np.array(samples)
    index = {key: i for i, key in enumerate(fields)}
    a[:, 0] -= a[0, 0]
    t = a[:, 0]
    column = lambda key: a[:, index[key]]
    positions = {r: np.column_stack([column(f'{r}_tcp_world_evaluation_{i}') for i in range(3)])
                 for r in ('leader', 'follower')}
    delta = {r: v-v[0] for r, v in positions.items()}
    difference = delta['follower']-delta['leader']
    gap = np.linalg.norm(difference, axis=1)*1000
    quat = np.column_stack([column(f'payload_model_gt_orientation_xyzw_{i}') for i in range(4)])
    norm = np.linalg.norm(quat, axis=1)
    if np.any(abs(norm-1) > 1e-3):
        raise ValueError('Invalid recorded object quaternion')
    x, y, z, w = (quat/norm[:, None]).T
    rotations = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ]).transpose(2, 0, 1)
    initial_span = positions['follower'][0]-positions['leader'][0]
    # Evaluation-only rigid-body decomposition; never infer slip from this
    # residual alone, which also contains contact deformation/observation error.
    rotated_span = np.einsum('nij,j->ni', rotations, rotations[0].T@initial_span)
    rotation_difference = rotated_span-initial_span
    relative_residual = np.linalg.norm(difference-rotation_difference, axis=1)*1000
    local = np.linalg.norm(np.column_stack([column(f'adm_e_track_xyz_m_{i}') for i in range(3)]), axis=1)*1000
    # Actual TCP velocities are offline 0.2-second secants on a 20ms grid.
    # All extrema/acceptance below still use every original measured sample.
    grid = np.arange(t[0]+.1, t[-1]-.1, .02)
    velocity = {r: (np.interp(grid+.1, t, v[:, 2])-np.interp(grid-.1, t, v[:, 2]))/.2*1000
                for r, v in positions.items()}
    reference = np.interp(grid, t, column('adm_v_z_adm_m_s'))*1000
    opposed = (velocity['leader'] < -.1) & (velocity['follower'] > .1)
    lowering_executed = 'z_lowering' in phases
    peak = int(np.argmax(gap))
    config = result['z_experiment']
    core_path='src/humbleble_ws/amir_compliance_control/amir_compliance_control/vertical_admittance.py'
    archived_core=case/'source_snapshot'/core_path
    recorded_code=archived_core.read_text() if archived_core.exists() else ''
    confirmation=config['controller_parameters'].get('z_force_direction_confirmation',False)
    policy=('provisional reversal + restoring response' if confirmation and 'established_direction' in recorded_code
            else 'direction confirmation' if confirmation
            else 'force slew' if config['controller_parameters'].get('z_force_rate_limit_n_s',0.) else 'legacy')
    guard = subprocess.run(['rg', '--no-filename', '--max-count', '1',
        '"kind": "(z_following_budget_stop|native_grasp_translation_guard_stop|native_base_drift_or_collision_stop|constraint_guard_stop)"',
        str(case/'events.jsonl')], capture_output=True, text=True, check=False)
    if guard.returncode not in (0, 1):
        raise ValueError('Could not read recorded stop events: '+guard.stderr)
    summary = {
        'case': str(case), 'passed': result['passed'], 'error': result.get('error'),
        'offline_analysis_passed': json.loads((case/'z_plot_summary.json').read_text()).get('analysis_passed')
            if (case/'z_plot_summary.json').exists() else None,
        'displacement_xyz_m': config['displacement_xyz_m'],
        'speed_mm_s': config['speed_m_s']*1000,
        'return_speed_mm_s': config['return_speed_m_s']*1000,
        'mass_kg': config['controller_parameters']['z_mass_kg'],
        'damping_ns_m': config['controller_parameters']['z_damping_ns_m'],
        'force_rate_limit_N_s': config['controller_parameters'].get('z_force_rate_limit_n_s', 0.),
        'recorded_force_policy':policy,
        'recorded_core_sha256':json.loads((case/'source_hashes.json').read_text()).get(core_path),
        'local_direction_confirmation': config['controller_parameters'].get('z_force_direction_confirmation', False),
        'local_reversal_confirmation_s': (5*config['controller_parameters']['z_mass_kg']/config['controller_parameters']['z_damping_ns_m']
            if config['controller_parameters'].get('z_force_direction_confirmation', False) else 0.),
        'local_reference_commit_distance_mm': (config['controller_parameters']['z_speed_m_s']*1000
            *5*config['controller_parameters']['z_mass_kg']/config['controller_parameters']['z_damping_ns_m']
            if confirmation and 'established_direction' in recorded_code else None),
        'local_reference_direction_changes': [
            {'elapsed_sim_s': float(t[i]), 'from': int(direction_history[i-1]), 'to': int(direction_history[i])}
            for i in range(1, len(t)) if np.isfinite(direction_history[i-1:i+1]).all()
            and direction_history[i-1] != direction_history[i]],
        'max_local_reversal_pending_s': max((v for v in pending_history if np.isfinite(v)), default=None),
        'recovery_speed_m_s': config['controller_parameters']['z_speed_m_s'],
        'reference_acceleration_mm_s2': config['controller_parameters'].get('z_acceleration_m_s2', .05)*1000,
        'max_measured_3D_difference_mm': float(gap[peak]),
        'phase_max_3D_difference_mm': {p: float(gap[np.array(phases)==p].max()) for p in dict.fromkeys(phases)},
        'peak_at_elapsed_sim_s': float(t[peak]), 'peak_phase': phases[peak],
        'local_tracking_norm_at_global_peak_mm': float(local[peak]),
        'object_rotation_contribution_at_global_peak_mm': float(np.linalg.norm(rotation_difference[peak])*1000),
        'relative_grasp_deformation_or_observation_residual_at_peak_mm': float(relative_residual[peak]),
        'initial_measured_TCP_separation_m': float(np.linalg.norm(initial_span)),
        'all_four_contacts_true_on_valid_motion_rows': all(contacts),
        'finger_normal_force_range_N': {f'{r}_{s}': [float(column(f'{r}_native_{s}_force_N').min()),
            float(column(f'{r}_native_{s}_force_N').max())] for r in ('leader', 'follower') for s in ('left', 'right')},
        'recorded_guard_event': json.loads(guard.stdout.strip()) if guard.returncode == 0 else None,
        'endpoint_stop_reasons': {r: v.get('reason') for r, v in result.get('final_endpoints', {}).items()},
        'max_local_tracking_norm_mm': float(local.max()),
        'final_displacement_difference_mm': float(gap[-1]),
        'final_world_Z_displacements_mm': {r: float(v[-1, 2]*1000) for r, v in delta.items()},
        'motion_duration_sim_s': float(t[-1]),
        'motion_duration_wall_s': float(column('wall_time')[-1]-column('wall_time')[0]),
        'lowering_executed': lowering_executed,
        'opposed_actual_Z_time_s': float(opposed.sum()*.02) if lowering_executed else None,
        'opposed_actual_upward_travel_mm': float(velocity['follower'][opposed].sum()*.02) if lowering_executed else None,
        'opposed_velocity_estimator': '0.2 s secant, 20 ms grid, +/-0.1 mm/s sign thresholds; diagnostic only',
        'safe_stop_verified': result.get('safe_stop_verified'),
        'grasp_held_after_stop': result.get('grasp_held_after_stop'),
        'normal_15mm_assist_qualified': result.get('z_motion_evidence', {}).get('normal_15mm_assist_policy_qualified'),
        'remaining_owned_pids': result.get('remaining_owned_pids'),
        'gravity_causality': 'not isolated by a gravity intervention; correlation is not causation',
    }
    fig, axes = plt.subplots(5, 1, figsize=(13, 15), layout='constrained')
    thin = np.unique(np.r_[np.arange(0, len(t), 10), len(t)-1])
    for r in delta:
        axes[0].plot(t[thin], delta[r][thin, 2]*1000, label=r.title()+' actual world Z')
    axes[0].set_ylabel('World Z displacement [mm]')
    axes[1].plot(t[thin], gap[thin], label='Actual 3D displacement difference')
    axes[1].plot(t[thin], local[thin], label='Local reference - actual TCP norm')
    axes[1].plot(t[thin], np.linalg.norm(rotation_difference[thin], axis=1)*1000,
                 ls='--', label='Rigid object rotation contribution (evaluation)')
    axes[1].plot(t[thin], relative_residual[thin], ls=':', label='Remaining relative grasp/observation residual')
    axes[1].axhline(10, color='red', ls=':', label='Unchanged 10 mm budget')
    axes[1].set_ylabel('Position difference [mm]')
    axes[2].plot(t[thin], column('adm_delta_Fz_N')[thin], label='Fz - frozen initial equilibrium')
    if summary['force_rate_limit_N_s'] and np.isfinite(drives).any():
        axes[2].plot(t[thin], np.array(drives)[thin], ls='--', label='Admittance drive force (slew + antiwindup)')
    axes[2].axhline(0, color='gray', lw=.7)
    axes[2].set_ylabel('Local Fz increment [N]')
    for r in velocity:
        axes[3].plot(grid, velocity[r], label=r.title()+' actual (0.2 s secant)')
    axes[3].plot(grid, reference, ls='--', label='Follower admittance reference')
    axes[3].set_ylabel('Z velocity [mm/s]')
    axes[4].plot(t[thin], np.degrees(column('native_object_rotation_since_grasp_rad')[thin]),
                 label='Object rotation from grasp (evaluation only)')
    axes[4].set_ylabel('Object rotation magnitude [deg]')
    for ax in axes:
        ax.set_xlabel('Simulation time since motion start [s]')
        ax.legend(fontsize=8)
        ax.grid(alpha=.25)
    fig.suptitle(f"{case.parent.name}: up {summary['speed_mm_s']:g} / down {summary['return_speed_mm_s']:g} mm/s, reference slew {summary['reference_acceleration_mm_s2']:g} mm/s², "
                 + ('PASS' if summary['passed'] else 'FAIL'))
    image = output/(case.parent.name+'.png')
    fig.savefig(image, dpi=135)
    opening = velocity['follower']-velocity['leader']
    down = velocity['leader'] < -.1
    center = float(grid[np.argmax(np.where(down, opening, -np.inf))]) if down.any() else float(t[peak])
    left, right = max(0., center-5.), min(float(t[-1]), center+5.)
    for panel in axes:
        panel.set_xlim(left, right)
        visible = []
        for line in panel.lines:
            xdata, ydata = np.asarray(line.get_xdata()), np.asarray(line.get_ydata())
            values = ydata[(xdata >= left) & (xdata <= right)]
            visible.extend(values[np.isfinite(values)])
        if visible:
            low, high = min(visible), max(visible)
            pad = max((high-low)*.1, 1e-5)
            panel.set_ylim(low-pad, high+pad)
    axes[1].set_ylim(-.1, max(10.5, axes[1].get_ylim()[1]))
    fig.suptitle(case.parent.name+': maximum relative-Z opening rate window')
    fig.savefig(output/(case.parent.name+'_zoom.png'), dpi=135)
    plt.close(fig)
    summary['diagnostic_zoom_center_elapsed_sim_s'] = center
    return summary, image.name


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', action='append', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    reviews = [review(case, args.output) for case in args.case]
    (args.output/'summary.json').write_text(json.dumps([s for s, _ in reviews], ensure_ascii=False, indent=2)+'\n')
    rows, figures = [], []
    for summary, image in reviews:
        values = [Path(summary['case']).parent.name, summary['displacement_xyz_m'][2]*1000,
                  summary['speed_mm_s'], summary['return_speed_mm_s'], summary['mass_kg'], summary['damping_ns_m'], summary['reference_acceleration_mm_s2'], summary['force_rate_limit_N_s'],
                  summary['local_reversal_confirmation_s'],summary['recorded_force_policy'],
                  summary['passed'], round(summary['max_measured_3D_difference_mm'], 3),
                  round(summary['max_local_tracking_norm_mm'], 3),
                  round(summary['opposed_actual_Z_time_s'], 2) if summary['lowering_executed'] else 'N/A: no lowering',
                  summary['safe_stop_verified'], summary['grasp_held_after_stop']]
        rows.append('<tr>'+''.join('<td>'+html.escape(str(v))+'</td>' for v in values)+'</tr>')
        detail = os.path.relpath(Path(summary['case'])/'z_index.html', args.output)
        phase_text = ', '.join(f'{name}: {value:.3f} mm' for name, value in summary['phase_max_3D_difference_mm'].items())
        figures.append(f'<h2>{html.escape(Path(summary["case"]).parent.name)}</h2>'
                       f'<p><a href="{html.escape(detail)}">Detailed HTML</a></p><p>区間別最大3D変位差：{html.escape(phase_text)}</p><img src="{html.escape(image)}">'
                       f'<p>変位差の増加率が大きい区間の拡大（下降未実行の場合は最大変位差付近）。速度は実測位置の0.2秒差分です。</p>'
                       f'<img src="{html.escape(Path(image).stem)}_zoom.png">')
    text = '''<!doctype html><html lang="ja"><meta charset="utf-8"><title>Z力覚追従・応答改善</title>
<style>body{font-family:sans-serif;max-width:1250px;margin:2em auto}td,th{padding:.5em;border:1px solid #ccc}table{border-collapse:collapse;display:block;overflow-x:auto}img{width:100%}</style>
<h1>Z力覚追従・応答改善</h1>
<p>速度単位はmm/sです。1.2 mm/s = 0.0012 m/s。全試験でURDF、10 mm・接触・反力監視、Fz基準の一度だけのラッチを維持します。フォロワーへリーダー状態・物体GTは入力しません。</p>
<p>既存試験では下降中にFz増分が正へ変化し、フォロワー目標・実測手先が上昇する区間を確認しました。初期の静的荷重は差し引かれています。荷重分担・接触・物体の傾きの関与は考えられますが、重力単独の因果関係は未確定です。</p>
<p>測定Fzと安全監視を維持したまま、Zアドミッタンスへ渡す駆動力の変化率を任意に制限できます。駆動力の飽和値は既存速度上限から Fdb + D×vmax と計算し、大きな力を内部へ蓄積させません。これはセンサの停止閾値ではありません。測定値と駆動力を別々にCSVへ記録し、Fz基準は再設定しません。標準は0（無効）で、既存計算との一致を検証しています。</p>
<p>数式：Fdrive[k] = clip(clip(ΔFz[k], ±(Fdb+D×vmax)), Fdrive[k−1] ± R×dt)。その後 M×dv/dt + D×v = deadband(Fdrive)、p_ref = p_home + ∫v dt。真の方向転換も遅れるため、合否は実測の全往復で判定します。速度変化率だけを制限した初期候補も、不合格のまま残しています。</p>
<p>追加オプションの方向確認は、フォロワー自身の力とアドミッタンス参照速度の履歴だけを使います。反対向きの測定力・駆動力がともに5M/D秒持続するまで参照速度の逆転を抑えます。既存方向へ戻る力と力ゼロは変化率制限を待たず反映します。M=2 kg、D=5 Ns/mでは確認時間は2秒です。真の反転に対しても遅延が生じるため、上下往復の実測試験が必要です。標準は無効。測定F/Tの安全監視、初期力基準、10 mm監視は変更しません。</p>
<p>復帰応答の追加修正では、逆転後の参照移動量がvmax×5M/D（今回4 mm）に達するまで新方向を暫定扱いとします。その間に元の力方向へ戻った場合は、追加の確認待ちを入れず応答します。ここで使う移動量はアドミッタンス参照の変位であり、実測変位や安全許容値ではありません。各試行の記録ソースから方式を区別し、同じパラメータ名でも修正前後を混同しません。</p>
<table><tr><th>Case</th><th>Lift distance mm</th><th>Up speed mm/s</th><th>Down speed mm/s</th><th>Virtual mass kg</th><th>Virtual damping Ns/m</th><th>Reference acceleration mm/s²</th><th>Force slew N/s (0=off)</th><th>Local reversal confirmation s (0=off)</th><th>Recorded policy revision</th><th>Runtime PASS</th><th>Max 3D difference mm</th><th>Max local tracking mm</th><th>Opposed actual motion s</th><th>Safe stop</th><th>Grasp held after stop</th></tr>'''
    qualified = [s for s, _ in reviews if s['passed'] and s['offline_analysis_passed']
                 and s['normal_15mm_assist_qualified'] and s['displacement_xyz_m'] == [0., 0., .25]
                 and Path(s['case']).is_relative_to(args.output.resolve())]
    command = '<p>今回の変更での250 mm全往復合格条件は未確定です。部分試験や未完了試験を高速化の合格とは扱いません。</p>'
    if qualified:
        best = max(qualified, key=lambda s: (s['speed_mm_s'], -s['max_measured_3D_difference_mm']))
        lines = ['cd ~/ros2_humble_ws', 'source /opt/ros/humble/setup.bash',
                 'source install/setup.bash',
                 'export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1',
                 'ros2 launch cooperative_transport_bringup compliance_z_round_trip.launch.py '+chr(92),
                 f"  speed_m_s:={best['speed_mm_s']/1000:g} z_return_speed_m_s:={best['return_speed_mm_s']/1000:g} "+chr(92),
                 f"  z_mass_kg:={best['mass_kg']:g} z_damping_ns_m:={best['damping_ns_m']:g} "+chr(92),
                 f"  z_acceleration_m_s2:={best['reference_acceleration_mm_s2']/1000:g} "+chr(92),
                 f"  z_max_speed_m_s:={best['recovery_speed_m_s']:g} z_force_rate_limit_n_s:={best['force_rate_limit_N_s']:g} "+chr(92),
                 f"  z_force_direction_confirmation:={str(best['local_direction_confirmation']).lower()}"]
        command = '<h2>実行コマンド：今回の全往復合格条件</h2><pre>'+html.escape('\n'.join(lines))+'</pre>'
        baseline=next((s for s,_ in reviews if s['passed'] and s['offline_analysis_passed']
            and s['displacement_xyz_m']==[0.,0.,.25]
            and not Path(s['case']).is_relative_to(args.output.resolve())),None)
        measured=(f"<p>リーダー250 mm上昇・下降を既存10 mm許容で完了。最大実測3D変位差 {best['max_measured_3D_difference_mm']:.3f} mm、"
            f"終了時のフォロワーZ残差 {best['final_world_Z_displacements_mm']['follower']:.3f} mm。"
            "完全に初期高さへ一致したという意味ではありません。全有効搬送行で4指の接触を確認しています。</p>")
        if baseline:
            reduction=100*(1-best['motion_duration_sim_s']/baseline['motion_duration_sim_s'])
            measured+=(f"<p>搬送区間の所要時間：従来 {baseline['motion_duration_sim_s']:.3f} → 今回 {best['motion_duration_sim_s']:.3f} 秒（シミュレーション時刻、{reduction:.1f}%短縮）。"
                f"実時間は {baseline['motion_duration_wall_s']:.1f} → {best['motion_duration_wall_s']:.1f} 秒。準備・保存・GUI確認待ちは含めません。実時間は実行時の計算負荷にも依存します。</p>")
        command=measured+command+('<p>今回の全往復合格は1試行です。最大差の10 mm上限までの余裕は'
            f"{10-best['max_measured_3D_difference_mm']:.3f} mmで小さく、反復再現性は未確認です。標準1.2 mm/s・応答整形無効を維持します。新しい方式と既存設定の比較を残し、最高速度や重力因果の確定は主張しません。</p>")
    records = ''.join(f'<li><a href="{name}">{name}</a></li>' for name in
        ('implementation_review.md', 'changed_files.json', 'changes.diff', 'protected_current.json', 'readonly_graph.json', 'gravity_audit.json', 'body_force_audit.json', 'final_tests.log', 'experiment_plan.json')
        if (args.output/name).exists())
    refused = []
    for path in sorted(args.output.glob('*/trial/result.json')):
        value = json.loads(path.read_text())
        if str(value.get('error', '')).startswith('native grasp refused; support retained'):
            link = os.path.relpath(path, args.output)
            refused.append(f'<li><a href="{html.escape(link)}">{html.escape(path.parent.parent.name)}</a>：把持準備で中止。支持台を保持し、搬送制御は未実行。</li>')
    (args.output/'index.html').write_text(text+''.join(rows)+'</table><p><a href="summary.json">Measured JSON</a></p>'
        +command+'<h2>実装・検証記録</h2><ul>'+records+'</ul>'
        +'<p>台車の減速を改善しました。余裕回復時点で減速を始め、未回復でも自身の残り移動距離が停止距離と応答待ち距離に近づけば減速を継続します。減速中の再加速による微小移動を防ぎ、アームの追従は継続します。余裕が回復しない場合の既存タイムアウト・停止判定は維持します。閾値・確認時間・20 mm移動上限は変更しません。既存X方向の実機構・制御ソースは変更していません。今回のX方向Gazebo再試験、重力単独の介入実験、実機での検証は未実施です。</p>'
        +'<h2>準備段階で中止</h2><ul>'+''.join(refused)+'</ul>'
        +''.join(figures)+'</html>')


if __name__ == '__main__':
    main()
