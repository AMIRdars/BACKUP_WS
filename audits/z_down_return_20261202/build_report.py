"""Evidence-linked report of the native lower/return implementation."""
import hashlib
import html
import json
from pathlib import Path
import difflib

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]


def main():
    trial=OUT/'full376/trial'
    result=json.loads((trial/'result.json').read_text())
    summary=json.loads((trial/'z_plot_summary.json').read_text())
    evidence=result.get('z_motion_evidence',{})
    changed={};diff=[]
    for before in sorted((OUT/'before').rglob('*.py')):
        path=before.relative_to(OUT/'before');after=ROOT/path
        if not after.exists() or before.read_bytes()==after.read_bytes():continue
        changed[str(path)]={'before_sha256':hashlib.sha256(before.read_bytes()).hexdigest(),
            'after_sha256':hashlib.sha256(after.read_bytes()).hexdigest(),
            'reason':'explicit lower/return mode; old up/down defaults preserved'}
        diff.extend(difflib.unified_diff(before.read_text().splitlines(True),after.read_text().splitlines(True),
            fromfile='before/'+str(path),tofile='after/'+str(path)))
    (OUT/'intentional_changes.json').write_text(json.dumps(changed,indent=2))
    (OUT/'implementation.diff').write_text(''.join(diff))
    old=json.loads((ROOT/'audits/z_trial_20261130_230018_eed7e500/trial/source_hashes.json').read_text())
    comparison={name:(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==value)
                for name,value in old.items() if (ROOT/name).exists()}
    (OUT/'previous_source_comparison.json').write_text(json.dumps(comparison,indent=2))
    geom=json.loads((OUT/'downward_geometry_check.json').read_text())
    distance=abs(result['z_experiment']['displacement_xyz_m'][2])
    proof=result['z_experiment']['downward_preflight']
    command='''cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \\
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true'''
    metrics={
        'runtime_passed':result['passed'],'independent_log_analysis_passed':summary['analysis_passed'],
        'selected_downward_goal_m':distance,
        'measured_Z_range_m':summary['measured_Z_range_m'],
        'end_displacement_m':summary['end_displacement_m'],
        'max_3D_following_difference_m':summary['following_difference_peak_m'],
        'base_assist_observed':summary.get('base_assist_observed'),
        'follower_base_command_peak_m_s':summary['follower_base_command_peak_m_s'],
        'follower_measured_base_travel_peak_m':summary.get('measured_base_travel_peak_m'),
        'safe_stop_verified':result.get('safe_stop_verified'),
        'grasp_held_after_stop':result.get('grasp_held_after_stop'),
        'gripper_hold_verified':result.get('gripper_hold_verified'),
        'runtime_error':result.get('error'),
        'remaining_owned_pids':result.get('remaining_owned_pids'),
    }
    (OUT/'summary.json').write_text(json.dumps(metrics,indent=2))
    additions=['tools/z_downward_plan.py','tools/test_z_downward_round_trip.py',
        'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_z_lower_return.launch.py']
    source_list=sorted(set(changed)|set(additions))
    text=f'''<!doctype html><html lang="ja"><meta charset="utf-8"><title>AMIR Z下降→復帰</title>
<style>body{{font:16px/1.7 sans-serif;max-width:1200px;margin:30px auto;padding:18px;color:#203147}}pre{{padding:18px;background:#edf3f8;white-space:pre-wrap}}img{{max-width:100%}}table{{border-collapse:collapse}}td,th{{padding:8px;border:1px solid #ccd}}a{{color:#12679a}}.note{{background:#fff1d8;padding:16px}}</style>
<h1>把持物体を下降し、初期高さへ戻す</h1>
<p>初期把持・静止平衡ラッチ → 下向き376 mm → 保持 → 上向き376 mm → 初期高さで保持 → 両機停止・把持保持。<b>Gazebo実行判定：{result['passed']} / 保存ログ解析：{summary['analysis_passed']}</b>。</p>
<div class="note">今回は従来の上下追従試験（既存0.5 kg物体・既存摩擦把持）への追加です。別途作成した1 kg独立ワールドの未校正把持を動かす実装ではありません。URDFの関節上限・速度上限・寸法は変更していません。</div>
<h2>実行コマンド</h2><pre>{html.escape(command)}</pre>
<p>既定の<code>z_distance_m:=auto</code>で、現在のネイティブモデルから下降量を計算します。<code>z_distance_m:=0.005</code>で5 mm微動確認もできます。指定値が事前計算の下降上限を超える場合は起動前に拒否します。既存<code>compliance_z_round_trip.launch.py</code>は従来の上昇→下降を維持します。正常終了・保存後のGUI確認は既存の30秒です。</p>
<h2>下降終点の決め方</h2>
<p>両機の実URDF、現在の初期関節値、姿勢保持IK、XYZヤコビアンの特異点・関節余裕判定を使い、1 mm刻みで下方の連続枝を探索。両機の最後の成立点は約396 mm。そこから20 mm（追従許容10 mm＋可動余裕探索の5 mm＋追加5 mm）を残し、376 mmを選択します。機械端へ押し当てる動作ではありません。これは現在の姿勢保持経路の保守的な上限で、全姿勢・台車配置に対する大域最大値ではありません。</p>
<pre>{html.escape(json.dumps(proof,ensure_ascii=False,indent=2))}</pre>
<p>実衝突形状の10 mm刻み＋終点の監査では、新たなアーム対シャーシAABB重なりなし。非シャーシ形状の最下点は{min(r['lowest_non_chassis_collision_z_m'] for r in geom['rows'])*1000:.2f} mmでした。既存取付部の重なりは初期値として除外。厳密な三角形同士・全自己衝突の証明ではありません。<a href="downward_geometry_check.json">形状監査</a>。</p>
<h2>制御と保護</h2>
<p>リーダーだけへ負のZ目標と復帰の正のZ目標を送ります。両区間とも五次の速度ランプ＋等速＋減速を用い、既存の関節速度・加速度とIK事前確認を維持。既定リーダー速度は1.2 mm/s、フォロワ上限2 mm/s、M=2 kg、D=5 Ns/m、Kz=0です。</p>
<p>フォロワは自身のF/T、関節/FK、odomだけで追従し、リーダーの目標・高さ・物体GTを受け取りません。固定Fz基準とp_homeは反転時にも再ラッチしません。下方への積分範囲は、自機FKと姿勢を保持した局所IK可動余裕から毎回制限します。初期位置より上は既存30 mm制限を保持。台車補助は従来の15/20 mmヒステリシス、1 mm/s、総移動上限20 mmを維持し、必要な場合だけ起動可能です。</p>
<p>上下両区間で10 mmの実測3D変位差、把持ずれ、F/T/センサ時刻、関節・特異点、姿勢・物体傾き、台車ドリフトを監視。下降モードには実SDF物体寸法と評価GT姿勢から計算する最低点50 mmの床余裕停止も追加しました。評価データは共通停止用で、フォロワへの追従指令には使用しません。ARM_BASE/WHOLE_BODYの追加writerは作っていません。</p>
<h2>実測結果</h2><pre>{html.escape(json.dumps(metrics,ensure_ascii=False,indent=2))}</pre>
<p><a href="full376/trial/z_index.html">全グラフと独立ログ解析</a> / <a href="full376/trial/z_selected_timeseries.csv">選択CSV</a> / <a href="full376/trial/z_motion_evidence.json">実測往復判定</a> / <a href="full376_launch.log">実行ログ</a> / <a href="full376/trial/result.json">元結果</a></p>
<p>今回、下降終点付近でフォロワ台車の補助が実際に発生しました。実測移動量は約3.72 mm、起動前のアーム追従・低余裕での起動・20 mm超への余裕回復・停止を全て確認。台車補助中の手先XY保持偏差は約0.56 mmでした。</p>
<img src="full376/trial/z_measured.png" alt="Measured Z displacement, force and margin"><img src="full376/trial/z_direction_response.png" alt="Force, velocity and following error">
<p>下記は復帰時に撮影したGazebo画像です。最低位置を撮影した画像ではありません。</p><img src="full376/return_gui.png" alt="Gazebo during upward return"><p><a href="full376/return_gui_status.json">撮影時の進捗</a></p>
<h2>試験・回帰</h2><ul><li>初回5 mm下降→復帰：実行・把持保持・共通停止は合格。解析時に新しい復帰phaseが時刻整合の集計対象から漏れる不整合を検出しました。raw CSVは保存したまま、新phaseも同じ整合窓へ追加し、376 mmの実試験で再検証しました。<a href="micro/trial/z_index.html">初回結果（解析不合格を保持）</a>。</li><li>Z関連263件合格：負方向の明示許可、上下IK事前確認、復帰の符号・速度、初期高さへの実測復帰、基準力不変、10 mm一過性偏差、床最低点、既存上昇→下降の回帰を確認。<a href="all_z_tests.log">ログ</a>。</li><li>既存Strict ARM_ONLY・F/Tパイプライン59件合格。<a href="xy_regression_tests.log">ログ</a>。既存XYの全距離Gazebo搬送は今回再実行していません。</li></ul>
<h2>変更ファイル</h2><ul>{''.join('<li>'+html.escape(p)+'</li>' for p in source_list)}</ul>
<p>launchは下降→復帰用の設定を追加。runtime/planは符号と自動下降量を検証。leaderは最初の下降と復帰上昇で速度設定を正しく選択。followerの追加許可は既定false。計測・判定・HTMLは両区間を含めるよう拡張しました。<a href="implementation.diff">変更差分</a> / <a href="intentional_changes.json">変更前後SHA256</a> / <a href="previous_source_comparison.json">前回試験ソースとの比較</a>。</p>
<h2>残る範囲</h2><p>この初期姿勢・物体・速度でのGazebo試験結果です。別の物体質量/寸法・摩擦係数・初期姿勢・高速度への一般化は未検証。全自己衝突や大域IK最大可動域は未証明。今回台車補助が発生しなければ、その下降時の実補助性能は合格として数えません。異常時は無理に帰還させず、既存の両機停止・把持保持を優先します。</p></html>'''
    (OUT/'index.html').write_text(text)
    print(OUT/'index.html')


if __name__=='__main__':main()
