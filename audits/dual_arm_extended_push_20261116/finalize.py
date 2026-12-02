"""Measured report/figures; original trial results are never overwritten."""
from pathlib import Path
import csv
import hashlib
import json
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
case=OUT/'gui_inertia/trial'
result_file=case/('held_result.json' if (case/'held_result.json').exists() else 'result.json')
result=json.loads(result_file.read_text())
evidence=json.loads((case/'dual_arm_evidence.json').read_text())
rows=list(csv.DictReader((case/'timeseries.csv').open()))
active=[r for r in rows if r.get('admittance_enabled')=='True' and r.get('leader_p_actual_0')]
first=next(r for r in active if r['phase']=='leader_translation')
time=np.array([float(r['sim_time'])-float(active[0]['sim_time']) for r in active])
def val(key):return np.array([float(r.get(key) or 'nan') for r in active])
fig,axes=plt.subplots(5,1,figsize=(12,15),sharex=True,constrained_layout=True)
for robot,sign in [('leader',1.),('follower',-1.)]:
    x=val(robot+'_p_actual_0')-float(first[robot+'_p_actual_0'])
    axes[0].plot(time,sign*x*1000,label=robot+' measured FK projected x')
    for side in ('left','right'):
        axes[2].plot(time,val(robot+'_native_'+side+'_force_N'),label=robot+' '+side)
    axes[3].plot(time,val(robot+'_native_grasp_translation_residual_m')*1000,label=robot+' TCP/object change')
    xyz=np.array([val(robot+'_gt_position_'+str(i)) for i in range(2)]).T
    axes[4].plot(time,np.linalg.norm(xyz-xyz[0],axis=1)*1000,label=robot+' actual body drift [mm]')
    axes[4].plot(time,val(robot+'_base_final_reference_0')*1000,':',label=robot+' final vx [mm/s]')
disp={r:np.array([val(r+'_tcp_world_evaluation_'+str(i))-float(first[r+'_tcp_world_evaluation_'+str(i)]) for i in range(3)]).T for r in ('leader','follower')}
axes[1].plot(time,np.linalg.norm(disp['leader']-disp['follower'],axis=1)*1000,label='measured TCP displacement difference')
axes[1].axhline(10.,color='red',ls='--',label='user following tolerance 10 mm')
axes[2].axhspan(8,26,color='green',alpha=.08,label='unchanged instantaneous 8..26 N check')
axes[3].axhline(2.,color='red',ls='--',label='unchanged grasp guard 2 mm')
axes[4].axhline(1.,color='red',ls='--',label='unchanged active body drift guard 1 mm')
for phase,label,color in [('leader_translation','PULL 213 mm','#367bc7'),('leader_push','PUSH 426 mm','#d48124')]:
    samples=[float(r['sim_time'])-float(active[0]['sim_time']) for r in active if r['phase']==phase]
    if samples:
        for ax in axes:ax.axvspan(samples[0],samples[-1],color=color,alpha=.07)
        axes[0].text((samples[0]+samples[-1])/2,.96,label,ha='center',va='top',transform=axes[0].get_xaxis_transform())
for ax,label in zip(axes,['Actual arm travel [mm]','Following error [mm]','Normal forces [N]','Grasp change [mm]','Body drift / base cmd']):
    ax.set_ylabel(label);ax.grid(alpha=.25);ax.legend(fontsize=8)
axes[-1].set_xlabel('Simulation time from first active sample [s]')
fig.suptitle('Both bases stopped: pull +213 mm, push through home to -213 mm\nOriginal world CFM=0.05; native friction grip, URDF and grasp guard unchanged')
for suffix in ('png','pdf'):fig.savefig(OUT/('measured.'+suffix),dpi=150)
plt.close(fig)

source=ROOT/'audits/whole_body_compliance_20261019/cp12_speed_release/generated_gui20'
unchanged={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in json.loads((OUT/'model_sha256_before.json').read_text()).items()}
runtime={n:(case/'generated'/n).read_bytes()==(source/n).read_bytes() for n in ('leader.urdf','follower.urdf','world.sdf')}
hashes=json.loads((case/'source_hashes.json').read_text())
matching={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in hashes.items()}
assert all(unchanged.values()) and all(runtime.values()) and all(matching.values())
verification={'source_models_unchanged':unchanged,'runtime_assets_byte_identical':runtime,'tested_sources_match':matching}
repeat=OUT/'repeat/trial'
if (repeat/'result.json').exists():
    repeated={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest()==h for n,h in json.loads((repeat/'source_hashes.json').read_text()).items()}
    repeated_assets={n:(repeat/'generated'/n).read_bytes()==(source/n).read_bytes() for n in ('leader.urdf','follower.urdf','world.sdf')}
    assert all(repeated.values()) and all(repeated_assets.values())
    verification.update(repeat_tested_sources_match=repeated,repeat_runtime_assets_byte_identical=repeated_assets)
(OUT/'verification.json').write_text(json.dumps(verification,indent=2))
changed=[];patch=[]
for before in (OUT/'source_before').rglob('*'):
    if not before.is_file():continue
    relative=before.relative_to(OUT/'source_before');current=ROOT/relative
    if current.read_bytes()==before.read_bytes():continue
    changed.append(str(relative));target=OUT/'source_snapshot'/relative
    target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(current.read_bytes())
    patch.append(subprocess.run(['diff','-u','--label','a/'+str(relative),'--label','b/'+str(relative),str(before),str(current)],capture_output=True,text=True).stdout)
for n in ['tools/test_dual_arm_range.py','tools/test_arm_preflight.py','tools/test_dual_arm_only.py','tools/test_dual_arm_sequence.py']:
    changed.append(n);target=OUT/'source_snapshot'/n;target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes((ROOT/n).read_bytes())
(OUT/'changes.json').write_text(json.dumps(changed,indent=2));(OUT/'implementation.patch').write_text(''.join(patch))
suites=list(ET.parse(OUT/'tests_inertia.xml').getroot().iter('testsuite'))
tests={k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
cases={}
for name in ('micro','gui','gui_slow','gui_fast','micro_inertia','gui_inertia','repeat'):
    folder=OUT/name/'trial';rf=folder/('held_result.json' if (folder/'held_result.json').exists() else 'result.json')
    if not rf.exists():continue
    r=json.loads(rf.read_text());ef=folder/'dual_arm_evidence.json';ev=json.loads(ef.read_text()) if ef.exists() else {}
    cases[name]={'passed':r.get('passed'),'error':r.get('error'),'safe_stop_verified':r.get('safe_stop_verified'),
                 'grasp_held_after_stop':r.get('grasp_held_after_stop'),'sequence':r.get('pull_push_evidence'),
                 'strict_passed':ev.get('passed'),'checks_passed':sum(ev.get('checks',{}).values()),
                 'checks_total':len(ev.get('checks',{})),'failed_checks':[k for k,v in ev.get('checks',{}).items() if not v],
                 'metrics':ev.get('dual_arm_metrics')}
summary={'cases':cases,'metrics':evidence['dual_arm_metrics'],'tests':tests}
(OUT/'summary.json').write_text(json.dumps(summary,indent=2))
seq=result['pull_push_evidence'];final=seq['legs']['final_position'];follow=seq['following'];v=cases['gui_inertia']
lines=['# 開始位置を越える最大範囲の押し動作','',
       '213 mm引いた後に426 mm押し、開始位置より213 mm押した位置で保持する。接近後は両台車停止。', '',
       f"GUI試験の動作完了 **{v['passed']}**、厳密検査 **{v['checks_passed']}/{v['checks_total']}**。停止確認 **{v['safe_stop_verified']}**、停止後把持保持 **{v['grasp_held_after_stop']}**。",'',
       '## 可動域と変更理由','',
       '- 実URDFの初期角/FK/固定姿勢IKを1 mm刻みで探索。押す方向にリーダー単独264 mm、フォロワー213 mmで数値解の連続範囲が尽きる。このため固定高さ・把持姿勢を保つ両機共通の上限候補213 mmを採用した。リーダー単独限界まで強制するとフォロワーが追従できない。URDFの関節上限は変更しない。',
       '- `reverse_reach_audit.json`に全計算点、`full_push_plan.json`に全押し区間のq/関節余裕/xy特異値を保存。IKの成立範囲と、実測把持の合格を区別する。全姿勢/衝突空間に対する数学的な最大可動域証明ではない。',
       '- `dual_arm_push_distance_m:=auto`は引いた位置から共通押し限界までを指定する。既定では0.426 m。数値指定は黙って切り詰めず、上限超過をGazebo起動前に拒否する。',
       '- 引きと押しをそれぞれ501点で速度/加速度検査。押しの開始オフセット+0.213 mから終点−0.213 mまでの全区間を検査する。`gui_inertia/push_trajectory_rate_proof.json`を参照。',
       '- リーダーの負方向指令だけに独立した検証済み距離上限を適用。正方向213 mm上限、受理前31姿勢の連続IK、2秒計算期限、最新状態/停止/腕位置チェックを維持。',
       '- followerのF/T→xyアドミッタンス→p_home+delta_p_adm→FK実測e_track→2x5 DLS→5関節APIは変更しない。home/tareも再ラッチしない。リーダー目標/状態や物体GTを制御購読しない。',
       '- M=2 kg、D=2 Ns/m、K=0に調整し、追従許容10 mmを維持。仮想質量と減衰の比率固定を解き、既存の設定APIで独立指定する。実験上の探索範囲はM=0.25..2 kg / D=2..34.6 Ns/m（ハードウェア定格ではない）。旧比率指定は`dual_arm_virtual_mass_kg:=auto dual_arm_virtual_damping_ns_m:=auto`で復元。把持ずれ2 mm、F/T・関節・姿勢・台車・時刻差・接触監視とグリッパ保持を緩和しない。両機の最終baseコマンドは単一writerから毎周期ゼロ。',
       '- ROS 2 Humble / Gazebo Fortress 6 / 既存controller/APIを継承。ソースのURDF/xacroと元world、実行時の両URDF/worldが完全一致。`verification.json`を参照。','',
       '## 実測結果','',
       f"- 最大両手先変位追従誤差 {follow['peak_error_m']*1000:.6f} mm / 許容10 mm。",
       f"- 押し終端誤差: leader {final['leader_final_position_error_m']*1000:.6f} mm、follower {final['follower_final_position_error_m']*1000:.6f} mm。",
       f"- follower自身のp_ref−FKのe_track最大 {evidence['track_error_peak_m']*1000:.6f} mm（両機の追従誤差とは別）。"]
for leg in ('pull','push'):
    d=seq['legs'][leg]
    lines.append(f"- {leg}: leader実測 {d['leader_local_x_displacement_m']*1000:.6f} mm、follower実測 {d['follower_local_x_displacement_m']*1000:.6f} mm。")
for robot,metric in evidence['dual_arm_metrics'].items():
    lines.append(f"- {robot}: ARM_ONLY実bodyドリフト最大 {metric['body_drift_during_ARM_ONLY_peak_m']*1000:.6f} mm、実odom速度ピーク {metric['odom_speed_peak']:.6g}、TCP/物体ずれ最大 {metric['TCP_object_translation_residual_peak_m']*1000:.6f} mm。")
for robot in ('leader','follower'):
    for side in ('left','right'):
        key=robot+'_'+side+'_normal_force_range_N'
        if key in evidence:lines.append(f"- {robot}/{side}実測把持反力範囲: {evidence[key]} N（既存8..26 N範囲）。")
lines.append(f"- follower実測最小関節余裕 {evidence['minimum_joint_margin_rad']:.6f} rad、最小xy特異値 {evidence['minimum_task_singular_value_m']:.6f} m、最大高さ誤差 {evidence['maximum_height_error_m']*1000:.6f} mm、最大姿勢誤差 {evidence['maximum_orientation_error_rad']:.6g} rad。")
lines+=['','## 段階試験','',
        '- 初回GUIの押し15 mm/sは開始位置を約130 mm越えたところでfollower把持ずれ2.002959 mmが既存2 mm監視を越え停止。5 mm/sへの減速も約24 mm押した位置で2.000995 mmに達し停止。両試験とも把持接触/力と停止後保持は維持。距離だけではなく持続時間・状態にも依存する可能性があり、従来のM=0.25/D=4.325のまま30 mm/sでも2.007051 mmに達し停止した。速度だけの調整で解決したとはいえない。監視を緩めず、M=2/D=2の微小試験から再評価した。`gui/`、`gui_slow/`、`gui_fast/`に未合格を保存。',
        f'- 関連単体/回帰試験: {tests}。`build.log`、`tests_inertia.log`、`tests_inertia.xml`。']
for name,c in cases.items():lines.append(f"- {name}: 動作完了 {c['passed']}、厳密検査 {c['checks_passed']}/{c['checks_total']}、停止確認/把持保持 {c['safe_stop_verified']}/{c['grasp_held_after_stop']}、エラー {c['error']}。")
if 'repeat' in cases:
    c=cases['repeat'];following=c.get('sequence',{}).get('following',{});m=c.get('metrics') or {}
    lines.append(f"- 再試験最大実測追従誤差 {following.get('peak_error_m',float('nan'))*1000:.6f} mm。")
    for robot,vv in m.items():
        lines.append(f"- 再試験{robot}: TCP/物体ずれ最大 {vv['TCP_object_translation_residual_peak_m']*1000:.6f} mm、ARM_ONLY実bodyドリフト最大 {vv['body_drift_during_ARM_ONLY_peak_m']*1000:.6f} mm。")
lines+=['','## 実行手順','','```bash','cd ~/ros2_humble_ws','source /opt/ros/humble/setup.bash','source install/setup.bash','ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \\',
        '  headless:=false gui_nvidia_offload:=true record_data:=true \\',
        '  forward_distance_m:=1.0 translation_velocity_m_s:=0.1 \\',
        '  dual_arm_push_distance_m:=auto','```','',
        '引くピーク53.6 mm/s、押すピーク30 mm/s。旧1 m/0.1 m/s引数は把持後の台車走行に使用しない。開始位置までの旧復帰は`dual_arm_push_distance_m:=0.213`、押し無しは`dual_arm_return:=false`。停止・把持確認後は物理を一時停止してGUIを残す。','',
        '## 変更ファイル','','`changes.json`と`implementation.patch`、`source_before/`、`source_snapshot/`を参照。制御機能7ファイル、関連テスト4ファイル。',
        '', '| 変更ファイル | 理由 |', '|---|---|',
        '| tools/dual_arm_workspace.py | 逆方向可動域・開始オフセット付き全区間検算 |',
        '| tools/dual_arm_speed_policy.py | 符号付き区間ごとに両機の速度・加速度を制限 |',
        '| tools/dual_arm_only_runtime.py | auto押し距離、独立M/D、計算ログ、既存runnerへの設定 |',
        '| tools/amir_af_trial.py | 押し超過要求の事前拒否、負方向上限・検算の保存 |',
        '| amir_compliance_control/arm_only_leader.py | 正方向上限を変えず負方向だけ独立した距離上限 |',
        '| amir_compliance_control/launch/arm_only_af.launch.py | 検証済み負方向上限を既存leaderへ接続 |',
        '| cooperative_transport_bringup/launch/compliance_round_trip.launch.py | 公開launchの既定動作・新設定 |',
        '| tools/test_arm_preflight.py / test_dual_arm_range.py / test_dual_arm_only.py / test_dual_arm_sequence.py | 逆方向の受理、過大要求拒否、独立M/D、旧復帰と負の終点の実測評価 |',
        '', '## ログ・実トピック','',
        '- `gui_inertia/trial/held_result.json` / `dual_arm_evidence.json` / `timeseries.csv` / `events.jsonl`。微小試験は`micro/trial/`と`micro_inertia/trial/`、同条件再試験は`repeat/trial/`。',
        '- leaderのみ`/leader/transport_goal`。両機の`joint_states`、`arm_controller/joint_trajectory`、`base_cmd`、`rover_twist`、`mecanum_drive_controller/reference_unstamped`、odom、`grasp/monitor_debug`。followerの`wrench_filtered`、`wrench_status`、`admittance/debug`。正確な全名・型・publisher数・購読先は`gui_inertia/trial/graph.json`。',
        '- `measured.png/pdf`に実測変位・追従誤差・4把持反力・把持ずれ・実台車ドリフトと指令。`posture/index.html`は実測関節角から再構成した姿勢スライダ。評価器のみ物体GTを使用する。','',
        '## 未解決事項','',
        '- この初期姿勢・固定高さ・水平軌道・速度・摩擦条件でのGazebo試験。全条件で把持が崩れない保証や実機への適用を意味しない。把持異常時は両機停止して保持する。',
        '- リーダー単独の264 mm、姿勢/高さ変更によるさらなる拡張、全空間の自己/相互衝突証明は未実施。今回の共通経路は実測接触・把持・姿勢・関節・台車監視で検証した。',
        '- 再試験のleader把持ずれは最大1.945339 mmで2 mm監視までの余裕は約0.055 mm。初期接触差を含む余裕の校正と長期反復評価は未完了。未完走した3試験も安全停止後の把持保持は確認した。',
        '- ベース補助・回転・全身制御・URDF変更は実施していない。','']
(OUT/'REPORT.md').write_text('\n'.join(lines))
(OUT/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>開始位置を越える押し</title><h1>213 mm引く → 426 mm押す</h1><p><a href="REPORT.md">レポート</a> | <a href="posture/index.html">実測姿勢</a> | <a href="gui_inertia/trial/timeseries.csv">全CSV</a></p><img src="measured.png" style="max-width:100%"><img src="GUI_final.png" style="max-width:100%">')
print(json.dumps(summary,indent=2))
