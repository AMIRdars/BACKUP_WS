# 開始位置を越える最大範囲の押し動作

213 mm引いた後に426 mm押し、開始位置より213 mm押した位置で保持する。接近後は両台車停止。

GUI試験の動作完了 **True**、厳密検査 **86/86**。停止確認 **True**、停止後把持保持 **True**。

## 可動域と変更理由

- 実URDFの初期角/FK/固定姿勢IKを1 mm刻みで探索。押す方向にリーダー単独264 mm、フォロワー213 mmで数値解の連続範囲が尽きる。このため固定高さ・把持姿勢を保つ両機共通の上限候補213 mmを採用した。リーダー単独限界まで強制するとフォロワーが追従できない。URDFの関節上限は変更しない。
- `reverse_reach_audit.json`に全計算点、`full_push_plan.json`に全押し区間のq/関節余裕/xy特異値を保存。IKの成立範囲と、実測把持の合格を区別する。全姿勢/衝突空間に対する数学的な最大可動域証明ではない。
- `dual_arm_push_distance_m:=auto`は引いた位置から共通押し限界までを指定する。既定では0.426 m。数値指定は黙って切り詰めず、上限超過をGazebo起動前に拒否する。
- 引きと押しをそれぞれ501点で速度/加速度検査。押しの開始オフセット+0.213 mから終点−0.213 mまでの全区間を検査する。`gui_inertia/push_trajectory_rate_proof.json`を参照。
- リーダーの負方向指令だけに独立した検証済み距離上限を適用。正方向213 mm上限、受理前31姿勢の連続IK、2秒計算期限、最新状態/停止/腕位置チェックを維持。
- followerのF/T→xyアドミッタンス→p_home+delta_p_adm→FK実測e_track→2x5 DLS→5関節APIは変更しない。home/tareも再ラッチしない。リーダー目標/状態や物体GTを制御購読しない。
- M=2 kg、D=2 Ns/m、K=0に調整し、追従許容10 mmを維持。仮想質量と減衰の比率固定を解き、既存の設定APIで独立指定する。実験上の探索範囲はM=0.25..2 kg / D=2..34.6 Ns/m（ハードウェア定格ではない）。旧比率指定は`dual_arm_virtual_mass_kg:=auto dual_arm_virtual_damping_ns_m:=auto`で復元。把持ずれ2 mm、F/T・関節・姿勢・台車・時刻差・接触監視とグリッパ保持を緩和しない。両機の最終baseコマンドは単一writerから毎周期ゼロ。
- ROS 2 Humble / Gazebo Fortress 6 / 既存controller/APIを継承。ソースのURDF/xacroと元world、実行時の両URDF/worldが完全一致。`verification.json`を参照。

## 実測結果

- 最大両手先変位追従誤差 2.510893 mm / 許容10 mm。
- 押し終端誤差: leader 0.000815 mm、follower 2.232524 mm。
- follower自身のp_ref−FKのe_track最大 0.396427 mm（両機の追従誤差とは別）。
- pull: leader実測 213.000042 mm、follower実測 -212.706123 mm。
- push: leader実測 -425.999239 mm、follower実測 423.518563 mm。
- leader: ARM_ONLY実bodyドリフト最大 0.111072 mm、実odom速度ピーク 2.03243e-11、TCP/物体ずれ最大 1.281831 mm。
- follower: ARM_ONLY実bodyドリフト最大 0.081455 mm、実odom速度ピーク 2.04146e-11、TCP/物体ずれ最大 1.212295 mm。
- leader/left実測把持反力範囲: [13.789100179389441, 18.33441419258424] N（既存8..26 N範囲）。
- leader/right実測把持反力範囲: [16.70024809255045, 21.227695391483536] N（既存8..26 N範囲）。
- follower/left実測把持反力範囲: [13.748273689097463, 18.434582982638105] N（既存8..26 N範囲）。
- follower/right実測把持反力範囲: [16.666743062928727, 21.289241928939095] N（既存8..26 N範囲）。
- follower実測最小関節余裕 0.168545 rad、最小xy特異値 0.243882 m、最大高さ誤差 1.434152 mm、最大姿勢誤差 0.00346124 rad。

## 段階試験

- 初回GUIの押し15 mm/sは開始位置を約130 mm越えたところでfollower把持ずれ2.002959 mmが既存2 mm監視を越え停止。5 mm/sへの減速も約24 mm押した位置で2.000995 mmに達し停止。両試験とも把持接触/力と停止後保持は維持。距離だけではなく持続時間・状態にも依存する可能性があり、従来のM=0.25/D=4.325のまま30 mm/sでも2.007051 mmに達し停止した。速度だけの調整で解決したとはいえない。監視を緩めず、M=2/D=2の微小試験から再評価した。`gui/`、`gui_slow/`、`gui_fast/`に未合格を保存。
- 関連単体/回帰試験: {'tests': 104, 'failures': 0, 'errors': 0, 'skipped': 0}。`build.log`、`tests_inertia.log`、`tests_inertia.xml`。
- micro: 動作完了 True、厳密検査 86/86、停止確認/把持保持 True/True、エラー None。
- gui: 動作完了 False、厳密検査 76/86、停止確認/把持保持 True/True、エラー shared stop: requested stop。
- gui_slow: 動作完了 False、厳密検査 76/86、停止確認/把持保持 True/True、エラー shared stop: requested stop。
- gui_fast: 動作完了 False、厳密検査 72/86、停止確認/把持保持 True/True、エラー shared stop: requested stop。
- micro_inertia: 動作完了 True、厳密検査 86/86、停止確認/把持保持 True/True、エラー None。
- gui_inertia: 動作完了 True、厳密検査 86/86、停止確認/把持保持 True/True、エラー None。
- repeat: 動作完了 True、厳密検査 86/86、停止確認/把持保持 True/True、エラー None。
- 再試験最大実測追従誤差 2.861731 mm。
- 再試験leader: TCP/物体ずれ最大 1.945339 mm、ARM_ONLY実bodyドリフト最大 0.143387 mm。
- 再試験follower: TCP/物体ずれ最大 1.533440 mm、ARM_ONLY実bodyドリフト最大 0.107324 mm。

## 実行手順

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  headless:=false gui_nvidia_offload:=true record_data:=true \
  forward_distance_m:=1.0 translation_velocity_m_s:=0.1 \
  dual_arm_push_distance_m:=auto
```

引くピーク53.6 mm/s、押すピーク30 mm/s。旧1 m/0.1 m/s引数は把持後の台車走行に使用しない。開始位置までの旧復帰は`dual_arm_push_distance_m:=0.213`、押し無しは`dual_arm_return:=false`。停止・把持確認後は物理を一時停止してGUIを残す。

## 変更ファイル

`changes.json`と`implementation.patch`、`source_before/`、`source_snapshot/`を参照。制御機能7ファイル、関連テスト4ファイル。

| 変更ファイル | 理由 |
|---|---|
| tools/dual_arm_workspace.py | 逆方向可動域・開始オフセット付き全区間検算 |
| tools/dual_arm_speed_policy.py | 符号付き区間ごとに両機の速度・加速度を制限 |
| tools/dual_arm_only_runtime.py | auto押し距離、独立M/D、計算ログ、既存runnerへの設定 |
| tools/amir_af_trial.py | 押し超過要求の事前拒否、負方向上限・検算の保存 |
| amir_compliance_control/arm_only_leader.py | 正方向上限を変えず負方向だけ独立した距離上限 |
| amir_compliance_control/launch/arm_only_af.launch.py | 検証済み負方向上限を既存leaderへ接続 |
| cooperative_transport_bringup/launch/compliance_round_trip.launch.py | 公開launchの既定動作・新設定 |
| tools/test_arm_preflight.py / test_dual_arm_range.py / test_dual_arm_only.py / test_dual_arm_sequence.py | 逆方向の受理、過大要求拒否、独立M/D、旧復帰と負の終点の実測評価 |

## ログ・実トピック

- `gui_inertia/trial/held_result.json` / `dual_arm_evidence.json` / `timeseries.csv` / `events.jsonl`。微小試験は`micro/trial/`と`micro_inertia/trial/`、同条件再試験は`repeat/trial/`。
- leaderのみ`/leader/transport_goal`。両機の`joint_states`、`arm_controller/joint_trajectory`、`base_cmd`、`rover_twist`、`mecanum_drive_controller/reference_unstamped`、odom、`grasp/monitor_debug`。followerの`wrench_filtered`、`wrench_status`、`admittance/debug`。正確な全名・型・publisher数・購読先は`gui_inertia/trial/graph.json`。
- `measured.png/pdf`に実測変位・追従誤差・4把持反力・把持ずれ・実台車ドリフトと指令。`posture/index.html`は実測関節角から再構成した姿勢スライダ。評価器のみ物体GTを使用する。

## 未解決事項

- この初期姿勢・固定高さ・水平軌道・速度・摩擦条件でのGazebo試験。全条件で把持が崩れない保証や実機への適用を意味しない。把持異常時は両機停止して保持する。
- リーダー単独の264 mm、姿勢/高さ変更によるさらなる拡張、全空間の自己/相互衝突証明は未実施。今回の共通経路は実測接触・把持・姿勢・関節・台車監視で検証した。
- 再試験のleader把持ずれは最大1.945339 mmで2 mm監視までの余裕は約0.055 mm。初期接触差を含む余裕の校正と長期反復評価は未完了。未完走した3試験も安全停止後の把持保持は確認した。
- ベース補助・回転・全身制御・URDF変更は実施していない。
