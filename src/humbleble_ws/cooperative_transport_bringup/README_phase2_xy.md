# Phase 2：リーダー台車＋アーム、フォロワーはアームのみ

`phase:=2 arm_only_trial:=dual_arm_xy`で明示選択する。`phase:=1`と従来のX往復は変更しない。`enable_base_assist:=false`はフォロワー台車の停止を意味する。Phase 3は有効にしない。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amir_compliance_control cooperative_transport_bringup
source install/setup.bash

ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  phase:=2 arm_only_trial:=dual_arm_xy enable_base_assist:=false \
  arm_xy_world_x_m:=0.020 arm_xy_world_y_m:=0.0 \
  leader_base_world_x_m:=0.010 leader_base_world_y_m:=0.0 \
  arm_xy_speed_m_s:=0.003 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

把持前に未把持の台車±X/±Y各10 mmと、手先のアームのみ／補償あり／補償なしの比較試験を行う。比較時の台車移動は最大5 mm、把持した状態で補償なし試験は実行しない。検証用publisherはすべて破棄してから従来の物理接近・摩擦把持・tareへ移行する。準備中の台車移動と搬送中の停止を区別する。

手先の単一world変位目標は20 mm、リーダー台車は10 mm、リーダーアームは残りを担う。台車10 mmを手先20 mmへ重ねて30 mmにする指令ではない。自機odomの変位で手先位置目標を現在のbase座標へ変換し、目標手先速度から実測台車速度を差し引く。実測速度は8 Hzの一次LPFを通し、微小ヨーのレバーアーム項も補償する。新しいGT購読はリーダーにもフォロワーにも追加しない。未把持の事前odom校正と実行中の評価・共通停止監視には独立した記録器のGTを使用する。

`/leader/base_cmd`と`/leader/arm_joint_cmd`のwriterは既存の`/leader/leader_trajectory_node`一つ。リーダーの実行ファイルだけ`leader_xy_split`へ切り替える。フォロワーは既存`follower_arm_only`のままで、局所F/T・関節・odom以外の追従目標を受け取らない。最終指令は既存safety gate／actuator interlock／rover relayとJTC位置trajectory APIを通す。

出力先はlaunchログに表示する。終了時は両機の安全停止と把持保持を検証し、既定ではGUIの物理を一時停止してレビューできる状態にする。

```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 \
  tools/amir_phase2_xy_report.py --case <出力先>/trial
```

`phase2_index.html`、`phase2_evidence.json`、`timeseries.csv`、`phase2_unloaded.csv`、`phase2_compensation.png/pdf`、`xy_measured.png/pdf`、`xy_safety.png/pdf`を生成する。GUI保持中は`held_result.json`、終了済みは`result.json`を評価する。

実測合否・失敗例・可動域制約は`audits/arm_xy_phase2_20261117/REPORT.md`を参照。Yは現行5関節と把持姿勢のyaw余裕内の微小動作に限定する。台車の指令速度上限5 mm/sは実機定格ではなく、未把持の計測範囲とシミュレーション試験の上限。位置追従・終点・把持ずれは10 mm。指反力8～26 N、姿勢0.01 rad、関節限界、停止指定のフォロワー台車ドリフト1 mm等の安全判定は維持する。

GUIで合格したXY補償ベンチ試験は次の設定。リーダー台車のY成分は手先Y成分と逆方向で、アームがその分も補償する。通常の同方向Y台車移動は追従率不足のため未達として報告する。X単独、Y逆分担、XYの実測判定はそれぞれ106/106、113/113、116/116。

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  phase:=2 arm_only_trial:=dual_arm_xy enable_base_assist:=false \
  arm_xy_world_x_m:=0.030 arm_xy_world_y_m:=0.002 \
  leader_base_world_x_m:=0.020 leader_base_world_y_m:=-0.00075 \
  arm_xy_speed_m_s:=0.003 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

5 mm/s要求のX試験は瞬間的な指反力下限未達で未合格。合格済みの運転要求は3 mm/s。現行URDFとフォロワーの制御ゲインは変更していない。


## 2026-11-18：把持前テストの時刻処理修正

`Phase 2 unloaded dt` で搬送前に終了する問題を修正した。独立したDDSの関節・odom・clockの受信順が一時的にずれた場合、台車へゼロを送りながら受信を待つ間は、未把持比較の目標軌道時刻も停止する。復帰時に待機時間分の目標を飛ばさない。連続した正常更新間の50 ms監視、状態の50 ms上限、150 ms受信待ち上限、既存の搬送中安全監視は維持する。

未把持比較の合格には、往路6比較だけでなく、台車4計測＋往路6比較＋復帰6区間の全16区間、および最後の台車停止確認を必要とする。`phase2_unloaded.json` に各区間の待機回数・待機中の軌道停止時間・最大正常更新間隔を保存する。

起動コマンドと引数は上記のまま使用できる。最初にサーボ応答計測・未把持比較・接近・把持・tareを行ってから、本搬送を開始する。GUI表示直後の小さい動きは事前計測であり、搬送の完了ではない。終了後は既定の `keep_gui_open:=true gui_review_mode:=paused` で停止・把持保持を検証してからGUIを一時停止表示する。

修正・試験記録: `audits/phase2_repair_20261118/`。


Phase 2の仮想質量の既定値は、2026-11-18のGUI比較で合格した **0.5 kg**。同じ起動コマンドで選択される。Phase 1および既存X往復の既定値2 kgは維持し、実物体・URDFの質量や関節上限は変更しない。明示指定 `dual_arm_virtual_mass_kg:=2.0` により従来値の比較も可能だが、今回の2 kg再試験はY移動率不足で未合格だった。仮想減衰2 N s/mと全安全判定は変更していない。合否は実測CSVで確認する。


## 2026-11-20: 位置追従許容差を10 mmへ統一

現在のdual-arm X/XY（Phase 1〜3）は `dual_arm_follow_tolerance_m:=0.01` を共通値として、リーダー・フォロワー手先の位置追従、高さ、台車経路、終点、物体との把持点相対位置、評価時の横ずれに適用します。10 mm以下を許容し、超過時に停止します。関節限界、可操作度、アーム可動域、ベース支援のヒステリシス、停止指定台車のドリフト、姿勢、接触・反力、欠測・時刻監視は独立の安全条件です。URDFと50 Hzは変更しません。過去の試験値・合否は当時の閾値のまま保存します。変更は次回起動から適用され、実行中のプロセスへは反映しません。
