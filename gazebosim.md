# AMIR740 Gazebo 実行コマンド集

更新日：2026-12-03。対象：このワークスペースの ROS 2 Humble / Gazebo Fortress。

## 1. 共通の準備

**新しい端末ごとに**次を実行してから、目的のlaunchを一つ選んで起動します。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
```

ソース変更後など、ビルドが必要な場合だけ実行します。Markdownを編集しただけなら不要です。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
colcon build --symlink-install --packages-up-to cooperative_transport_bringup amir_transport_world
source install/setup.bash
```

| 目的 | 使用するlaunch / 選択 |
|---|---|
| 初期高さから下げて戻す | `compliance_z_lower_return.launch.py` |
| 初期高さから上げて戻す | `compliance_z_round_trip.launch.py` |
| 両台車停止・アームだけでX方向に引く→押す | `compliance_round_trip.launch.py` / `arm_only_trial:=dual_arm` |
| 両台車停止・アームだけでXY追従 | 同上 / `phase:=1 arm_only_trial:=dual_arm_xy` |
| リーダー台車も移動・フォロワーはアームのみ | 同上 / `phase:=2 arm_only_trial:=dual_arm_xy` |
| フォロワー台車も補助・Xアーム先行/Y台車主軸 | 同上 / `phase:=3 arm_only_trial:=dual_arm_xy` |
| 3種類の検証環境 | `amir_transport_world validation_world.launch.py` |

「台車停止」は**接近・把持後の搬送中**を指します。準備中には接近や未把持の校正で台車が動きます。フォロワーの追従制御は自身のF/T・関節/FK・odomを使用し、リーダー目標や評価用物体GTを入力にしません。

## 2. 下げる→初期高さに戻す（現在の標準）

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

- `z_distance_m:=auto`：既存モデルのオフライン可動範囲から20 mmの余裕を残します。現在の配置では下降量376 mmです。下降後は初期高さへ戻します。
- 往復の速度要求は既定 **0.0012 m/s = 1.2 mm/s**。1.2 m/sではありません。
- フォロワー台車補助は有効です。Z可動余裕に応じて水平X方向へ動くため、「両台車固定」の試験ではありません。補助速度上限1 mm/s、移動量上限20 mm。
- `preparation_profile:=fast`が既定。モデル・controllerの整合と起動時状態を確認して、適合する未把持校正を再利用します。把持・力基準・homeは毎回取得します。キャッシュ不適合時は通常校正へ戻ります。
- 通常校正での376 mm往復は既存試験で検証済み。2026-12-02の再試験では準備短縮版のGUI付き376 mm往復も合格しました。最大3次元追従差4.22 mm、フォロワー台車実移動最大4.24 mm、停止後の把持保持を確認しています。実時間は約24.9分でした。

### 2.1 小さい下降量で確認する

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  z_distance_m:=0.005 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

### 2.2 未把持校正も毎回実行する

今回のGUI付き376 mm往復は合格。最大3次元追従差9.63 mm、実時間約27.2分で、停止後の把持保持を確認しました。この試験では台車補助指令は発生していません。

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  preparation_profile:=full \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

### 2.3 GUIなしで記録する

今回の376 mm往復は合格。最大3次元追従差9.61 mm、実時間約22.4分で、停止後の把持保持を確認しました。この試験でも台車補助指令は発生していません。

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  headless:=true keep_gui_open:=false
```

## 3. 持ち上げる→初期高さへ下げる（250 mm）

従来のGUI確認用設定です。力入力の変化率制限と方向反転確認を明示します。

**第12節の再試験は不合格：** 250 mmの上昇と台車補助は実行できましたが、上端HOLDの整定待ちでタイムアウトし、下降へ進みませんでした。最大3次元追従差9.10 mmで、10 mm超過による停止ではありません。台車移動は約19.92 mmで上限20 mmに近く、上向き可動余裕は約16 mmのまま、補助終了条件20 mmへ回復できていません。停止後の把持保持は確認しています。第13節の再検証では下降へ進みましたが、下降中に10 mm変位差監視で停止しました。完遂済みの往復コマンドとして扱わず、第13節の最新結果を確認してください。

```bash
ros2 launch cooperative_transport_bringup compliance_z_round_trip.launch.py \
  z_distance_m:=0.250 \
  speed_m_s:=0.0015 z_return_speed_m_s:=0.0015 \
  z_mass_kg:=2 z_damping_ns_m:=5 \
  z_max_speed_m_s:=0.002 z_acceleration_m_s2:=0.05 \
  z_force_rate_limit_n_s:=0.01 \
  z_force_direction_confirmation:=true \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

フォロワー台車補助が有効なPhase 2Cです。アームで先に追従し、可動余裕が減る場合に台車が水平移動します。`speed_m_s`はリーダーの速度要求、`z_max_speed_m_s`はフォロワーZアドミッタンスの速度上限で、同じ意味ではありません。準備は既定の通常校正です。

### 3.1 Z単体・フォロワー台車補助なしの微動

```bash
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=1C enable_base_assist:=false \
  z_distance_m:=0.005 x_distance_m:=0.0 speed_m_s:=0.001 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

5 mm上昇の単方向試験です。上記250 mm往復とは別の試験で、`z_return_to_start`は既定でfalseです。

## 4. 両台車停止：アームだけでX方向に引く→限界側へ押す

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  control_mode:=ARM_ONLY phase:=1 arm_only_trial:=dual_arm \
  enable_base_assist:=false \
  dual_arm_distance_m:=0.213 \
  dual_arm_speed_m_s:=0.0536 \
  dual_arm_return:=true dual_arm_push_distance_m:=auto \
  dual_arm_push_speed_m_s:=0.03 \
  dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

把持後は両台車の速度指令をゼロにし、リーダーアームの引き動作にフォロワーアームが力覚追従します。引いた後、開始位置を越えて反対側の共通可動範囲へ押します。実行前の軌道検査で関節速度・加速度の条件を確認し、要求速度を必要に応じて下げます。

`dual_arm_push_distance_m`は**引いた終点からの押し距離**です。

- `auto`：開始位置を越えて押す距離を計算。
- `0.213`：213 mm引いた分を押し戻して開始位置へ戻す。
- `dual_arm_return:=false`：押し動作を行わず、引いた位置で停止。

## 5. 両台車停止：アームのみXY追従（Phase 1）

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  control_mode:=ARM_ONLY phase:=1 arm_only_trial:=dual_arm_xy \
  enable_base_assist:=false \
  arm_xy_world_x_m:=0.002 arm_xy_world_y_m:=0.002 \
  arm_xy_speed_m_s:=0.003 \
  follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

world座標の手先変位目標X/Y各2 mm。搬送中は両台車停止です。既存の5関節と把持姿勢の制約があるため、大きなY変位はPhase 3の台車主軸モードと区別します。

## 6. リーダー台車も移動：フォロワーはアームのみ（Phase 2）

GUIで検証した分担設定です。

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  control_mode:=ARM_ONLY phase:=2 arm_only_trial:=dual_arm_xy \
  enable_base_assist:=false \
  arm_xy_world_x_m:=0.030 arm_xy_world_y_m:=0.002 \
  leader_base_world_x_m:=0.020 leader_base_world_y_m:=-0.00075 \
  arm_xy_speed_m_s:=0.003 \
  follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

world手先目標はX30/Y2 mm、リーダー台車の分担はX20/Y−0.75 mmです。手先目標に台車移動量を加算する設定ではありません。リーダーアームが残りを補償します。フォロワー台車は搬送中ゼロ指令です。

### 6.1 リーダー台車9 mmの簡易微動プリセット

```bash
ros2 launch cooperative_transport_bringup compliance_arm_first.launch.py \
  phase:=1 enable_base_assist:=false \
  leader_base_distance_m:=0.009 arm_only_speed_m_s:=0.005 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

この別launchの`phase:=1`は「フォロワーのアームのみ追従」を意味し、上のXY launchのPhase 1とは異なり**リーダー台車は動きます**。両台車固定の確認には第4・5節を使います。

この簡易プリセットは、把持後に既存のGazeboフォロワーベース固定fixtureを使います。無固定の床上で台車を停止保持する性能の検証とは区別します。

## 7. フォロワー台車も移動：Xアーム先行・Y台車主軸（Phase 3）

### 7.1 中距離設定（今回の再試験では瞬間反力帯が未達）

2026-12-02の再試験では目標区間を完了し、安全停止・把持保持を確認しましたが、4指の瞬間反力8〜26 Nの全サンプル判定で**不合格**でした。最大3次元追従差は0.947 mm。リーダー各指1サンプル、フォロワー各指3サンプルで8 N未満を記録しています。この試験を把持反力条件まで合格したコマンドとして扱わないでください。保存ログとグラフは末尾の動作確認報告を参照してください。

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  control_mode:=ARM_ONLY phase:=3 arm_only_trial:=dual_arm_xy \
  enable_base_assist:=true \
  arm_xy_world_x_m:=0.250 arm_xy_world_y_m:=0.010 \
  leader_base_world_x_m:=0.050 leader_base_world_y_m:=0.010 \
  arm_xy_speed_m_s:=0.003 phase3_y_damping_ns_m:=0.5 \
  follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

Xはアーム偏差に応じて台車補助を開始・終了し、Yは台車を主軸に追従します。台車移動中もアーム追従を続け、実測台車速度をアームの目標速度から補償します。

### 7.2 長距離：X 1 m / Y 0.5 m

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  control_mode:=ARM_ONLY phase:=3 arm_only_trial:=dual_arm_xy \
  enable_base_assist:=true phase3_extended_travel:=true \
  arm_xy_world_x_m:=1.0 arm_xy_world_y_m:=0.5 \
  leader_base_world_x_m:=0.8 leader_base_world_y_m:=0.5 \
  arm_xy_speed_m_s:=0.002 \
  dual_arm_virtual_damping_ns_m:=0.5 phase3_y_damping_ns_m:=0.05 \
  follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

長距離を明示的に許可する設定です。保存済み全工程試験の合格結果（最大追従差5.388 mm）とは別に、今回も再走行しました。第12節の試験は物体がX 996.6 mm／Y 496.5 mmまで移動した時点で`GUI_CLIENT_EXIT`を検知して停止し、完走判定は未達でした。GUIが閉じた理由はログから確定できていません。第13節の再検証ではGUI終了を再現せず距離に到達しましたが、到達後のHOLD整定待ちでタイムアウトしました。安全停止・把持保持・所有プロセス終了を確認しました。

2 mm/sの低速軌道で、五次補間の出だしも遅いため、把持後すぐには動きが小さく見えます。端末の`XY_PROGRESS`と進捗表示を確認してください。シミュレーション時間と実時間は異なり、RTFが1未満なら実時間は長くなります。50 Hzはシミュレーション時間基準のXYフォロワーDLS/指令更新周期で、F/T・アドミッタンス・安全監視の周期とは区別します。

**旧引数について：** `forward_distance_m:=1.0 translation_velocity_m_s:=0.1`は、現在の`ARM_ONLY`の移動量・速度を指定しません。Xアーム往復は`dual_arm_*`、XYは`arm_xy_*`を使います。引数だけを流用して1 m搬送の設定になったと判断しないでください。

## 8. 3種類の独立検証ワールド

以下はワールド・2台のロボット・既存センサ/controllerを起動します。**各環境での自動接近・把持・迂回・乗り越え・持ち替え搬送は未実装**です。第2〜7節の搬送launchと同時起動しても、これらの環境へ搬送制御が自動接続されるわけではありません。

### 8.1 迂回（avoid）

```bash
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=avoid headless:=false gui_nvidia_offload:=true
```

### 8.2 乗り越え（over）

```bash
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=over headless:=false gui_nvidia_offload:=true
```

### 8.3 持ち替え（regrasp）

```bash
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=regrasp headless:=false gui_nvidia_offload:=true
```

物体は従来上下試験と同じローカル寸法1.20×0.03×0.08 m、質量0.5 kg、中心高さ0.650 m、roll=π/2です。元の1 kg仕様から、後続のユーザー指定で変更されています。`over`の障害物は高さ0.23 mで、現在の物体下面0.635 mより低いため、この設定だけで持ち上げ必須の試験にはなりません。

### 8.4 ワールドだけ表示する

```bash
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=avoid spawn_robots:=false headless:=false gui_nvidia_offload:=true
```

### 8.5 検証ワールドのログをワークスペースへ保存する

既定の保存先は起動ログに表示する`/tmp/amir_validation_<scenario>_*`です。永続保存する場合は次のように、毎回新しい出力先を指定します。

```bash
world_run="$PWD/audits/validation_avoid_$(date +%Y%m%d_%H%M%S)"
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=avoid headless:=false gui_nvidia_offload:=true \
  record_data:=true output_directory:="$world_run"
```

`scene_status.json`、`scene_timeseries.csv`等を保存します。終了は起動端末で`Ctrl+C`。このワールド表示launchには、搬送試験の終了後30秒タイマーはありません。

### 8.6 検証ワールドのモデル監査

```bash
ros2 run amir_transport_world audit_model.py --output /tmp/amir_world_model_audit
```

詳細：[検証ワールドREADME](src/humbleble_ws/amir_transport_world/README.md)。

## 9. 実行結果・CSV・HTMLを確認する

### 9.1 新しい試験の保存先を指定する

各搬送launchに`output_directory:=絶対パス`を追加できます。**既に存在する試行ディレクトリは使わず**、毎回新しい名前にします。例えば下降往復を起動して、その結果をHTML化する一連のコマンドです。

```bash
z_run="$PWD/audits/z_lower_$(date +%Y%m%d_%H%M%S)"
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true \
  output_directory:="$z_run"

# launchが終了してから実行。同じ端末ではz_runがそのまま使えます。
/usr/bin/python3 tools/amir_z_report.py --case "$z_run/trial"
xdg-open "$z_run/trial/z_index.html"
```

結果は通常、指定先の`trial/result.json`と`trial/timeseries.csv`に保存します。異常終了時も`result.json`の停止理由・合否を確認してください。HTMLは自動生成を前提にせず、上のreportコマンドで生成・更新できます。

保存先未指定の既定パターン：

| 試験 | 保存先 |
|---|---|
| 上昇・下降Z | `audits/z_trial_<日時>_<ID>/trial/` |
| 両アームX | `audits/dual_arm_only_<日時>_<ID>/trial/` |
| XY Phase 1〜3 | `audits/arm_xy_<日時>_<ID>/trial/` |

### 9.2 XY各PhaseのHTMLを生成する

`xy_case`に、起動ログに表示された保存先の`trial`ディレクトリを設定します。以下の3コマンドは**実行したPhaseに合うものだけ**使います。

```bash
xy_case="$PWD/audits/ここを実際の試行名に変更/trial"

# Phase 1
/usr/bin/python3 tools/amir_xy_report.py --case "$xy_case"
xdg-open "$xy_case/xy_index.html"

# Phase 2
/usr/bin/python3 tools/amir_phase2_xy_report.py --case "$xy_case"
xdg-open "$xy_case/phase2_index.html"

# Phase 3
/usr/bin/python3 tools/amir_phase3_xy_report.py --case "$xy_case"
xdg-open "$xy_case/phase3_index.html"
```

### 9.3 保存済みの代表的なHTMLを開く

```bash
# 準備時間短縮・GUI付き5 mm下降往復
xdg-open "$PWD/audits/z_fast_preparation_20261202/index.html"

# 通常校正での376 mm下降→復帰
xdg-open "$PWD/audits/z_down_return_20261202/full376/trial/z_index.html"

# 250 mm上昇→下降の確認結果
xdg-open "$PWD/audits/z_trial_20261130_230018_eed7e500/trial/z_index.html"

# アームだけの引き→押し：姿勢・変位・指先力の時系列
xdg-open "$PWD/audits/dual_arm_extended_push_20261116/posture/index.html"

# XY Phase 3：X 1 m / Y 0.5 mの全工程
xdg-open "$PWD/audits/phase3_full_workflow_20261120/optimized_gui/case/trial/phase3_index.html"

# 3種類の検証ワールド：従来物体への統一結果
xdg-open "$PWD/audits/validation_world_native_payload_20261202/index.html"
```

過去ログの合否はその試験時点の条件です。現在のコードでの再試験結果と区別してください。

## 10. 引数・トピック・controller・停止を確認する

### 10.1 launch引数一覧（シミュレーションは開始しない）

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py --show-args
ros2 launch cooperative_transport_bringup compliance_z_round_trip.launch.py --show-args
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py --show-args
ros2 launch amir_transport_world validation_world.launch.py --show-args
```

### 10.2 別端末から実測状態を確認する

第1節の環境設定後に、**実行中launchと同じROS domain**を選びます。既定はZ往復229、一般Z微動210、X/XY93、簡易アーム先行94、検証ワールド230です。`ros_domain_id`を変更した場合はその値に合わせます。

```bash
# ここではZ往復を確認する例。X/XYなら229を93に変更。
export ROS_DOMAIN_ID=229 ROS_LOCALHOST_ONLY=1

ros2 node list
ros2 topic list
ros2 topic echo /clock --once
ros2 topic echo /follower/joint_states --once
ros2 topic echo /follower/mecanum_drive_controller/odometry --once
ros2 topic echo /follower/ft_sensor --once
ros2 topic echo /follower/wrench_filtered --once
ros2 topic echo /follower/admittance/debug --once
ros2 topic echo /follower/finger_left_wrench --once
ros2 topic echo /follower/finger_right_wrench --once

# 最終指令経路のpublisher数を確認
ros2 topic info /follower/base_cmd --verbose
ros2 topic info /follower/rover_twist --verbose
ros2 topic info /follower/mecanum_drive_controller/reference_unstamped --verbose
ros2 topic info /follower/arm_controller/joint_trajectory --verbose

ros2 control list_controllers -c /follower/controller_manager
```

各指令段のpublisherは1つであることを確認します。`base_cmd`ゼロと実`odom`停止は別々に確認します。odomのトピック名は`/follower/mecanum_drive_controller/odometry`で、`follower/odom`はメッセージの座標フレーム名です。ここに挙げた力・制御トピックは搬送試験用です。検証ワールドでは制御ノード未起動のため存在しないものがあります。

### 10.3 搬送を止めて把持を維持する

実行中試験と同じdomainの別端末で、共通停止サービスが存在することを確認してから呼びます。

```bash
ros2 service list -t
ros2 service call /transport/safety/stop std_srvs/srv/Trigger '{}'
```

共通停止は正常な目標到達とは異なり、停止理由として記録されます。launch自体を終了する場合は起動端末で`Ctrl+C`を押し、後始末が終わるまで待ちます。

### 10.4 GUIの終了・GPU設定

- 搬送試験の`keep_gui_open:=true`は、安全停止・把持保持確認・ログ保存後にGUIを**実時間30秒**表示して自動終了します。既定のレビューは物理を一時停止した表示です。
- `keep_gui_open:=false`は停止後のレビュー時間を省きます。
- `headless:=true`はGUIなし。NVIDIA offloadを使わないPCでは`gui_nvidia_offload:=false`を指定します。
- 検証ワールドは第8節のとおり、`Ctrl+C`まで表示を続けます。

## 11. 制御方法・実装詳細の参照

- [XYZ追従のブロック線図](docs/control_block_diagrams_20261201/index.html)
- [上下追従・台車補助の数式付きPDF](docs/z_control_method_20261130/AMIR740_上下追従と台車補助_制御方法_計算式付き.pdf)
- [Phase 2の分担・試験条件](src/humbleble_ws/cooperative_transport_bringup/README_phase2_xy.md)
- [Phase 3の制御・全工程検証](src/humbleble_ws/cooperative_transport_bringup/README_phase3_xy.md)

この一覧は現行launch・runtime・保存済み試験報告を参照して作成しました。初版では引数・パス・シェル構文を確認し、その後、第12節の実走行検証を実施しました。URDF、controller、制御パラメータの既定値は変更していません。

## 12. 実コマンドの動作確認

2026-12-02〜03に全16設定を順番に実行し、**13件合格・3件未達**でした。[動作確認の集計HTML](audits/gazebosim_commands_20261202/index.html)と[報告書](audits/gazebosim_commands_20261202/REPORT.md)に、各launchの起動ログ・実測結果・時系列グラフ・GUI画像を保存しています。コマンドへ追加したのは試験ごとの新規`output_directory`のみです。

- 合格：下降5 mm、376 mm下降往復の準備短縮GUI／通常校正GUI／GUIなし、台車補助なしZ微動、アームのみX引き押し、XY Phase 1／2、リーダー台車9 mm、3検証ワールドとワールドのみ表示。
- 中距離Phase 3：X250 mm／Y10 mm搬送は到達しましたが、指先反力の瞬間値が8 N未満となり、既存の全サンプル反力判定で不合格です。最大追従差0.947 mm。
- 250 mm上昇往復：上昇後のHOLD待ちが解消せずタイムアウト。下降は未実行です。最大追従差9.10 mm、台車移動約19.92 mmで20 mm上限付近でした。
- 長距離Phase 3：物体X996.6 mm／Y496.5 mmでGUI終了検知により停止。今回の完走は未確認です。

搬送12件では、合否にかかわらず停止後の把持保持・グリッパー保持と所有プロセスの清掃を確認しました。ワールド4件は静止配置・支持・センサ/controller接続の確認であり、自動搬送の成功ではありません。各設定1回の結果で、再現率の評価ではありません。

別の微動試験で共通停止サービスの実呼出し・応答成功・安全停止・把持保持も確認しました。意図的な停止なので、その試験のruntime終了コード1は正常到達を意味しません。読取専用ROS CLIは15件成功し、確認した4つの指令段のpublisher数は各1でした。15パッケージのビルドも成功しています。保存済みHTML6件と今回のHTML3件はブラウザーで開けることを確認し、集計HTML内の参照先も実在を確認しました。

今回、XYの報告処理に残っていた旧2 mm固定値を、各試験の保存結果に記録された許容差へ合わせました。今回のXY設定は10 mmです。制御本体、URDF、controller、安全停止条件は変更していません。

未解決事項は、瞬間反力低下の原因・継続時間の追加計測、上端での台車移動予算と補助終了条件の整合、長距離試験のGUI終了理由と再完走確認です。停止条件を緩めて合格へ変更していません。

## 13. 未達3件の再検証（2026-12-03）

同じ距離・速度・ゲイン・安全条件で3件を再検証しました。**合格0件・未達3件**です。前回のGUI終了は再現せず、長距離の距離到達を確認しましたが、正常完了の判定は未達でした。

| 設定 | 今回の結果 | 最大3次元追従差 | 実時間 |
|---|---|---:|---:|
| 中距離XY：X250 mm／Y10 mm | 距離到達。4指とも瞬間反力下限の未達を再現 | 0.756 mm | 約12.0分 |
| 250 mm上昇往復 | 上端待機を抜け下降へ進んだが、10 mm監視で安全停止 | 10.017 mm | 約11.3分 |
| 長距離XY：X1 m／Y0.5 m | 物体X1001.75 mm／Y498.59 mm到達。到達後HOLD整定待ちでタイムアウト | 3.159 mm（CSV診断値） | 約52.5分 |

- 中距離：4指の低反力は同じセンサ時刻の各1サンプル。低反力を挟む正常サンプルの間隔は約20 msでした。瞬間全サンプル判定の不合格を維持しています。
- 上下：下降時のZ方向反転確認は連続2秒が必要でしたが、最長1.228秒で途切れていました。アームの目標位置追従誤差は約4.5 µmで、方向反転と目標生成の遅れが残課題です。最初の停止イベントは10.005 mm、その後を含む最大差は10.017 mmでした。
- 長距離：Y台車指令と実odom速度が0.1 mm/s付近で変動し、必要な連続0.2秒の整定が未達でした。CSV再構成での最長整定時間は0.14秒です。10 mmの位置許容差による停止ではありません。正式な完走報告に必要な`xy_motion_evidence.json`は未生成のため、別途作成した診断グラフを添付しています。

記録先：[再検証HTML](audits/gazebosim_revalidation_20261203/index.html)、[比較報告書](audits/gazebosim_revalidation_20261203/REPORT.md)。全3件で安全停止・停止後の把持保持・グリッパー保持・所有プロセス清掃を確認しました。各設定1回の再試行で、再現率の評価ではありません。

指先F/Tのセンサ時刻とGUIプロセスの履歴を読取専用で追加記録しました。制御本体・URDF・controller・停止閾値は変更していません。中距離と拡張長距離では既存の反力判定が異なり、長距離は8 N未満0.3秒継続確認と即時26 N監視を使用します。この再検証で合格条件を緩和していません。
