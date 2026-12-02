# Gazebo implementation report — 2026-10-16〜17 JST

実測とソフトウェア試験を区別する。ゲート未達成を「完了」にしない。証跡ルート: `gazebo_evidence/20261016/`, `gazebo_evidence/20261017/`。各節は作業時点の記録。Phase判定は「横方向把持の最新判定」、GUIの起動状態は末尾「GUIによる直進確認」を参照。

## Phase 0 — baseline（進行中）

実行:
```bash
source install/setup.bash
ros2 launch cooperative_transport_bringup simulation.launch.py headless:=true
ros2 control list_controllers -c /amir2/controller_manager
ros2 topic info -v /amir2/mecanum_drive_controller/reference_unstamped
ros2 topic info -v /amir2/arm_controller/joint_trajectory
ros2 topic echo --once /amir2/mecanum_drive_controller/odometry
xacro src/humbleble_ws/amir740_ros/amir_description/urdf/amir_mecanum3_sim.xacro namespace:=amir2
ign sdf -p gazebo_evidence/20261016/baseline/robot.urdf
```

結果:
- `baseline/launch_sourced.log`, `runtime.log`: 2台生成、0.110 m接近、全4指contact確認、両側attach、支持台除去を観測。
- 初回のarm_home_positionerがcontroller active前に起動し `Can't accept new action goals`。既存TimerAction起動の競合。把持成立だけをもって既存全動作再現とは扱わない。
- `baseline/controllers.txt`: joint_state_broadcaster / arm_controller / gripper_controller / mecanum_drive_controllerが全てactive。型も実行時に確認。
- `baseline/topics_ready.txt`, `wheel_odom.txt`: encoder側 **/amir2/mecanum_drive_controller/odometry** (Odometry)が実在。GTの `/amir2/odom` は使用しない。
- `baseline/base_topic_info.txt`, `arm_topic_info.txt`: 実コマンドtopicの型・publisher/subscriberを保存。
- `baseline/robot.urdf`, `robot.sdf`: センサjointは可動のJoint_5、TCPはfixed lumping対象。元の固定把持worldにはForceTorque systemが無い。

変更: 最初に `GAZEBO_BASELINE_AUDIT.md` のみ作成。その後新規独立パッケージ `amir_follower_control` の実装を開始。既存未コミット変更は保全。

未解決: 直進・指定軸回転の今回の再測定、GUI、RTF、既知外力によるセンサ原点・作用符号、全軸物理較正。**Gate 0未完**。

### Phase 0 追記 — headlessの短距離ベースライン再現

環境競合を避け、各実験を `ROS_DOMAIN_ID` と `IGN_PARTITION` で分離した。最初の試行 `phase1/`, `phase1_retry/` は終了後に残ったGazeboサーバと競合したため性能評価から除外。自分が起動した残留プロセスだけを終了した。

```bash
source install/setup.bash
ROS_DOMAIN_ID=49 IGN_PARTITION=amir_legacy_straight \
  ros2 launch cooperative_transport_bringup friction_rotation_simulation.launch.py \
  headless:=true translation_distance_m:=0.05 translation_velocity_m_s:=0.02 \
  target_angle_deg:=0.0 post_rotation_translation_y_distance_m:=0.0 \
  record_data:=true \
  excel_output_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/legacy_straight
ROS_DOMAIN_ID=50 IGN_PARTITION=amir_legacy_pivot \
  ros2 launch cooperative_transport_bringup pivot_rotation_simulation.launch.py \
  headless:=true target_angle_deg:=5.0 angular_velocity_deg_s:=1.0 \
  record_data:=true \
  excel_output_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/legacy_pivot
```

|試験|実結果|証跡|
|---|---|---|
|既存直進、目標0.05 m|完了/HOLDING、物体最終x=0.03026595 m、yaw=0.009710°|legacy_straight/launch.log、rotation_0deg_20261016_005714.xlsx と同名CSV（841行）|
|既存amir1中心回転、目標5°|完了/HOLDING、controller角4.535417°、物体GT yaw=4.493247°|legacy_pivot/launch.log、pivot_5deg_20261016_010043.xlsx と同名CSV（750行）|

直進の目標未到達分は既存到達許容差に含まれる挙動。今回その精度やcontrollerを変更していない。直進launchの既定 `post_rotation_translation_right_distance_m=0.5` が完了後に別の横移動を開始したため、Excelの直進完了までを評価対象とした。直進のみを再現する場合はこの引数も **0.0** にする。`legacy_summary.json` に最終行と全列名を保存。headlessの短距離・小角度についてGate 0を通過、フルサイズ試験や全速度域は未検証。

## Phase 1 — F/T取得・既知外力による較正

変更は新規パッケージ内。既存 `Joint_5` センサと既存 `wrist_ft_bridge` を再利用（案Bのみ）。追加worldは元worldから生成し `ignition-gazebo-forcetorque-system` を追加。physics=0.002 s、controller manager=250 Hz、F/T=100 Hz。元world・URDF・controller設定は変更していない。

専用launchはcontroller active後にhomeを実行する。既存homeのcallback内 `rclpy.shutdown()` で終了通知が戻らない試行を観測したため、`startup.HomeOnce` では既存アルゴリズムを継承し、callback外でshutdownする。既存ノードは変更しない。`ApproachOnce` もhandoff後にプロセスを終了して指令publisherを解放する。

実行:
```bash
colcon build --symlink-install --packages-select amir_follower_gazebo amir_follower_control
source install/setup.bash
ROS_DOMAIN_ID=48 IGN_PARTITION=amir_follower_ready \
  ros2 launch amir_follower_control coop_transport.launch.py headless:=true \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/phase1_ready
ROS_DOMAIN_ID=48 ros2 run amir_follower_control local_evidence --seconds 10 \
  --output gazebo_evidence/20261016/phase1_ready/local_samples.jsonl
ROS_DOMAIN_ID=52 IGN_PARTITION=amir_calibration_v2 \
  ros2 launch amir_follower_control coop_transport.launch.py headless:=true \
  with_payload:=false external_wrench_test:=true \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/calibration_v2
ROS_DOMAIN_ID=52 IGN_PARTITION=amir_calibration_v2 \
  python3 src/humbleble_ws/amir_follower_control/experiments/excite_wrist.py \
  --output gazebo_evidence/20261016/calibration_v2/pulses.jsonl
PYTHONNOUSERSITE=1 PYTHONPATH=src/humbleble_ws/amir_follower_control:$PYTHONPATH \
  python3 src/humbleble_ws/amir_follower_control/experiments/analyze_evidence.py \
  gazebo_evidence/20261016/calibration_v2/pulses.jsonl \
  --urdf gazebo_evidence/20261016/baseline/robot.urdf \
  --output-directory gazebo_evidence/20261016/calibration_v2/analysis
```

物理較正用plugin `amir_calibration_wrench-system` は明示オプション時だけ起動。自機base_footprint軸の力をモデルTCP位置へ、torqueを同じ軸方向へ実際に加える。forceは各軸±1 N、torqueは±0.1 Nmへ制限、入力欠落0.2 wall sでゼロ。モデル姿勢や速度を直接書き換えない。Followerとは別プロセスから励振する。

初回 `calibration/` はtorqueだけ応答し並進力が伝わらず、較正不合格とした。Fortress `Link::AddWorldForce` が非canonical linkに存在しないWorldPose componentを要求していたため、`worldPose()`で回転とレバーアームを計算し、1回の `AddWorldWrench` に統合して修正した。[Fortress公式ソース](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/Link.cc) を確認。**合格証跡は修正後のcalibration_v2だけ**。

|既知励振（G/B）|測定増分（G/B）|符号+1でのgain|
|---|---|---|
|Fx +0.5 / -0.5 N|+0.500000002 / -0.500000002 N|約1.000000004|
|Fy +0.5 / -0.5 N|+0.500000002 / -0.500000002 N|約1.000000005|
|Fz +0.5 / -0.5 N|+0.500000000 / -0.500000000 N|約1.000000000|
|τz +0.05 / -0.05 Nm|+0.050000000 / -0.050000000 Nm|約1.000000000|

各極性150–153 F/Tサンプル。定常部分のmedianと各直前の無入力biasの差。Gへ移した残余モーメントも `calibration_v2/analysis/summary.json` に全6軸を保存。CSVとグラフは `calibration.csv`, `calibration.png`。理想的な位置駆動の無把持fixtureでの結果であり、負荷把持状態の制御安定性を示さない。

`phase1_ready/analysis/summary.json`：F/Tのsim周期中央値10 ms、関節/encoder odomは4 ms。受信ageの99 percentileは2 ms、最新state間skewの99 percentileは10 ms。stamp単調増加。センサ時刻/実測wall時間からのRTFは約0.88。`phase2_load_gate/stats.txt` のGazebo statsではRTF≈0.9758（別実行、混同しない）。

ノード境界は `phase1_isolated/node_info.txt`。実購読は自機F/T・joint_states・encoder odom・grasp/state・clockの5本のみ。真値odomを含むremapは起動時に拒否する。

**Gate 1**：モデルTCPに対するセンサ作用符号+1・座標変換・レバーアーム・stamp経路を確認。物体の実接触中心、loaded hold biasの安全性は別ゲート。`sensor_calibration.json` はURDF fingerprintと実ログを参照し、Phase 2 passed axesは空、base_axes_verified=false。デフォルト設定のcalibration_fileは空のままとし自動運転しない。

分析時はユーザーsiteのNumPy 2.2.6とAPT matplotlibのABI不整合を観測。グローバル環境は変更せず `PYTHONNOUSERSITE=1`（APT NumPy 1.21.5）でグラフ生成した。初回エラーもログに保存。

## Phase 2 — 演算実装済み、負荷把持ゲート不合格

実装:
- `core.py`: URDF chain FK（base_footprintからTCP、固定base_jointの-π/2 yawを含む）、幾何Jacobianからx/y/z/空間ωzを抽出して4×5を生成。
- 半陰的Eulerの4Dアドミッタンス。Fxのみデフォルト、軸別enable、速度/offset飽和・anti-windup、M/D/Kと上限をYAML設定。
- DLS、damped nullspaceの中立姿勢、URDF可動域/速度・加速度制限。到達不可能な要求は射影残差を確認してFAULT。ランク3でも到達可能なFxは許す。
- `node.py`: 独立sim timerで100 Hz。F/T stampを挟む自機関節サンプルを補間してS/GのFKを計算。時間外挿やlatest TFへのfallbackなし。biasはdistinct sensor sampleだけを静止状態で蓄積。
- raw全6軸過大値、NaN、future/stale/skew、関節限界/速度、指令追従、局所odomとの不一致、controller active/typeとpublisher競合、時計jumpを監視。FAULTで台車停止・アーム保持、グリッパを開かない。

`home_kinematics.json`：Q_HOMEのσ=[1.1077284,0.6652087,0.2046087,1.03e-16]、rank=3。Joint_1のy/yawが結合し、Joint_5の空間z成分はほぼ0。独立Fy/yawをDLSだけで解決できない。有限差分テストは8つの関節姿勢で一致し、Q_HOMEの独立Fy/yaw要求の拒否も試験済み。

負荷把持試験:
```bash
ROS_DOMAIN_ID=53 IGN_PARTITION=amir_load_gate \
  ros2 launch amir_follower_control coop_transport.launch.py headless:=true \
  config:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/calibration_v2/calibrated_fx.yaml \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/phase2_load_gate
ROS_DOMAIN_ID=53 ros2 service call /amir2/follower/calibrate std_srvs/srv/Trigger '{}'
ROS_DOMAIN_ID=53 ros2 topic echo --once /amir2/follower/status
```

`calibrate_service.txt` は較正開始success、続いて `status.txt` が **FAULT**。`follower.jsonl`: sim_time=84.37, `raw six-axis wrench overload`。運転権取得前に検出し、新Followerによる動作指令は発行していない。raw静止平均のFy=-71.26 N、τz=14.77 Nm（センサ座標）が設定上限を超える。bias引きで隠したり、上限を引き上げて通過させたりしていない。

**Gate 2未達**。Fxの負荷把持追従・把持維持は未実証。Fy/Fz/τzの制御を順次有効化したという主張はしない。センサ4軸較正とアドミッタンス4軸の物理実証を区別する。

## Phase 3 — 台車数式実装済み、物理ゲート未実施

既存mecanum controllerを再利用。新Followerは `/amir2/rover_twist` (Twist)へ発行し、既存relayを通す。reference_unstampedへ直接二重発行しない。車輪軸・摩擦方向・半径はaudit参照。

`base_jacobian(p_G_B)` は [[1,0,-y],[0,1,x],[0,0,0],[0,0,1]]。yaw時のω×rとz速度が0であることを有限差分検証済み。+vx/+vy/+wzの台車単独走行とwheel sign実測は未実施、base_axes_verified=false。Gate 2未達のため全身統合の物理試験へ進めない。

## Phase 4 — 低速回復演算済み、物理ゲート未実施

`Recenter` は水平位置・相対yawの低gain回復、開始20 mm/停止8 mm相当のヒステリシス、vx/vy各0.02 m/s・wz0.04 rad/sの上限と加速度制限。G点での台車寄与を差し引いてからアームへDLS配分。zに台車指令を生成しない。関節/到達性/残差監視を共用。数値テスト済み。baseの物理検証がないためデフォルト無効・Mode Cを拒否。

## Phase 5 — BT追加・入力境界検証済み、搬送デモ未実施

`coop_transport_bt` に `FollowerCompliantCarry` と専用XMLを追加。既存treeは変更しない。service enable/disableとstatus監視だけを担当。高速演算は独立ノードの100 Hz sim timer。

ビルド `build_bt.txt`。未較正ノードに対する `bt_disabled_gate.txt` はenable拒否→BT FAILUREを確認（期待する失敗、終了code 1）。サービスの未較正拒否は `enable_rejected.txt` と `phase1_ready/calibration_gate.txt`。ROS node実購読検査とremap拒否をテスト。

モードA=位置保持、B=アーム、C=アーム+台車を実装したが、0/0.1/0.3/0.5 s非同期の搬送・通信遮断デモは未実施。Leader scenario supervisorとworld GT評価ロガーは未実装。Followerプロセスへ真値を渡す経路は追加していない。

## Phase 6 — 取得済みデータと未実験を区別

取得済み: 既存直進/指定点回転のExcel・CSV、F/T/JointState/encoder odomのJSONL、既知外力8極性の較正CSV・グラフ、baselineモデルURDF/SDF、controller/topic/node情報、ビルド・テストログ。

未実施: S0–S7のA/B/C比較、0.02→0.05→0.10 m/s段階移行、非同期開始差による成功率/力低減/整定時間/把持維持率。空の比較CSVや架空の改善率は作成しない。

## Phase 7 — 未着手

Pythonの高周波性能限界は未測定。2 ms ROS指令やリアルタイム保証は主張しない。C++ controller移植、通信遅延/観測遅延/jitter注入は行っていない。

## 検証・変更範囲

```bash
source install/setup.bash
colcon build --symlink-install --packages-select \
  amir_follower_gazebo amir_follower_control coop_transport_bt
PYTHONPATH=src/humbleble_ws/amir_follower_control:$PYTHONPATH python3 -m pytest -q \
  src/humbleble_ws/amir_follower_control/test \
  src/humbleble_ws/cooperative_transport_control/test \
  src/humbleble_ws/cooperative_rotation/test
git diff --check
```

新規33件（FK/Jacobian、wrench shift/sign、各軸admittance、補間/時刻、台車Jacobian、DLS限界・到達性、回復ヒステリシス、実ROS購読境界・remap・安全ゲート）。実ROSノードのF/T時刻における補間FKの利用、raw overloadがbiasへ混入しないことも確認。既存111件と合わせ **144 passed, 1 warning**（Python依存の既存警告）。最終結果は `tests_final.txt`。3パッケージのビルド成功は `build_final.txt`。

変更: 新規 `amir_follower_control/`、新規 `amir_follower_gazebo/`、既存 `coop_transport_bt` の新BT登録・std_srvs依存・追加XML、audit/report、`gazebo_evidence/20261016/`。既存URDF・world・controller YAML・直進/回転/把持のアルゴリズムは変更していない。作業前のユーザー変更をrollback/commitしていない。

未解決の具体項目:
1. 8 kg固定把持の静止過大荷重。閉じ量・接触拘束・実把持点と負荷許容を測定し、過大荷重を生まない初期把持を設計する必要がある。現時点で未知の原因を断定しない。
2. 物体把持を維持したまま4×5 Jacobianの独立4軸を実現できる初期姿勢/作業範囲の再設計。姿勢変更でrankが上がるだけでは2台把持の整合を保証しない。
3. 着脱stateはイベント型でheartbeatがない。無通知の拘束破断をこの信号だけで検出できない。接触把持版への自機局所安全adapterは未実装。
4. controller command受理周期・補間遅延は負荷運転が止まったため未測定。
5. GUI起動の記録と実描画の完全確認、長時間安定性、A/B/C実験は別途必要。

**依頼全体は未完了**。Gate 2の不合格を記録し、Fy以降の負荷運転・台車統合・非同期搬送へ進めていない。

### 最終版の実行確認

最終版の時刻補間・安全処理を含むノードでGUIありのsceneも起動:
```bash
ROS_DOMAIN_ID=54 IGN_PARTITION=amir_final_gui \
  ros2 launch amir_follower_control coop_transport.launch.py headless:=false \
  config:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/calibration_v2/calibrated_fx.yaml \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/final_gui_gate
ROS_DOMAIN_ID=54 ros2 service call /amir2/follower/calibrate std_srvs/srv/Trigger '{}'
ROS_DOMAIN_ID=54 ros2 topic echo --once /amir2/follower/status
```

`final_gui_gate/launch.log`: controller active→home完了→2台接近→全指contact→両側attach→支持台撤去を確認。`gui_windows.txt`: Gazebo GUI window生成を確認。ただし表示はOSロック画面で遮蔽されており、ロボットのGUI描画の視認は未確認。画面キャプチャは評価資料に採用していない。

`calibrate_service.txt`→`status.txt`→`follower.jsonl`: sim_time=128.06でも **raw six-axis wrench overload / FAULT** を再現。負荷安全ゲートは最終版でも拒否を維持。Gazebo/ROS試験プロセスは終了済みで残留なし。GUI描画完了・4軸追従完了として扱わない。

## 続行作業 — 2026-10-16（ユーザー「続きを始めてください」）

前回までの証跡を保持し、追加証跡を `gazebo_evidence/20261016/continue/` に保存する。以下は続行中の追記であり、未完ゲートを引き上げない。

### 初期荷重と把持の調査

- `close_m065/`: 従来の閉じ目標+0.20 radを-0.65 radへ変える比較試験を追加launch引数で実行。全指接触が成立せず支持台撤去に至らない。目標を弱めるだけで負荷把持を解決したとは扱わない。
- `gentle_horizontal/`: 既存 `next_gripper_position` を使い、指F/Tを参照して徐々に閉じる `GentleAttach` を追加。硬い接触では片指に約25–28 Nの反力が跳ね、反対側が無荷重のままになる状態を観測。元の一括閉じ量と支持台高さだけを保持しても安定した両側接触は得られない。
- `tilted_soft/`: 既存の `cooperative_transport::DartContactParameters`（CFM=.05, ERP=.2, recovery=.2）を追加構成だけで使用。Gazebo標準着脱jointの生成直後の接続状態が支持台撤去条件を早く満たす競合を観測。この実行は搬送成功の証跡にしない。
- `controlled_tilt/`: 初期未接続の固定jointを明示要求で作るopt-in処理と、ECMの実constraintから10 Hzで状態を出すpluginを追加。物体生成前にはdetachedを発行しない。閉じ確認を待って支持台撤去へ進む上位ゲートを追加。4指の接触荷重約[2.00,3.93,3.79,1.49] Nを0.3 sim s維持し、両側attach要求に到達。ただし低RTF時に上位ゲートがwall時刻でheartbeatを古いと判定し終了した。鮮度・安定区間をsim時刻へ修正した。負荷搬送成功とは扱わない。

元の物体SDF・把持機能は保全。新しい `controlled_grasp:=true` は既存payloadから生成する派生SDF内の標準pluginだけを除き、確認済み `components::DetachableJoint` APIで固定拘束を生成/除去する。モデル姿勢や速度の直接書き換えは行わない。Fortressの[標準実装](https://github.com/gazebosim/gz-sim/blob/ign-gazebo6/src/systems/detachable_joint/DetachableJoint.cc)も照合したが、上流branchにある初期状態オプションをインストール済みバイナリで確認できなかったため、既存pluginへ推測の設定を加えてはいない。

### ランク4の把持姿勢

`posture.py` はURDF FKを用いた数値IKで、両手先のリーチを維持しながら、搬送物の同一傾斜軸上に両端を配置する関節姿勢を求める。物体は元の1.20×0.03×0.08 m、8 kgを保持。傾斜0.2 rad、端からの挿入10 mmを明示設定した試験では、両アームの最小特異値は約0.08436（rank 4）。関節余裕を確保し、共通の水平Q_HOMEへ戻さず、それぞれの姿勢でhome action完了を確認。

`prepare_payload` は独立した初期化プロセスで、実際の自機関節とbase姿勢から支持台・物体の初期配置を計算する。この初期化だけがGTを参照し、Followerへのtopic/状態注入はない。`payload_initialization.json` に計算根拠と物体質量を保存。Followerとシミュレータへ同じ生成URDFを渡すため、`robot_bringup.launch.py` と `follower.launch.py` に省略可能な `robot_description_file` 引数を追加した。既定引数の既存モデル生成は維持。

数値テスト `posture_tests.txt`: 傾斜0.1/0.15/0.2 radについて、両端高さ・手首方向・rank 4・ros2_control初期値を検証し3 passed。物理的な把持整合や4軸制御の成功は別に判定する。

### 傾斜姿勢でのPhase 1再較正

`tilted_calibration/` の無把持fixtureで既知±0.5 N / ±0.05 Nmを各軸に加えた。`analysis/summary.json`, `calibration.csv`, `calibration.png` を生成。Fxの正方向gainは1.00000125、τz負方向gainは1.00000000、全8極性で符号+1と座標変換が一致。元の較正結果だけを新姿勢での実測扱いにはしていない。

### Phase 3の独立した台車較正

アームの負荷追従とは独立に、上記無把持fixtureで `experiments/base_axes.py` を実行。FollowerはDISABLEDのまま。GTはこの実験プロセスだけが取得し、各開始時のbody軸へ変換してencoder odomと比較した。

|単軸指令|指令相当変位|GT実測|encoder実測|結果|
|---|---:|---:|---:|---|
|vx=+0.01 m/s、2 s|+0.020 m|+0.0199594 m|+0.0199600 m|pass|
|vy=+0.01 m/s、2 s|+0.020 m|+0.0201994 m|+0.0202000 m|pass|
|wz=+0.02 rad/s、2 s|+0.040 rad|+0.0405958 rad|+0.0400800 rad|pass|

横移動時のGT xずれは約0.6 μm、回転時の並進は1 μm未満。証跡は `tilted_calibration/base_axes/{samples.jsonl,summary.json}`。この低速単体試験の合格を、負荷付き全身追従や高速度の検証へ外挿しない。

実行コマンド（この段階まで）:
```bash
source install/setup.bash
ROS_DOMAIN_ID=66 IGN_PARTITION=amir_tilted_calibration \
  ros2 launch amir_follower_control coop_transport.launch.py headless:=true \
  with_payload:=false posture_pitch_rad:=0.2 contact_compliance:=true \
  controlled_grasp:=true external_wrench_test:=true \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/continue/tilted_calibration
ROS_DOMAIN_ID=66 IGN_PARTITION=amir_tilted_calibration \
  python3 src/humbleble_ws/amir_follower_control/experiments/excite_wrist.py \
  --output gazebo_evidence/20261016/continue/tilted_calibration/pulses.jsonl
ROS_DOMAIN_ID=66 IGN_PARTITION=amir_tilted_calibration \
  python3 src/humbleble_ws/amir_follower_control/experiments/base_axes.py \
  --output-directory gazebo_evidence/20261016/continue/tilted_calibration/base_axes
```

### 現在の追加検証

`centered_tilt/` は片方のgripper controller未ロードを起動ゲートが検出し、homeや把持へ進まず終了した。controller未起動をREADY扱いにしていない。2台目の生成を1台目の全controller active後にする追加launch順序へ変更。

`centered_retry/` で再試験中。`GentleAttach` に指の荷重差を使ったURDF Jacobianによる微小な手首中心合わせを追加（最大1 mm/s、開始位置から6 mmで制限）。把持前の初期化だけがarm指令を所有し、閉じ確認後にpublisherを破棄する。Followerへの運転権はその後に渡す。Follower側には自機把持heartbeatのsim時刻鮮度監視を追加した。

新規実験supervisor `run_local_trial.py` は局所Followerのenable/disable、低速Leaderまたは既知外力の試験、別プロセスでのGTログ取得を行う。まだ未実行のシナリオを成功扱いにしない。


### 把持初期化の最終修正と8 kg条件の残件

上の「微小な手首中心合わせ」は `centered_retry/` で不安定化し、raw指反力32–40 Nとgripper下限への戻りを観測したため**撤去した**。現在の `GentleAttach` はアームを指令しない。指F/Tの時定数0.03 sのLPFに加え、直近0.3 sim sのraw peak≤8 N、4指の接触・荷重1–8 N・鮮度を同時確認する。開始直後の標準attach状態だけでは上位確認を通さない。

`filtered_grasp/` は0.2 rad姿勢・8 kgで4指接触→実constraint接続→支持台撤去まで成功した。`loaded_analysis/summary.json` のraw平均は F=[38.11422,7.72624,-0.0000127] N、τ=[-0.000469,0.002338,14.64398] Nm。初期の大きな軸力は減ったが、**手首モーメント14.64 Nmは許容5 Nmを超える**。8 kgの負荷追従は依然不合格であり、閾値を上げて通していない。

以下は派生SDFだけを0.5 kgへ変更し、主リンクの慣性テンソル全成分を元の0.5/8倍とした段階試験。元SDFの8 kg・既定launch条件は維持する。固定constraintによる把持であり、摩擦だけでの搬送成功を主張しない。`payload_initialization.json` に実際の質量・寸法・初期姿勢を保存している。

### Fx実機モデル試験で見つかった制御の修正

1. DISABLEDでstatus発行より先にreturnしていたため、supervisorがUNKNOWNのまま待った。status発行を前へ移し、DISABLEDが運転権や運動指令を取得しないことも検証した。
2. 零入力でも関節中立へ寄せる二次タスクが固定把持のpitchを変え、内部モーメントを生んだ。これを撤去。SVDで得た4×5 Jacobianの厳密零空間内で、非指令の空間角速度ωx/ωyを最小化する。関節ごとの独立な加速度clippingも協調方向を壊すため、一つの補間係数で全関節を制限する。
3. 上記修正後も雛形M=3 kg/D=35 N·s/mでは、`rigid_low_load/fx_force/` が約0.45 sim sでraw過大停止した。剛な負荷・位置指令遅延を含む閉ループの測定結果を踏まえ、M=[50,50,50,20]、D=[1500,1500,1500,400]へ調整した。K・速度制限・raw6軸制限は変更していない。後続軸の値は個別検証が必要。
4. FAULT時は、古い目標へ進み続けず、鮮度・URDF範囲を満たす実測関節姿勢を保持する。gripperは開かない。再較正時にadmittance、qdot、recenter積分状態を初期化する。

失敗記録は `light_load/fx_force*`、`rigid_low_load/fx_force*` を保持した。成功記録だけを残す処理はしていない。

### Phase 2 / Phase 5部分試験 — 0.5 kg、Fxのみ

scene: `continue/rigid_low_load/`、ROS_DOMAIN_ID=71、IGN_PARTITION=amir_rigid_low。仮想質量・減衰は上記調整値。姿勢0.2 rad、DART CFM=.05/ERP=.2、固定把持、physics step=.002 s、ros2_control=250 Hz、Follower=100 Hz。URDF fingerprintは `f3853e44965dc8eca7fe2c2cd5a043d5902179b5d9c7f873276671c440273b12`。較正は同じ生成モデルの実測証跡を参照し、質量条件をcertificateへ明記。

|試験フォルダ|入力|結果|実測|
|---|---|---|---|
|fx_damped_force|自機Gへ+Fx 0.5 N、4 s|完走、FAULTなし|GのB系x変化+0.0241 mm、Fx誤差peak0.2322 N|
|leader_delay_01|Leader 1 mm/s、加速度0.01 m/s²、4 s、enable遅延0.1 s|完走・両側attached|GのB系x変化−2.6924 mm、Fx誤差RMS1.1059 N/peak5.1096 N|
|leader_delay_03|同1 mm/s、遅延0.3 s|**過大力FAULT**|enable前に停止。成功試験と同じ条件ではない|
|leader_delay_03_gentle|Leader0.25 mm/s、加速度0.001 m/s²、4 s、遅延0.3 s|完走・両側attached|GのB系x変化−0.5568 mm、Fx誤差RMS0.3454 N/peak1.4673 N|

Fx外力試験のmax dt=.010 s、入力age p99=[.010,.004,.004] s。0.1 s先行時のraw torque最大は4.4757 Nm（軸別ピーク）、最小関節余裕0.9692 rad。0.3 s低速条件のraw torque最大は4.1800 Nm、最小関節余裕0.9675 rad。これらraw torqueはS座標の6軸安全値であり、C系τzとは別物である。

独立評価プロセスのGTでは0.1 s試験のLeader x移動3.2948 mm、Follower台車xドリフト0.6040 mm、物体x移動3.2920 mm。台車指令ゼロでも接触反力によるドリフトがあり、「完全固定ベース」の理想条件とは扱わない。0.3 s低速試験では各0.7482/0.1905/0.7474 mm。FollowerはこれらのGTを一切購読しない。各 `evaluation_metrics.json` に両側attachedの受信確認を保存。

これによりFxの限定単軸応答を次軸試験の前提として記録した。**4軸全体のGate 2 / Gate 5や第一到達目標の達成ではない**。Fz無効時にも荷重変化があり、Fxのみの全身搬送へ外挿しない。

### 実controller指令の周期・補間観測

`leader_delay_01/evaluation.jsonl` には実際のJointTrajectoryとJointTrajectoryControllerStateを保存。指令headerは10 ms間隔、point horizonも10 ms。controller stateのmedian周期は12 ms。`reference.time_from_start`とstate headerから反映されているtrajectoryの開始stampを照合したところ、691指令中576個をstateから識別でき、初めて反映されたstateまでの観測遅延はmedian4 ms、p99/max8 ms。状態発行間に置換された指令は識別できないため、全指令の受理やハードウェア単独遅延を意味しない。reference-feedbackの最大誤差はJoint_3で0.0002217 rad。`analyze_trial.py` に計算手順を実装した。

### Fy追加の最初の試験とトルク監視

`fy_force/` はFx/Fy有効、+Fy 0.5 Nを4 s、settle3 sで完走したが、Joint_5の目標と実測差が約0.0032 rad、センサのJoint_5軸投影モーメントが約4.03 Nmへ到達した。実URDFのJoint_5 effort=4 Nmを超えるため、**完走だけで合格とはしない**。JointState effortは実出力が全軸NaNであり、これをトルク0として扱わない。

安全処理へ、URDF軸とF/T時刻のFKからセンサ軸投影モーメントを算出し、当該jointのURDF effortと比較する処理を追加。これは手首の伝達モーメントを監視する保守的な条件であり、全関節の重力・慣性を含む必要駆動トルクの検証ではない。`fy_short_force/` はこの新監視で較正時に拒否した。前の試験で残った荷重をbiasで隠して続行していない。`restore_fixture.py` はFollower停止中に、失敗試験の実測初期関節へ0.02 rad以内・2秒のactionで戻す独立したfixture復旧ツール。Followerの運転アルゴリズムには含めない。


### 既存摩擦把持モデルでの切り分け

固定把持の姿勢拘束と制御応答を分けるため、追加launchに `grasp_mode:=friction` を設け、既存 `cooperative_payload_friction` をそのまま選択可能にした。元のfixed/friction launch・モデルは保持する。この経路はDetachableJointを作らない。新 `GentleFrictionGrasp` は閉じ開始だけを上位から受け、各ロボットの状態を**そのロボットの指接触・指F/Tの鮮度と荷重だけ**で10 sim Hz判定する。相手側の荷重・pose・cmdは自機状態の判定に使わない。局所性・鮮度切れを実ROSノードのテストで確認した。

`friction_local/` と `friction_retry/` はGazebo pluginがURDF parameter応答待ちで止まり、RSPがservice送信timeoutを出した。独立probeで同じURDFの取得は成功したため、URDFが存在しないとは扱わない。インストール版と同じ [gz_ros2_control 0.7.20 source](https://github.com/ros-controls/gz_ros2_control/blob/0.7.20/gz_ros2_control/src/gz_ros2_control_plugin.cpp) のparameter future待機を照合した。根本原因をDDSだけと断定しない。

[Humble rmw_fastrtpsの公式設定](https://github.com/ros2/rmw_fastrtps/blob/humble/README.md)に従って **当該launchだけ** `RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS` とした `friction_async/` では、両側URDF取得・4 controller active・homeが成功した。ユーザーのシェル設定・DDS既定値は変更していない。送信モードを変えた試験の時間応答は別記録とする。

初期指目標3 Nでは片側のみ約4 Nで閉じが進まず、4指確認を通らなかった。目標を6 Nへ変更した比較では4指のfiltered荷重約[7.079,4.282,7.346,1.824] Nが安定し、支持台撤去に到達。**指のraw peak上限8 N、手首raw6軸上限、Joint_5伝達モーメント4 Nmは維持**。新launch引数 `contact_force_n` はこの比較の再現用。固定把持用certificateのGate 2を流用せず、Fxから再評価した。

`friction_async/launch.log` の旧版には親クラス由来の「attaching fixed joints」という文言があるが、この経路で固定jointは生成していない。生成worldにconstraint管理pluginはなく、payload SDFにも着脱plugin/jointはない。摩擦版の完了処理・文言を分け、現版では接触把持と明示する。

|摩擦版の試験|指令|実際のGのB系変化|結果|
|---|---|---|---|
|fx_force|+0.5 N、4 s|x=+0.37513 mm|完走、両側局所contact保持|
|fx_negative|−0.5 N、2 s|x=−0.18614 mm|完走、両側局所contact保持|
|fy_force|+0.5 N、3 s|y=+0.51618 mm|完走、手首軸伝達モーメントpeak0.21812 Nm|
|fy_negative|−0.5 N、2 sの予定|停止までy=−0.15471 mm|約1.1 sで**自機把持喪失FAULT**|

Fy正方向は最大関節追従差0.0001152 rad、空間ωz積分1.064e-5 rad。剛把持版より小さい手首反力で応答したが、正負両方向・保持を含むFy gateは未通過。

評価プロセスからFKのTCPを物体座標へ写したところ、Fy正方向試験中にFollowerの相対TCPが約1.314 mm変化し、負方向開始時には物体長手軸でx≈+0.61582 mに達していた（物体端は+0.600 m）。指形状はTCPより先にも延びるため、TCPが端を超えたことだけで接触なしとは判定しない。しかし次の局所contact喪失と整合する。これらはGTと最新関節受信による相対変位指標であり、パッドの直接滑りセンサではない。各 `evaluation_metrics.json` に算出方法・注意点を保存。Followerにはこの評価値を与えない。

### 把持挿入量の追加調査と停止したゲート

長手方向の余裕を増やすため、`grasp_inset_m` を10 mmから40 mm、25 mmへ変えた派生構成を各々新規起動した。各姿勢のURDF hashが変わるため、**それぞれ無把持fixtureで8極性を再較正**した。

- `friction_deep/`（40 mm）: 8極性gainは0.9999999998〜1.000001338。較正hash=`9d2c9ec00d3337f22c97f63a086287b422a058fff00215a1f5e1801bc91e514d`。接近はmotion_timeout。STL実頂点をcollision scale/originで変換したgripper_base_1のS系y上端は0.04199834 m。一方TCP y=.0795 m、40 mm挿入の名目物体端y=.0395 mはこの範囲へ入る。`palm_bounds.json` に実メッシュ境界を保存した。これは名目形状の重なりであり、全衝突link・接近失敗の唯一の原因を特定したものではない。運転試験は始まっていない。
- `friction_inset25/`（25 mm）: 8極性を再検証し、hash=`caa4873ba59c105f2a5e2d631c8dbc9bcda934948cb86dcd5a14b290890f888f`。この構成も接近motion_timeoutで、把持付きFollower試験へ到達しなかった。停止後のFollower GT x≈1.086995 m、接近目標x≈1.038528 m。静止raw F/Tは約F=[2.1722,.4403,−7.3e-7] N、τ=[.00123,−.00606,−.05241] Nm。したがって、この段階を手首過大力停止と混同しない。原因は未確定。`grasp_geometry.json`, `approach_timeout_*` を保存した。

現物モデルのcollisionを削除したり、未確認の受動回転jointを追加して成功条件を作る変更はしていない。**Fyの保持条件が成立しないためFz/τzの負荷試験とPhase 4へは進めていない**。

新 `defer_grasp:=true` はhome後に無把持較正用の待機状態を作る。較正後に `/experiment/start_grasp` (Trigger) で初期化を進める。旧版の25 mm実行では待機プロセス終了前のservice応答が届かず、CLIが応答待ちの間に初期化側は進んだ。現版は応答のため1 wall s待ってから終了する。独立ROS_DOMAIN_ID=98の実service clientとプロセス終了を検証し、両方exit=0・success=True（`start_gate_test/`）。25 mm構成の把持成立を再検証したものではない。

40 mm試験を中断した際、旧supervisorのfinallyが無効なROS contextへ停止指令を出してsummaryを保存できない問題も検出。中断後も結果を保存するよう修正し、ROS_DOMAIN_ID=99の実SIGINT試験でsuccess=false / experiment interruptedを確認（`experiment_interrupt/`）。未開始試験に成功summaryを作らず、当該2構成には `run_audit.json` で中断・未開始理由を記録した。

### 続行分の再現コマンド

```bash
source install/setup.bash
# 10 mm挿入・摩擦把持の構成。certificateはこのURDF/較正に対応する実測JSON。
RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS \
ROS_DOMAIN_ID=74 IGN_PARTITION=amir_friction_async \
ros2 launch amir_follower_control coop_transport.launch.py \
  headless:=true grasp_mode:=friction gentle_grasp:=true contact_force_n:=6.0 \
  posture_pitch_rad:=0.2 contact_compliance:=true payload_mass_kg:=0.5 \
  external_wrench_test:=true evaluation_logging:=true \
  config:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261016/continue/friction_async/fx.yaml \
  evidence_directory:=/absolute/path/to/new_evidence

# 実験CLIも同じROS_DOMAIN_ID/IGN_PARTITIONを設定する。
python3 src/humbleble_ws/amir_follower_control/experiments/run_local_trial.py \
  --output-directory /absolute/path/to/new_trial \
  --axis fx --duration 4 --settle-seconds 3
# 負極性: --polarity -1。FyはFxの実測gate記録を加えた設定へ明示的に切替。
# 外力は新しいjointの目標へ注入せず、物理pluginへWrenchを送る。

# deferred startup（新URDFなら再較正が必要）
python3 src/humbleble_ws/amir_follower_control/experiments/excite_wrist.py \
  --output /absolute/path/to/pulses.jsonl
PYTHONNOUSERSITE=1 python3 \
  src/humbleble_ws/amir_follower_control/experiments/analyze_evidence.py \
  /absolute/path/to/pulses.jsonl --urdf /absolute/path/to/amir2.urdf \
  --output-directory /absolute/path/to/calibration_analysis
# home/無把持較正を実際に完了した後のhandoff。応答待ちは有界にする。
timeout 10s ros2 service call /experiment/start_grasp std_srvs/srv/Trigger '{}'

# 試験終了・Follower DISABLEDを確認してからの解析用一時停止
IGN_PARTITION=amir_friction_inset25 ign service \
  -s /world/cooperative_transport/control \
  --reqtype ignition.msgs.WorldControl --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'pause: true'
# 再開はpause:false。active中の長いpauseはFollowerの安全停止対象。
```

25 mm/40 mmの接近失敗を、支持台撤去済みの運転実験へ数えない。挿入量を変えた新規姿勢は上記別の再較正結果を使う。元の10 mm certificateをhashだけ書き換えて代用しない。

### 続行分の最終検証・変更範囲

`continue/build_final.txt`: 新規2パッケージ＋BTの3パッケージbuild成功。既存underlayに同名BT packageがあるcolcon警告は残る。`continue/tests_final.txt`: 新規49件＋既存111件、**160 passed, 1 warning**。追加した回帰には零入力での不要運動防止、非指令pitchの抑制、協調加速度制限、実測姿勢でのFAULT保持、把持heartbeat、URDF effort監視、同名の重複publisher拒否、Phase 2を迂回するCモード拒否を含む。

台車回復の開始/停止閾値を明示パラメータへ出した（既定20/8 mmは維持）。小さい負荷用の1/.4 mmヒステリシスは数値テストのみで、実機モデルの回復成功は未実証。Cモードは台車単体較正に加え、4軸すべてのPhase 2証跡とrecenter有効化を要求する。Fxだけの証跡では統合運転を許さない。

BTは引き続きenable/disable/statusの上位管理のみ。accepted後にFOLLOWING/RECENTERING以外の状態が続く場合も失敗へ遷移するよう補強した。高速演算は独立Followerノード。BTを使った負荷搬送成功・通信遮断搬送はまだ検証済みではない。

続行の主な変更は `amir_follower_control` の姿勢生成・startup・局所把持adapter・配分/安全処理・実験/分析ツール・段階設定、`amir_follower_gazebo` の実constraint heartbeat/管理、既存 `robot_bringup.launch.py` の省略可能なURDF入力、BT上位状態監視、audit/report。既存の直進・回転・把持の制御アルゴリズムや元モデルを置換していない。以前からのユーザー変更・削除を復元/commitしていない。

### 途中集計のPhase判定（後続追記で更新）

|Phase|判定|実測で残る条件|
|---|---|---|
|0: 既存動作・構成|前回の限定baselineを維持、既存111テスト再通過|大距離・高速・GUI描画の完全確認は未実証|
|1: F/T・符号・時刻|無把持8極性、傾斜/挿入変更を含め較正成功|物理的な接触中心とmodel TCPの一致を保証しない|
|2: アーム4軸|**未通過**。Fx正負、低速Fx先行試験とFy正方向の応答を確認|固定把持Fyは4 Nm到達、摩擦把持Fy負方向は接触喪失|
|3: 台車単独|低速vx/vy/wzの独立試験は通過|荷重搬送への外挿なし|
|4: 全身回復|有効化せず|Phase 2保持条件が未成立|
|5: 4軸非同期搬送/BT|**未通過**。0.5 kg固定把持Fxで0.1/0.3 sの限定試験のみ|全軸・台車回復・BT成功・通信遮断搬送|
|6: 比較実験|生ログ/CSV/PNG/単位別指標を追加|同条件A/B/Cの反復比較・改善率・長時間安定性なし|
|7: 高周波化|実施せず|100 Hz位置streamingの実測範囲を超える保証なし|

**依頼全体は未完了**。安全制限を保ったFxの局所応答までは前進したが、4軸で把持を維持する条件と、台車による腕姿勢回復をGazebo上で示す第一到達目標には未到達。8 kgの静止モーメント、固定把持の姿勢拘束、摩擦把持の長手方向の保持と接近形状が次に解決すべき具体項目である。未確認の受動joint・mesh変更・把持点を前提に、後続ゲートを通過扱いにしていない。


質量表記の補足: fixedモデルの「8 kg」「0.5 kg」はpayload_linkの設定値。元モデルにはgrasp_r1/r2_link各0.01 kgもあり、fixed版のモデル合計は各8.02/0.52 kg。派生モデルでは主リンクの質量・慣性テンソルを変更し、補助linkは保持した。friction版は単一payload_linkなので合計0.5 kg。既存の実験metadataのmass_kgは主リンク値として読む。現版の初期化metadataにはtotal_model_mass_kgと範囲も保存する。これは実験後に質量や慣性を変更したものではない。


## 追加追記 — 摩擦版の初期化順序と把持力維持

終了確認中に、摩擦版では局所adapterが物体生成前からdetachedを出し、`prepare_payload` の実行より先にapproachが進む競合を特定した。配置計算が「実測現在位置＋接近距離全量」を使うため、先に動いた分だけ傾斜が変わる。旧実行の `payload_initialization.json` は指定0.2 radに対して、friction_async=0.20928217、40 mm=0.21024091、25 mm=0.21078927 rad。一方、固定版は0.20000061 radだった。

摩擦版は物体・支持台の生成成功後にapproachを起動する順序へ変更。予測軸角がpaired postureと1 mrad以上違う場合も初期化を拒否する。実URDFによる「静止時の配置成功／既に25 mm進んだ入力の拒否」を2件回帰テスト化（`placement_regression.txt`）。

`friction_ordered/` は同じ25 mm挿入・URDF hashのまま、配置角0.2000007358 rad、両台車の0.11 m接近完了を確認した。従って25 mmの接近失敗を幾何干渉だけと断定しない。40 mmの名目STL重なりの記録は別に保持する。

### 順序修正後に検出した別の制約

`friction_ordered/fx_positive`, `fx_negative` は±0.5 Nの2 s入力＋1 s整定を完走し、正しい方向を確認。一方 `fy_positive_v2` は約1.2 sでlocal grip guardによる停止。追加した指F/Tログでは、**両台車の右指raw絶対値が約8.4 Nへ増加**していた。接触喪失と荷重条件逸脱を同じstate=falseで停止させているため、FAULTの「grasp loss」だけからパッドが離れたと断定しない。

旧版は接触検証後のグリッパ閉じ量を凍結していた。摩擦版だけに、既存 `holding_recovery_position` を使う自機局所の10 Hz保持処理を追加した。両側の自機接触・指F/T・Gripper位置が新鮮なときだけ、目標5 N付近へ調整する。欠測・接触なしでは補正しない。raw>8 Nでは閉じを継続せず少し開く。これはグリッパの微小調整であり、アーム/台車の運転権は取得しない。旧fixed経路は凍結動作を維持する。

最初の保持設定（position gain=.000025、max step=.00005 rad、周期.1 s）の `friction_hold/` はFx正負を完走。Fx正方向時の指raw絶対Fxピークは、amir1 left/right=3.7662/6.6634 N、amir2 left/right=3.3215/6.1150 N。しかしFy正方向は約1.7 sで再び停止した。`launch.log` の追加診断では**両指接触は継続**し、filtered/rawが約8.1/8.2 Nへ上昇していた。保持速度が荷重増加に追いつかなかったため、これを不合格として保存した。

次の `friction_hold_fast/` は目標5 Nを維持し、gain=.00015、max step=.0003 rad、周期.1 sとした。最大補正速度.003 rad/sは、既存の接触探索時の.004 rad/sより低い。指8 Nの判定、手首raw6軸判定、Joint_5の4 Nm判定は変更していない。これら保持パラメータは明示launch引数とROS parameterで再現可能。実験結果は以下に追記する。

なお、pause中にFollowerだけ再起動した最初のFy実行は、controller managerの発見完了前に較正へ入りFAULTとなった。較正serviceがactive/type照合完了前には運転状態へ入らず再試行可能な応答を返し、supervisorもこの応答だけを有界に再試行するよう修正した。他の安全拒否・FAULTを自動resetしてはいない。

BTの時間指定終了も、disable serviceを投げた直後にSUCCESSとせず、応答とDISABLED状態を待つよう変更した。高速制御や運動指令は引き続き独立Followerが担当する。

## 2026-10-17 JST 再開 — 4軸単軸ゲートの確認

以下は上記途中集計を更新する実測結果。`gazebo_evidence/20261016/continue/friction_hold_fast/` の正負8試験について、supervisor summary、controller JSONL、解析metricsと局所把持stateを確認した。すべて2 sim秒加力＋1秒整定、試験間はDISABLEDでworldをpauseした。FxのみからFy、Fz、τzを一軸ずつ追加し、各正負合格後にのみ次のcertificateを生成した。

条件: 既存摩擦版0.5 kg（単一link、合計も0.5 kg）、姿勢0.2 rad、挿入25 mm。初期接触目標6 N、保持目標5 N、gain=.00015、最大補正.0003 rad/.1秒。物体生成後にapproach。M=[50,50,50,20]、D=[1500,1500,1500,400]、K=[20,20,20,2]。指8 Nの安全判定とJoint_5の4 Nmを含む手首raw制限は維持。

|入力（各2秒）|正方向の実測応答|負方向の実測応答|正/負のJoint_5伝達モーメント最大 Nm|
|---|---:|---:|---:|
|Fx ±0.5 N|x +0.15395 mm|x −0.15382 mm|0.00522 / 0.00522|
|Fy ±0.5 N|y +0.33318 mm|y −0.33627 mm|0.29840 / 0.24621|
|Fz ±0.5 N|z +0.32356 mm|z −0.32274 mm|0.04600 / 0.04203|
|τz ±0.1 Nm|∫ωz dt +0.19323 mrad|∫ωz dt −0.16832 mrad|0.24389 / 0.21043|

並進は実測qのURDF FKから得たGのB座標差、回転は実測dqとJacobianによる空間ωzの積分である。Euler yaw差と混同しない。各 `*_positive/analysis/metrics.json`、`*_negative/analysis/metrics.json` に力/モーメント別peak・RMS、末尾0.5秒のpeak-to-peak、関節追従誤差・余裕を保存。8試験ともFAULTなし、両機の局所grasp stateはattachedを維持、制御dt最大0.01秒。単軸Gate 2を**この入力・短時間・負荷条件に限定して通過**とする。連続4軸搬送や大負荷の安定性へ外挿しない。

`calibration_4axis_passed.json` に各実測ファイルを列挙。URDF SHA256は `caa4873ba59c105f2a5e2d631c8dbc9bcda934948cb86dcd5a14b290890f888f`。センサの8極性較正は同一URDFの `continue/friction_inset25/`、台車単独較正は `continue/tilted_calibration/base_axes/`。初期homeや別把持方式のhashへ書き換えて利用していない。

2026-10-17の再buildは `gazebo_evidence/20261017/build.txt` に3パッケージ成功を保存。回帰結果は `tests.txt`: **164 passed, 1 warning**（新規53＋既存111）。把持保持パラメータのNaN/過大補正速度拒否も含む。

### 全身回復の再開構成

`gazebo_evidence/20261017/recenter/` に新規起動。同一URDF hash、配置pitch=0.2000007358 radを確認。ROS_DOMAIN_ID=80、IGN_PARTITION=amir_recenter_20261017、RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS。`c.yaml` は4軸certificateを参照し、mode=C、recenter start/stop=1/.4 mmを明示する（既定20/8 mmは変更しない）。

起動時amir2のarm spawnerがcontroller manager parameter応答待ちで停止し、Gazebo側にもresponse timeoutが出た。対象PIDだけをSIGINTで止め、同じ型・params_fileでspawnerを再実行してactive化（`arm_spawner_retry.txt`）。これは搬送成功ではなく初期化回復の記録。`follower_node_info.txt` は自機F/T・関節・encoder odom・局所grasp・clockだけの購読を再確認。Leader pose/cmd、world GTは購読していない。

追加の `run_bt_trial.py` は上位enable/disableの1秒静止試験、`analyze_recenter.py` は実測FKの回復量と、発行した関節指令・台車G点寄与・配分残差の整合を評価する。これらの実行結果と全身回復の判定は以下に追記する。

### Cモード: Leader先行0.3秒、Fx追従後の台車回復

`recenter/c_leader_delay03/summary.json`: 最大1 mm/s、加速度0.001 m/s²、Leader動作6秒＋静止10秒を完走。予定先行差0.3秒に対し、実測Leader encoder |vx|>10 µm/s→最初のFollower arm指令は**0.296秒**。非同期開始の試験でありネットワーク伝送遅延を与えた試験ではない。

`recenter_metrics.json`: 最初の運転中FKサンプルからの水平変位は最大1.13519 mm、末尾0.22683 mmへ**80.02%減少**。RECENTERINGは539サンプル、末尾FOLLOWING。台車body vxの指令/encoderピークはともに0.34056 mm/s。G点の台車寄与を含む `J_a*qdot_cmd + J_b*u_b = v_adm − residual` の再構成誤差は並進最大9.8e−15 m/s、回転2.3e−15 rad/s。実測dq・encoderでのタスク残差RMS(x)=1.83e−5 m/sで、指令上の恒等式と実際の追従誤差を区別して保存した。

`analysis/metrics.json`: FAULTなし、Fx偏差peak=0.84904 N/RMS=0.44218 N、Joint_5伝達モーメント最大0.00929 Nm、最小関節余裕0.97222 rad。センサage p99=10 ms、関節/odom age p99=4 ms、制御dt最大10 ms。`analysis/control.csv` と `response.png` はこの実ログの抽出・描画。

`evaluation_metrics.json`: 両機grasp stateはattachedを維持。独立GTではLeader world x=+4.62473 mm、Follower台車=+1.78654 mm、物体=+1.17332 mm、物体高さ−0.43645 mm。物体に対するTCP座標変化はLeader側3.46983 mm、Follower側0.91008 mm（接触滑り・変形・非同時刻近似を含む指標）。従って**局所力覚による短時間の腕吸収と台車回復は実証したが、物体がLeaderと同量移動する長距離の無滑り搬送を実証したとはしない**。

### BTの初回時刻・停止確認

初回 `bt_stationary/` はREADYのままBTが早期失敗。ROS時刻未受信時の0をservice discovery期限の始点に使うと、最初の/clockで期限を越えてしまう経路を修正した。`FollowerCompliantCarry` は最初のsim時刻を待って期限を開始する。加えて、非運転READY/CALIBRATINGでdisableを受けたときはDISABLEDへ遷移する（FAULTラッチは維持）。後者は3状態の回帰テストを追加。

修正後 `bt_stationary_v2/summary.json` はreturncode=0、状態READY→FOLLOWING→STOPPING→DISABLED、duration=1 sim秒の上位管理を実測した。BTがdisable応答とDISABLEDを確認してからSUCCESSになる。試験supervisorはarm/baseのmotion publisherを持たない。これは**静止時のBT handshake試験**であり、BTによる4軸搬送成功ではない。`build_bt_clock.txt` に修正後build、`tests_after_disable.txt` に **167 passed, 1 warning** を保存。

### 横方向とyawの全身回復

`c_fy_positive/`: Fy=+1 Nを4秒、整定10秒、4軸有効・Cモード、開始/停止閾値1/.4 mm。水平変位は1.25622→0.24160 mm（80.77%減少）、台車vy peak=0.37686 mm/s、wz peak=0.05442 mrad/s、末尾FOLLOWING。Fy偏差peak=.98976 N/RMS=.51690 N、Joint_5モーメント最大.35565 Nm、FAULTなし・両機grasp維持。負荷伝達に伴うτzも有効なため、完全な純並進応答とは称しない。物体に対するTCP座標は両機とも約3.15 mm変化しており、この長めの試験でも滑り/変形指標を併記する。

`c_tz_positive/`: τz=+0.1 Nmを15秒、整定10秒。小さな回転入力で回復を観測するため、**この試験だけ** `c_yaw.yaml` で開始/停止閾値.4/.16 mmへ変更（yaw重み.2 m/radは同じ）。相対yawの指標は最大1.28672→末尾.03133 mrad、97.57%減少。台車wz peak=.38601 mrad/s。G点オフセットによる台車y速度寄与peak=.19091 mm/sを含めてアームへ逆補償し、指令再構成誤差は並進<1e−14 m/s・回転<2.3e−15 rad/s。

このyaw試験もFAULTなし、Joint_5モーメント最大.25677 Nm、最小関節余裕.97398 rad、両機grasp維持。末尾は水平変位.17278 mmが停止閾値.16 mmをわずかに上回り、RECENTERINGのまま。yaw回復と、全成分での回復終了は区別する。物体に対するTCP位置変化はLeader側1.663 mm/Follower側3.669 mm peak。各ディレクトリのsummary、analysis/metrics.json、recenter_metrics.json、evaluation_metrics.json、CSV/PNGを保存。

### 8 kg摩擦版の負荷ゲート（不合格）

`gazebo_evidence/20261017/friction_8kg/` は同一姿勢・25 mm挿入・保持設定で、主リンク/合計8 kgを別domain=81/partition=amir_friction_8kg_20261017で実測した。センサ較正は同一URDFの無把持証跡を参照し、**負荷Phase 2の合格軸は空へ戻した**。0.5 kgのアドミッタンス合格を8 kgへ流用していない。

両側の接触確認後、支持台を撤去すると局所把持荷重条件を逸脱。sim=106.3秒の診断は右指rawがamir1=37.81 N、amir2=37.23 N、左指は約.01 N。過去時刻の両側contact検出は残っていたが、荷重判定でstate=falseとなった。Followerは較正中に `own grasp not attached` でFAULT、**加力・追従指令の開始前に停止**した。`fx_positive/summary.json` のsuccess=falseとworld pause結果を保存。8 Nの判定や関節許容値は引き上げていない。

参考として停止直後の手首rawは F=(39.946,10.295,.0039) N、τ=(−.0023,.0037,−2.387) Nmだった（センサ座標、評価ログの最後の受信値）。固定拘束版の静止14.64 Nmとは別条件であり、今回の不合格理由は局所指荷重。8 kgの安全な把持維持は未達、0.02/0.05/0.10 m/sへ進める条件も成立しない。

### 新規0.5 kg初期状態での0.1秒先行・F/T途絶

`gazebo_evidence/20261017/final_fixture/` をdomain=82、partition=amir_final_fixture_20261017で新規起動。同一C設定、質量.5 kg、把持/保持条件。`c_leader_delay01/` は予定先行差.1秒、最大1 mm/s、加速度.001 m/s²、6秒＋整定10秒で完走。実際のLeader encoder→Follower初回指令差は**.082秒**（予定差と区別）。水平変位1.13519→.22620 mm、80.07%減少、末尾FOLLOWING、両機grasp維持。Joint_5モーメント最大.00586 Nm、関節余裕最小.97222 rad。

独立GT: Leader x=+4.62511 mm、Follower台車=+1.78869 mm、物体=+1.17433 mm。先の.3秒試験と同様、物体がLeaderと同量移動してはいない。Gazebo自身の `WorldStatistics.realTimeFactor` を `gazebo_stats.jsonl` に記録し、試験窓801サンプルのmin/median/max=.1508/.1958/.2039（`gazebo_rtf_summary.json`）。物理step=.002秒、update_rate指定500 Hz、controller250 Hz、F/T/独立Follower100 Hz。シミュレーション時間の周期とwall時間を区別する。

`final_fixture/wrench_dropout/` は初期化済み静止状態で自機F/T bridgeだけをSIGSTOPし、最後にSIGCONTで復旧する試験。PIDは実cmdline・namespace・ROS_DOMAIN_IDを照合してから指定し、joint/odom/指センサ/時計は止めない。sim=118.12で停止、Followerログは118.14に `stale or skewed local state` でFAULT（20 ms）、評価側statusでの観測は118.15（30 ms）。台車指令は零、bridge再開後もFAULTを維持。Followerはグリッパcommand publisherを持たない。これは**F/T経路の途絶試験**であり、存在しないLeader→Follower通信の伝送遅延試験ではない。

この前のyaw後fixtureでの `recenter/wrench_dropout/`, `wrench_dropout_v3/` は、較正中のJoint_4速度が.01 rad/sの条件を超えて開始前に停止した。`stationary_probe.jsonl` でもpeak=.01242 rad/sを観測。較正前の連続静止待ちを追加したが、未来の較正区間中の静止を保証するものではなく、較正中の拒否は保全した。`wrench_dropout_v2.log` は補助コードのstamp helper import誤りで起動前失敗し、修正・3件の静止window回帰を通過後に新規fixtureで上記成功を得た。失敗を通信途絶の検証数へ含めない。

F/T途絶で意図的に作ったFAULTは、bridge復旧と状態を確認後、CLIの明示resetを実施（`reset_after_intentional_dropout.txt`）。supervisorやBTがFAULTを自動解除する経路は追加していない。

`final_fixture/c_fz_positive/` はC・全4軸有効のまま+.5 N×2秒＋整定1秒を完走。URDF FKのz変位+.32428 mm、Joint_5モーメント最大.00529 Nm、台車vx/vy/wz指令は零。Fz入力に台車z速度を割り当てない実装を実測と照合した。両機grasp維持。

### 再開分の実行コマンド

新規sceneの実行条件（既存buildの `source install/setup.bash` 後）。domain/partition/出力ディレクトリは各節の値に合わせる。以下はfinal_fixtureの起動:

```bash
RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS ROS_DOMAIN_ID=82 \
IGN_PARTITION=amir_final_fixture_20261017 \
ros2 launch amir_follower_control coop_transport.launch.py \
  headless:=true grasp_mode:=friction gentle_grasp:=true contact_force_n:=6.0 \
  holding_force_n:=5.0 holding_position_gain:=0.00015 \
  holding_max_step_rad:=0.0003 holding_interval_s:=0.1 \
  grasp_inset_m:=0.025 posture_pitch_rad:=0.2 contact_compliance:=true \
  external_wrench_test:=true evaluation_logging:=true payload_mass_kg:=0.5 \
  config:="$(pwd)/gazebo_evidence/20261016/continue/friction_hold_fast/c.yaml" \
  evidence_directory:="$(pwd)/gazebo_evidence/20261017/final_fixture"
```

別端末でも同じsource/domain/partition/RMW設定を指定。実験スクリプトは `src/humbleble_ws/amir_follower_control/experiments/` にある。

```bash
# 使用sceneのnamespace・環境を合わせて実行
python3 src/humbleble_ws/amir_follower_control/experiments/run_local_trial.py \
  --output-directory gazebo_evidence/20261017/final_fixture/c_leader_delay01 \
  --stimulus leader --delay .1 --duration 6 --speed .001 \
  --acceleration .001 --settle-seconds 10 --wait-startup-s 360
# domain=80のrecenterでは上と同じ軌道、--delay .3を使用
# Fy: --axis fy --amplitude 1 --duration 4 --settle-seconds 10
# yaw: c_yaw.yamlへ再起動後 --axis tz --amplitude .1 --duration 15 --settle-seconds 10
# Fz: --axis fz --amplitude .5 --duration 2 --settle-seconds 1
python3 src/humbleble_ws/amir_follower_control/experiments/run_bt_trial.py \
  --output-directory gazebo_evidence/20261017/recenter/bt_stationary_v2
# PIDは実行中の自機bridgeのものを照合。90657は今回の実測時のPID。
python3 src/humbleble_ws/amir_follower_control/experiments/test_wrench_dropout.py \
  --bridge-pid 90657 --output-directory gazebo_evidence/20261017/final_fixture/wrench_dropout

# 解析例: controllerログ・実生成URDF・supervisorの試験窓を指定
PYTHONNOUSERSITE=1 python3 \
  src/humbleble_ws/amir_follower_control/experiments/analyze_control.py \
  gazebo_evidence/20261017/final_fixture/follower.jsonl \
  --urdf gazebo_evidence/20261017/final_fixture/amir2.urdf \
  --trial gazebo_evidence/20261017/final_fixture/c_leader_delay01/summary.json \
  --output-directory gazebo_evidence/20261017/final_fixture/c_leader_delay01/analysis
python3 src/humbleble_ws/amir_follower_control/experiments/analyze_trial.py \
  gazebo_evidence/20261017/final_fixture/c_leader_delay01
```

試験後はdisable完了を待ってから、既述のworld control serviceでpause=true。次試験はpause=false。各実行は `timeout -s INT` で有界にした。試験間のpauseを含めた実時間を安定性評価へ加えていない。

### 再開分の到達点と残課題（2026-10-17 JST）

Fz負方向も `final_fixture/c_fz_negative/` で−.5 N×2秒＋1秒を追加実測。z変位−.32470 mm、FAULTなし、両機grasp維持。評価ロガーに実Twist全6成分を追加し、300 commandサンプルのvx/vy/vz/wx/wy/wzはすべて零だった。Fzに台車上下運動を要求していないことを、発行topicでも確認した。

|Phase|今回までの判定|実証範囲・残課題|
|---|---|---|
|0: 既存構成・動作|限定baselineを保全|実構成audit、前回の短距離直進/指定点回転、既存111テスト。今回の既存動作のlive再試行や大距離・GUI描画確認は行っていない|
|1: センサ符号・座標・時刻|較正済み|実URDF・8極性外力・時刻補間・raw監視。物体実接触中心とTCPの一致を保証しない|
|2: アーム4軸|**限定条件で通過**|.5 kg摩擦、Fx/Fy/Fz ±.5 N、τz ±.1 Nm、各2秒＋1秒。長時間・8 kgへ外挿しない|
|3: 台車独立|低速vx/vy/wz通過|既存の実測較正を参照。encoderとGTを別記録|
|4: 全身回復|**小変位のFx/Fy/yaw回復とFz正負を実証**|G点台車速度の差引き、実測姿勢回復、荷重/把持維持。yaw後は水平成分が停止閾値外でRECENTERING継続。限界近傍・大変位・長時間の安全性は未実証|
|5: 非同期搬送・BT・途絶|部分検証|Fxの予定先行.1/.3秒（実測.082/.296秒）、静止BTの終了handshake、F/T経路途絶時の停止ラッチ。4軸すべてのLeader軌道・BT搬送・監督通信故障は未実証|
|6: 比較・分析|実ログ/CSV/PNG・単位別指標を保存|A/B/Cは実装済みだが同一条件の反復比較・改善率・統計的成功率・無滑り搬送は未実証|
|7: 高周波化|未実施|100 Hz sim-time Python nodeで検証。実時間保証・200–500 Hz移行・ネットワーク遅延注入は未実証|

**第一到達目標の「Leader先行→自機F/Tで腕が吸収→台車で姿勢を回復」は0.5 kgの短時間Fx条件で確認した。依頼全体の8 kg・連続4軸搬送・比較実験は未完了。** 8 kgの負荷移行では指荷重が大きく不均衡となり、現在の安全条件を満たさない。0.5 kgでもTCP対物体座標が数mm変化しており、把持方式・実接触の拘束/滑り、局所保持による荷重変動を引き続き解決する必要がある。安全閾値を根拠なく上げたり、world GTをFollowerへ渡して成功させたりはしていない。

較正後の微小なグリッパ調整もF/Tの固定biasを変え得る。特に長いyaw試験後の較正は静止条件で拒否された。自機FKだけでは物体全体のworld傾斜や各接触点の真の滑りを直接観測できず、それらは独立GT評価の範囲。関節effort stateはNaNなので、F/Tセンサで観測できるJoint_5以外のトルクを検証済みとはしない。

最終検証: `gazebo_evidence/20261017/build_final.txt` の3パッケージbuild成功、`tests_final.txt` は **170 passed, 1 warning（追加59＋既存111）**。最後の評価用Twist記録追加後もPython compileとdiff/新規ファイル空白チェックを確認。RTF/生荷重/開始差/把持指標は実ログから算出し、架空の成功率は記載していない。

再開分のソース変更: `amir_follower_control` の局所把持保持パラメータ検証、supervisorのcontroller発見/実測静止待ち、READY/CALIBRATING取消時のDISABLED遷移、BT試験・F/T途絶試験・回復解析・全Twist評価ログ、対応する回帰テストとREADME。`coop_transport_bt` の時計受信待ち・service発見・disable応答/状態確認。独立高速制御とBTの上位管理という分担は維持。既存の直進・指定軸回転・把持アルゴリズムや元の8 kgモデルを置換していない。実験用派生SDF・生成URDF・証跡JSONは各evidenceディレクトリに分離した。

試験一覧は `gazebo_evidence/20261017/verification_summary.json`（成功・失敗とも保存）。終了時はDISABLED/pauseを確認してから自分のlaunchを終了し、残った自分のGazebo PIDだけを終了した。今回起動した対象ROS/Gazeboプロセスの残留がないことを確認。既存の未コミット変更・削除は復元もcommitもしていない。

### ユーザー回答と指荷重座標の追加診断

指の許容荷重・グリッパの許容トルクについて、ユーザー回答は**仕様値なし**。現行8 Nは接触探索・局所把持判定の**暫定試験値**であり、メーカー定格・実機の許容荷重として扱わない。生成URDFのGripper effort=1.4 Nm、および初期化actionのmax_effort=.8 Nmもモデル/コマンドの設定値であり、実機定格や実トルクの計測結果ではない。これらを一定の腕長で割って指先の許容Nへ換算しない。制御の閾値・保持設定・較正証跡は変更していない。

8 kg不合格時の記録済みJointState・評価GTの姿勢と実生成URDFを用い、指F/Tの座標を追加診断した。実センサはleft_inner_front_joint→finger_left_1、right_inner_front_joint→finger_right_1、frame=child。全関節のFKは既存ArmURDFのTCP変換との一致を照合した。これは**終了済みログのオフライン解析**であり、GTをFollowerへ与える変更ではない。

再現:

```bash
source install/setup.bash
python3 src/humbleble_ws/amir_follower_control/experiments/analyze_pinch_orientation.py \
  gazebo_evidence/20261017/friction_8kg --at-sim-time 106.3
```

結果は `friction_8kg/pinch_orientation_analysis.json` と同名txt。選択した関節受信時刻はamir1=106.186秒/amir2=106.218秒、評価GT受信は106.178秒（同時刻較正データとしては使用しない）。各指センサX軸とworld鉛直の内積絶対値は.97952〜.98007。現在のJoint_5≈π/2の把持は、8 N判定に使う軸がほぼ鉛直を向いている。

等分支持・主把持面のみの静力学試算では、各端の重量支持成分は `8 kg × 9.81 / 2 × |sensor_X・world_Z|` = **38.44〜38.46 N**。これは支持台撤去時の約37 Nという観測と整合する。ただし動的反力・接触面の形状・端部モーメントを再構成した値ではなく、許容荷重でもない。現在の把持方向では重量支持が指の監視成分へ大きく入るため、単なるゲイン調整だけで上下の荷重を8 N以下にできると判断しない。

同じ実測アーム姿勢からJoint_5だけを0にした**FK上の候補**も計算した。G点位置差は両機とも0、4×5 Jacobianはrank=4・最小特異値≈.08436を維持し、gripper X軸のworld鉛直成分は約1〜3e−8となった。これは把持方向の見直しを検討するための幾何結果に限る。物体断面の向き、開口幅、支持台配置、全指接触、F/T符号と負荷試験は未検証であり、この候補の運転設定・certificateは作成していない。旧姿勢の合格証跡を流用せず、変更する場合はPhase 1から再検証する必要がある。

今回の追加変更はオフライン解析スクリプトと文書のみ。センサ全体の3D反力や実接触点からのトルクを、仕様のない実機許容値と混同しない。8 kgは引き続き不合格、0.5 kgの既測定範囲を維持する。

## 2026-10-17 続行 — 横方向からの把持候補

前節のFK候補を、既存既定値を保持した追加引数 `pinch_orientation:=lateral` として実装。傾斜姿勢・摩擦把持の追加sceneだけで使用可能とし、Joint_5=0、物体roll=0へ対応させた。既定verticalは従来のJoint_5≈π/2・物体roll=π/2のまま。元のURDF/SDFモデルや既存直進・指定軸回転・把持アルゴリズムは置換していない。

`prepare_payload` は物体断面の回転を考慮して支持台高さを計算する。roll=0では高さ方向断面80 mm、roll=π/2では30 mmになるため、以前の固定15 mm半厚を使い回さない。生成metadataへ物体roll・支持台中心/法線を保存。実URDFを用いた回帰で、両把持方向のG点・4軸rankと、実際に生成したbox全8頂点の底面が支持台上面に一致することを検証した。接近開始済み入力を拒否する回帰も両方向に適用。

`gazebo_evidence/20261017/lateral/build.txt`: Python package build成功。`geometry_tests.txt`: 10 passed。`tests_all.txt`: **175 passed, 1 warning（追加64＋既存111）**。

### 新しい姿勢でのPhase 1再較正

`lateral/low_load/` をROS_DOMAIN_ID=83、IGN_PARTITION=amir_lateral_low_17、RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUSで起動。元と同じM/D/K、指8 N、Joint_5の4 Nmなどの安全条件を維持し、`defer_grasp:=true` でhome後の無把持状態に停止。`excite_wrist.py` で±Fx/Fy/Fz=.5 N、±τz=.05 Nmの物理較正を新たに実施した。

新URDF hashは `a91c7ab6bba129ee567f0ba5e42066418755575448fd16757c709f4aa8e406a0`。実際の姿勢は両機ともJoint_5=0、G点と4×5 Jacobianのrank=4を保持（σmin≈.08436）。`calibration_analysis/summary.json`: 正負8極性のgainは1.000000〜1.0000014、符号+1、実header `amir2/Joint_5/wrist_ft_sensor`。raw/関節/入力ログは `pulses.jsonl`、解析CSV/PNGも同ディレクトリに保存。旧姿勢のhashを書き換えるだけの証跡流用はしていない。

`calibration.json` のPhase 2合格軸は空から開始する。台車の構造・controllerは変えていないため、独立台車較正の既存証跡を参照するが、新たな負荷・把持姿勢の応答を合格へ流用しない。無把持較正の完了後にのみ `/experiment/start_grasp` をTriggerし、0.5 kg物体の配置・接近・把持へ進める。以降の実測結果は以下へ追記する。

### 横方向0.5 kgの単軸試験と回復

接近・把持は成立し、初期の指filtered荷重はamir1=5.767/5.698 N、amir2=5.576/5.505 N（left/right）。`low_load/` のFx/Fy/Fz正負は各.5 N×2秒＋1秒整定でFAULTなく完走し、両機grasp維持。各試験の実測FK変位は順にFx +.14903/−.14894 mm、Fy +.28971/−.26933 mm、Fz +.33916/−.34185 mm（整定終了までの差）。

最初のτz正方向（.1 Nm×2秒＋1秒）はprocessとして完走したが、末尾.5秒の偏差p-p=.011856 Nmが、今回明示した「入力の10%=.01 Nm以下」の整定判定を超え、不合格のまま保存。判定値は緩和せず、正負とも整定区間を3秒にして再試験した（`tz_settle_positive/`, `tz_settle_negative/`）。

再試験の加力終了時∫ωz dtは正+.22856 mrad/負−.14865 mrad、末尾p-pは.001933/.001331 Nm。負方向は除荷後に戻り、試験終了時の積分は−.00858 mradだった。終了時の残留変位だけを符号判定に使うと、正常な除荷後の戻りを誤って扱うため、解析へ**加力終了時の実測変位/ωz積分と、整定終了時の値を別々に追加**した。入力中の正負応答と除荷後の低変動を確認し、`calibration_tz_passed.json` を作成。負荷・姿勢・各試験の時間範囲をcertificateへ明記した。

`low_load/c_leader_delay03/`: 横方向把持でも、全4軸合格後にCへ移行し、Leader最大1 mm/s・加速度.001 m/s²・6秒＋整定10秒、予定先行.3秒を完走。実測差.296秒、水平変位最大1.05936→末尾.24267 mm（77.09%減少）、台車vx peak=.31781 mm/s、末尾FOLLOWING。両機grasp維持、配分の指令恒等式誤差<1e−14 m/s。

独立GTではLeader x=+4.65558 mm、Follower台車=+1.53774 mm、物体x=+3.25522 mm、物体高さ−2.51275 mm。TCP対物体の変位peakはLeader側2.881/Follower側2.909 mm。これは単発の姿勢条件変更試験であり、前条件との統計的改善率や無滑り搬送成功とはしない。CSV/PNG、`recenter_metrics.json`, `evaluation_metrics.json` に実測を保存。

### 横方向8 kg: 荷重制約とリーチ

`lateral/eight_kg/`（domain=84）では同じリーチ約.475 mのまま8 kgを試験。初期指荷重はamir1=5.441/5.756 N、amir2=6.175/5.956 Nで成立し、以前の鉛直把持の約37 Nという初期条件は回避した。しかし最初のFx正方向はsim=92.36秒に `arm command tracking discontinuity` で停止。最後の追従誤差はJoint_2≈.03992 rad、dq≈−.0660 rad/sで増加中だった。

実測手首wrenchとURDFのセンサ上流の質量/重心からのオフライン静力学推定はJoint_2≈−22.52 Nm、URDF effort=22 Nm（`quasistatic_load_snapshot.json`）。実駆動トルクの計測ではないが、モデル上限と関節のずれが整合した。上限を上げたり追従誤差を許容拡大したりせず、リーチ変更を検討した。旧実測wrenchを同じ手首方向のまま与える姿勢計画では、.40 mリーチで両機Joint_2荷重は約17.6〜17.7 Nmとなる（`reach_load_comparison.json`、新規実測とは区別）。

追加 `arm_reach_m:=0.40` は傾斜・横方向把持sceneだけで有効。既定0は元のリーチを維持。G点高さ・物体軸は保ち、台車の初期位置を合わせて再計算する。短い姿勢もURDF制限内かつrank=4（σmin≈.07296）。`short_eight/`（domain=85）で**新URDF hashの無把持8極性較正を再実施**し、負荷の合格軸は空から開始した。

この8 kg短リーチではFx正負とFy正方向を完走した。次のFy負方向は加力前の較正中に自機grasp条件で停止。sim≈137.7秒のLeader側指raw=8.20/8.44 Nの瞬間ピーク、その後Follower側指荷重が約0へ低下し、Leader側には大きな反力も出た。接触の履歴Boolと荷重維持を混同せず、`fy_negative/summary.json` は不合格。Fz/τzやCを有効化していない。

### 静力学推定による追加安全監視

Followerの入力制限はそのまま、自機F/T・同時刻q・URDFのみで全5軸の静力学荷重を推定する処理を追加した。手首の下流は測定wrenchを使い、その上流のarmリンク・固定取り付け質量だけを重力項として加える。グリッパや搬送物を二重加算しない。監査済みworldのgravity=(0,0,−9.81)と平面台車を前提にし、**上流の慣性・摩擦を含む実トルク計測ではない**。

`quasistatic_joint_load_Nm` を生wrenchと同じ時刻で記録し、いずれかがURDF effortを超える場合はbiasで消さず較正前からFAULT。既存のJoint_5直接監視も残す。解析にはモデル荷重peak/effort余裕を追加し、古いログに値がない場合はnullとする。0.5 kg C試験のモデルpeakはJoint_2=4.69547 Nmだった。

有限差分の重力ポテンシャル・外力の仮想仕事との照合6姿勢、固定側方質量の寄与、センサ下流の二重加算防止、raw上限内でも上流Joint_2を超える負荷の較正前拒否、短リーチ姿勢を回帰化。`tests_static_guard.txt`: **185 passed, 1 warning（追加74＋既存111）**。JointState effortがNaNという未解決点を、実トルク計測済みとは言い換えていない。

### 接触設定の切り分け

`short_eight/robot_converted.sdf` と `converted_friction.json` は実生成URDFを `ign sdf -p` したもの。左右各9 collisionすべてmu=mu2=10を確認した。摩擦設定の一部欠落を原因と決めつけない。DART接触のsoftnessとグリッパ保持過渡を次に切り分ける。

追加 `contact_cfm` は既定.05を維持し、有限の1e−4〜.1に制限。`stiff_eight/`（domain=86、partition=amir_lateral_stiff_17）では同じ8 kg/.40 m姿勢でCFM=.01、保持gain=.00003、max step=.00006 rad/.1秒を試験した。8 N判定と腕のURDF制限は維持。初期接触目標6 Nでは探索過渡が続いたため、許可範囲内の3 NへROS parameterで下げ、約2.0〜3.5 Nで接触確認できた。保持目標は5 Nのまま。

実パラメータは `grasp_parameters_after_update.yaml`、DART設定は生成worldとlaunchログ、合格範囲用の設定は `experiment_settings.json` に保存。0.5 kgやCFM=.05の負荷合格は流用せずFxから開始する。結果は以下へ追記する。

### CFM=.01の実測結果と両機把持の試験監視

`stiff_eight/` のFx正負は入力終了時+.04932/−.04907 mmで完走。Fy正方向はsim=129.202秒付近の自機指荷重でFAULTとなった。左右contactはtrueのままでも、filtered=8.381/8.436 N、raw=9.015/9.079 Nであり、接触Boolだけでは荷重条件を満たさない。このときのモデル荷重はJoint_2=−17.549、Joint_3=−18.874、Joint_5=−.426 Nm。腕の荷重余裕があっても把持の過渡を解決できていない。Fz/τz/Cへは進めなかった。

`stiff_retuned/` は同じ物理fixtureを続行し、holding gain=.00006、max step=.00012 rad/.1秒へ変更してFxからやり直した。processのsummaryはsuccess=trueだったが、独立評価ログにはLeaderのdetachedが含まれたため、両機把持を要求するoffline gateは拒否し、certificateを昇格しなかった。変形・履歴の残ったfixture上の試行であり、新規sceneの比較としては扱わない。

この見落としを試験中にも検出するため、**実験supervisorだけ**に `ExperimentGrasps` を追加。両機の独立local grasp heartbeatがattachedで、受信後.3秒以内であることをstartupと加力ループで確認する。片側欠損・stale・detachedでは外力/Leader指令を零にしてdisableする。Follower本体の購読は増やさず、自機grasp以外のLeader情報・GTをFollowerへ渡さない。片側だけの受信、Leader heartbeatの期限切れ、時計逆行を回帰で確認。

新規fixture `retuned_fresh/`（domain=87）はnative `gz_ros2_control` のURDF parameter取得timeout後に停止し、controllerが起動しなかった。summaryはUNKNOWN、end_sim_time=0で中断。これは通信/起動不成立として `startup_audit.json` に保存し、制御・搬送の失敗率や合格データに混ぜない。

同設定を新規起動した `retuned_retry/`（domain=88）はstartup後、Fx開始95.910秒→96.102秒に **experiment local grasp heartbeat missing, stale or detached** で停止。Followerはこの瞬間FOLLOWINGだったが、新しい実験監視がLeader側の把持条件不成立を検出した。Leader rawピーク8.694/8.357 Nも記録。Fxも合格にせず、残る軸は実行していない。

### 50 Hz保持と自機の瞬間指荷重監視

保持補正をstartup探索の20 Hz timerから分け、独立100 Hz timerと間隔gateにより20 ms保持を選択可能にした。既定は従来の.1秒。保持速度上限.004 rad/s、最大gain、有限値の検証は維持し、関連パラメータの同時変更はatomic setを用いる。20 ms設定でstartup側timerと二重補正しないことを回帰化した。実action送信は新鮮な自機情報・action server応答・必要な補正がある場合に限るため、常時50 Hz送信を実測済みとはしない。

grasp heartbeatには、直近.3秒の**その機体だけ**の生指荷重ピークも含めた。10 Hz heartbeatの間に8 Nを超えて戻ったピークを見落とさない。相手機体のピークを自機grasp条件へ混ぜないことも回帰化。FollowerのFAULTは従来どおりラッチし、ピーク履歴が消えても自動resetしない。

検証コマンド:

```bash
source install/setup.bash
python3 -m pytest -q src/humbleble_ws/amir_follower_control/test \
  src/humbleble_ws/cooperative_transport_control/test \
  src/humbleble_ws/cooperative_rotation/test
colcon build --packages-select amir_follower_control --symlink-install
```

`lateral/tests_fast_full.txt`: **189 passed, 1 warning（追加78＋既存111）**。`build_fast_holding.txt`: build成功。最初のテストで逐次parameter setが速度上限の一時違反を正しく拒否したため、テストを一括atomic setへ修正し、上限チェック自体は緩和していない。

`fast_holding/`（domain=89、partition=amir_lateral_fast_17）を新規sceneから起動し、8 kg/.40 m/CFM=.01、startup3 N、保持5 N、gain=.000012、max step=.00004 rad/.02秒（最大.002 rad/s）でFxから再試験。設定と実測結果は以下へ追記する。

### 20 ms保持の実測と停止後の解析

実行した起動条件:

```bash
source install/setup.bash
export ROS_DOMAIN_ID=89 IGN_PARTITION=amir_lateral_fast_17
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
ros2 launch amir_follower_control coop_transport.launch.py \
  headless:=true grasp_mode:=friction pinch_orientation:=lateral arm_reach_m:=0.40 \
  gentle_grasp:=true contact_force_n:=3.0 holding_force_n:=5.0 \
  holding_position_gain:=0.000012 holding_max_step_rad:=0.00004 holding_interval_s:=0.02 \
  grasp_inset_m:=0.025 posture_pitch_rad:=0.2 contact_compliance:=true contact_cfm:=0.01 \
  external_wrench_test:=true evaluation_logging:=true payload_mass_kg:=8.0 \
  config:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261017/lateral/fast_holding/fx.yaml \
  evidence_directory:=/home/dars5070/ros2_humble_ws/gazebo_evidence/20261017/lateral/fast_holding
```

実際は上記launchを `timeout -s INT 900s` で包み、stdout/stderrを `launch.log` に保存した。`ros2 param dump /attach_manager` の結果 `grasp_parameters.yaml` で20 ms/gain/step/目標を確認し、native DARTログでCFM=.01/ERP=.2/max recovery velocity=.2を確認。初回parameter dumpはnode生成前で `Node not found`、生成後に再取得した。起動前の空出力を実構成確認として使用していない。

最初のtrial:

```bash
python3 src/humbleble_ws/amir_follower_control/experiments/run_local_trial.py \
  --output-directory gazebo_evidence/20261017/lateral/fast_holding/fx_positive \
  --axis fx --amplitude .5 --duration 2 --settle-seconds 1 --wait-startup-s 360
python3 gazebo_evidence/20261017/lateral/run_stages.py \
  gazebo_evidence/20261017/lateral/fast_holding
```

両コマンドは同じdomain/partitionで実行し、最初のtrial終了後にworldをpause。後者は各試験の前後にunpause/pauseし、両方向のゲートを満たしてから次軸へ進める。実測:

|軸|加力時間/整定|加力終了時のG変位|判定|
|---|---|---|---|
|Fx +.5 N|2秒/1秒|+.05599 mm|通過、両機grasp維持|
|Fx −.5 N|2秒/1秒|−.04942 mm|通過、両機grasp維持|
|Fy +.5 N|約.49秒で中断|全入力の終了値なし。停止前のy変位+.04124 mm|指荷重条件で不合格|
|Fy負/Fz/τz/C|未実行|なし|前段未達のため昇格しない|

`calibration_fx_passed.json` のPhase 2合格軸は **fxだけ**。指荷重・手首・URDF effort・追従誤差・時刻の各停止条件を緩和していない。Fyではsim=104.500秒に、両側contact=trueのまま自機指filtered=8.469/8.521 N、raw=8.775/8.827 Nでheartbeatがdetachedとなった。これは**監視条件の不成立**であり、接触そのものが物理的に消失したとの主張ではない。supervisorが104.502秒に停止を記録し、Follower自身も104.504秒に `grasp loss` FAULTへ遷移した（`shutdown_state.json`）。summary末尾のFOLLOWINGはsupervisorがその2 ms前に観測した状態。解析窓内のfaults空配列を、試験全体にFAULTなしと解釈しない。

停止前のJoint_2/3モデル荷重peakは17.614/18.936 Nm、URDF effort余裕4.386/7.064 Nm、Joint_5伝達moment peak=.4051 Nm。腕指令追従誤差も最大.000121 radで、今回は22 Nmや40 mrad制限による停止ではなかった。評価ログでは物体高さが約.179 mm変化しており、接触・物体変形/滑りの直接原因をF/Tだけで一意に特定したとはしない。

解析時に、途中停止したログの最後のサンプルを「加力終了時」として扱う問題も修正。要求終了時刻の前後を実サンプルが覆う場合だけ終了値を出し、今回のFyでは requested=106.010秒、coverage=false、終了値はnullとする。停止前の変位は従来の実観測窓の指標として別に残す。早期停止・全データが終了後・正常な時刻の挟み込みを回帰化し、判定driverもcoverageを要求する。

### 4Dタスクと未指定回転の運動学的整合

上記失敗の実qと実URDFから、`analyze_task_coupling.py` で追加の**オフライン診断**を実行。これは運転設定・証明書を変更せず、GTを用いない。

```bash
python3 src/humbleble_ws/amir_follower_control/experiments/analyze_task_coupling.py \
  gazebo_evidence/20261017/lateral/fast_holding/fy_controller.jsonl \
  --urdf gazebo_evidence/20261017/lateral/fast_holding/amir2.urdf \
  --trial gazebo_evidence/20261017/lateral/fast_holding/fy_positive/summary.json \
  --output gazebo_evidence/20261017/lateral/fast_holding/fy_positive/task_coupling.json
```

J4はrank=4・σmin=.07296。一方、要求 `[vx,vy,vz,ωz]=[0,.0001,0,0]` m/s・rad/sを正確に満たし、利用可能なnullspaceでωx/ωyを最小化しても、**ωx=.00122859 rad/s**を伴う。結合は約12.286 rad/m。実装のdamping=.02による配分でもvy=.00009392 m/sに対してωx=.00114235 rad/sとなる。5軸腕のrank 4は、残る2回転を同時に零へ拘束できることを意味しない。

今回の実y変位41.237 µmからの線形予測rollは.5066 mrad、実関節速度とJ6の積から得たroll相当の空間ωx積分は.4850 mradで整合する（有限角Euler rollの計測とは区別する）。グリッパは実測でむしろ開く側へ約55 µrad補正していたが、指のnormal荷重は増加した。単なる過剰な閉指だけを原因とは決めつけられない。これは**把持姿勢の拘束と4D運動の結合が関与し得る証拠**であり、接触力モデル・モータートルク計測による因果同定ではない。次の8 kg改良では、未指定roll/pitchを把持機構が許容するか、実機構で可能な姿勢・タスク拘束との整合を先に検証する必要がある。荷重上限を上げたり、台車を動かしてアーム単独ゲートを省略したりはしない。

### 横方向把持の最新判定

|Phase|確認できた範囲|残る項目|
|---|---|---|
|0/1|実構成audit、元の限定動作/回帰、横方向の姿勢・リーチ別8極性較正|実機定格、GUI確認、大距離baselineは未確認|
|2|0.5 kg横方向の全4軸正負。8 kg/.40 m/CFM=.01/20 msはFx正負だけ|8 kgのFy以降は指荷重・未指定回転の拘束が未解決|
|3/4|既存の低速vx/vy/wz較正。0.5 kg横方向Cで水平変位1.059→.243 mm回復|8 kg C、限界付近・長時間の安全性|
|5|0.5 kg Fx先行.3秒、既存の静止BT終了handshake/途絶時FAULT、実験の両機grasp監視|4軸Leader軌道、BT搬送、監督経路の故障試験|
|6/7|実ログ/CSV/PNG、配分・荷重・運動学の診断|同一条件反復A/B/C、長距離・.02/.05/.1 m/s、必要時のC++高速化/遅延注入|

最終ソフトウェア検証 `lateral/tests_final.txt`: **192 passed, 1 warning（追加81＋既存111）**。`lateral/build_final.txt`: `amir_follower_control` build成功。今回の追加実装は、横方向把持/支持台幾何と短リーチ設定、全5軸静力学監視、実験の両機grasp監視、選択可能な20 ms保持/自機peak監視、終了時刻coverageと未指定回転の解析。既定verticalの生成URDFは保存した元hashと一致し、元の直進・指定軸回転・把持機能を置換していない。

**8 kg協調搬送の完了とはしない。** 0.5 kgの限定実証と8 kgで成立したFxを区別し、不合格のFyを残した。運転を止めてworld pause、FollowerのFAULTとdriver子プロセス終了を確認し、自分のroot launch/Gazeboだけを終了。実測summary一覧は `lateral/verification_summary.json` に保存。既存の未コミット変更・削除は復元/commitしていない。

### GUIによる直進確認（2026-10-17 02:32 JST起動）

ユーザーの「現状の実装状況・直進のみGUIで確認したい」に対応し、実デスクトップDISPLAY=:0/X11でGazebo Fortress GUIを起動。新規 `experiments/gui_straight_demo.py` は、既に全4軸ゲートと低速C試験を通過した **0.5 kg横方向摩擦把持・元リーチ・CFM=.05** の証跡を参照する。8 kg設定や未検証の速度へ変更していない。Followerの購読・100 Hz制御・安全条件は変更しない。

起動:

```bash
source install/setup.bash
python3 src/humbleble_ws/amir_follower_control/experiments/gui_straight_demo.py
```

実際はデスクトップに別のGNOME Terminalを開き、タイトル `AMIR 0.5 kg — Enterで直進 / qで終了` で上記を実行した。証跡 `gazebo_evidence/20261017/gui_straight_023210/`、ROS_DOMAIN_ID=90、IGN_PARTITION=amir_gui_straight_20261017_023210、root launch PID=116608。`session.json` に全launch引数を保存。最新セッションへのパスは `gazebo_evidence/gui_straight_latest.txt`。

追加launch引数 `gui_config`（既定空）でセッション専用カメラ設定を選択可能にし、Gazeboの実 `--help` で `--gui-config` を確認した。GUI pluginは実インストールの `/usr/share/ignition/ignition-gazebo6/gui/gui.config` を基に生成。ユーザーの `~/.ignition/.../gui.config` は上書きしていない。`xwininfo` で1400×900のGazeboウィンドウと端末を確認し、`gui_startup.png` で両ロボットの実描画を目視した。GUIなしのログだけを描画確認とは扱っていない。

実際に初期姿勢→接近→4指接触確認→支持台撤去→静止較正/保持を実行。把持確認時のfiltered指荷重はamir1=5.684/5.615 N、amir2=5.816/5.744 N。`startup_hold/summary.json`: hold=1秒＋整定1秒、success=true、sim=91.410〜93.416秒、FAULTなし。finallyでdisableを要求し、最終受信statusはsim=93.910秒の **DISABLED**。その後world pauseに成功し、GUIを開いたまま待機した（`ready.json`, `gui_waiting_state.json`）。生成URDF hashは較正証跡の `a91c7ab6...` と一致。

**このGUIセッションでは記録時点で直進のEnter入力待ち**。過去に実測済みの直進と、今回のGUI静止確認を区別する。端末でEnterを押すとLeader最大1 mm/s・加速度.001 m/s²・直進6秒・先行.3秒＋回復10秒を1回実行し、再びpauseする。移動量は数mm。各試行を `straight_001/` 以降へ分離し、実測GT/関節/F/T/把持を記録、別プロセスでCSV/PNG・回復指標を生成する。qで終了。失敗後の自動FAULT resetは行わない。

検証: package build成功（`/tmp/amir_gui_demo_build.log`）、追加launch/デモscriptのPython compile成功、diff空白チェック成功、GUI描画と上記初期保持のlive確認。制御コアの最新回帰結果は前節の192 passed。GUI機能追加のために8 kgや長距離搬送のPhaseゲートを合格へ変更していない。ユーザーが確認できるよう、このセッションのGazebo/ROSをpause状態で残している。
