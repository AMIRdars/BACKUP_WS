# Phase 1：アームのみXY搬送の監査（2026-11-17）

今回の実装対象は添付仕様書のPhase 1だけ。Phase 2/3、台車補助、指定点回転を有効化しない。

## 起動・実モデル

- ROS 2 Humble。`ign gazebo --versions` は6.16.0（Fortress）。既存 `ros_gz_sim` / `gz_ros2_control` / DARTを維持。
- 公開入口：`cooperative_transport_bringup/launch/compliance_round_trip.launch.py`。既定の `ARM_ONLY/dual_arm` は既存X引く→押す。明示 `arm_only_trial:=dual_arm_xy` でPhase 1 XYを追加。
- `compliance_round_trip_scene.launch.py` がleader初期world yaw=0、follower=πでspawn。接近は既存車輪移動の `dual_arm_preparation.physical_approach`。接近writerを廃棄後、把持して両台車ゼロモードへ引き継ぐ。
- 元モデルは `audits/whole_body_compliance_20261019/cp12_speed_release/generated_gui20` のURDF、controller YAML、world。SHAと全関節限界は `audits/arm_xy_phase1_20261117/audit.json`。元URDF・摩擦・world・controller APIは編集しない。
- worldの物理刻み0.004 s。宣言real_time_update_rate=500をセンサ周期と混同しない。既存F/T証明は100 Hz、アームJTC/position servoは250 Hz。実行ごとに把持前のサーボ応答を再計測する。

## 実際のI/Oと指令経路

各robotのnamespaceは `/leader`、`/follower`。TFは各robotのprefixを維持。FKはURDFの`base_footprint`→`tcp_link`全チェーン、F/T基準は`gripper_base_1`。`Joint_1`～`Joint_5`の順序で既存LocalModelの6×5幾何ヤコビ行列を計算し、水平タスクは先頭2行だけ。

| 用途 | 実際のtopic / API | 経路 |
|---|---|---|
| 関節実測 | `/<robot>/joint_states` | sensor_msgs/JointState、実FKと制限監視 |
| 手首F/T | `/<robot>/ft_sensor` | geometry_msgs/WrenchStamped、既存校正・関節時刻整合 |
| 増分F/T | `/follower/wrench_filtered` | センサ回転・TCP参照点変換・静止tare・8 Hz LPF |
| 目標 | `/leader/transport_goal` | Vector3Stamped、XYモードのみframe=world。リーダーだけ購読 |
| ベース要求 | `/<robot>/base_cmd` | leader_trajectory_node / follower_arm_onlyの各1writer |
| ベース通過出力 | `/<robot>/rover_twist` | actuator_interlockの1writer |
| ベース最終入力 | `/<robot>/mecanum_drive_controller/reference_unstamped` | 既存rover_twist_relay_ignの1writer |
| ベース実測 | `/<robot>/mecanum_drive_controller/odometry` | nav_msgs/Odometry。実際の名称は各試験graph.jsonの購読一覧も確認 |
| アーム要求 | `/<robot>/arm_joint_cmd` | リーダー軌道 / フォロワーDLS各1writer |
| アーム最終入力 | `/<robot>/arm_controller/joint_trajectory` | actuator_interlockのみ、trajectory_msgs/JointTrajectory、5関節position |

台車・アームの指令元を新しく並列起動しない。base_recentering/WHOLE_BODY/rotation_trackingは当該launchに入らない。両台車へゼロ要求を連続出力し、各safety/interlockがbase_zero_onlyを検査する。odomゼロだけで物理不動とせず、評価専用base GTのドリフト、車輪関節実速度、最終cmdを別々に確認する。world固定治具は使わない。

## 横移動ができなかった原因と変更方針

既存`ArmOnlyLeader.goal`はvector.y/z≠0を拒否し、`solve_stroke_pose`は位置3＋姿勢3の残差を1 µm/10 µrad以内に要求する。homeのJではJoint_1のY方向利得は約0.47651 m/radで、同じ列のyaw利得は1 rad/rad。Joint_5はほぼ水平X回りなのでyawを独立に相殺できない。したがってY方向と厳密な固定姿勢を同時要求すると、Y=1 mmから旧IKは拒否する。これはtopicや力センサの欠如ではなく、旧目標制限と5自由度の把持姿勢による可到達性の制約。

XYモードはXYの2×5 DLSを主タスク、高さと可制御roll/pitchを副タスクとして使い、yawを含む全姿勢残差を測定・検査する。全姿勢を自由に追従できるとは扱わない。既存runtime姿勢0.01 rad/高さ2 mmの停止を維持し、事前計算は姿勢0.009 radで拒否する。Y=30 mmは不可。X=30 mm、Y=3 mm、斜め各2 mmを両アームURDFの501点で計算検査。接触・力覚追従の合格は別途Gazebo実測で判断する。

リーダーのworld変位は自身のodom yaw＋既存spawnで確定したworld/odom heading差からローカル変位へ変換。フォロワーは既存の自身のF/T→base座標のXYアドミッタンス→home+変位→FK誤差→2×5 DLSを維持する。XYモードだけ静止ノイズに基づく死域初期化を追加する（後述）。両台車停止かつ等方M/D/Kのため、固定回転でworldへ写した制御と等価。world物体GT・リーダー状態・軌道をフォロワーへ送らない。

## 把持と保護

物体は既存の実摩擦接触。指の既存監視値は左右の|Fx|、8～26 Nがシミュレーション監視帯。把持維持keeperと接触監視を継続する。F/T増分の既存保護は既存friction_transport.yamlの50 N / 15 Nm等を出所付きで継承し、未校正の実機定格として扱わない。関節margin 0.01 rad、特異値0.001 m、把持変位ずれ2 mm、ベースドリフト1 mm/yaw2 mrad、欠測・dt監視を維持する。異常時は両機SAFE_STOP、グリッパcontrollerはactiveのまま。

実行時監査と成功・失敗は `audits/arm_xy_phase1_20261117/REPORT.md` と各 `trial/graph.json`、`timeseries.csv`、`events.jsonl`を参照。以前の合格graphを現在のライブgraphと取り違えない。

## XYの小さい相互作用力と死域の実測見直し

初期のY試験では相互作用Fyのピークが約5 mNで、既存の3 mN死域の影響が大きかった。Y=1 mmでFollowerは0.731 mm、Y=3 mmで1.798 mmの追従に留まり、追加した80%進行確認に未達。M0.25へ変更しても改善しなかったためM2/D2を維持する。

XYモードだけ `calibrate_stationary_deadband=true` を既存StrictArmOnlyに渡す。tare後に1.5秒の静止時間を取り、Follower自身のREADYなfiltered F/Tを100サンプル以上・0.8秒以上収集する。関節実速度と自身のodom速度が既存の準備静止値0.0001未満、forceのframe/stamp/READY/鮮度条件を通る時だけ記録。X死域は従来の3 mNを維持し、Y死域だけ観測されたY増分力の最大絶対値の10倍とし、従来の3 mNを超えるノイズならenableを拒否する。履歴欠落・時刻異常でもenable不可。力の停止上限やセンサwatchdogの延長ではない。

死域はadmittanceのenable直前に一度だけ固定し、搬送・保持・反転中にtareや再推定しない。基準手先homeとは別の量。静止ノイズ、計測区間、sample数、適用死域をdebug/CSVへ保存する。パラメータは従来通り運転中変更不可。既存X往復・他モードではこの機能はfalseで、従来の3 mNを維持する。

## 物体と関節の確定値

元worldの`cooperative_payload/payload_link`は質量0.5 kg、ローカルbox寸法1.20×0.03×0.08 m、初期model poseは`0 0 0.650 π/2 0 0`。摩擦mu/mu2=10は元モデルの値を維持する。DART contact pluginのCFM=0.05/ERP=0.2も変更しない。URDF関節velocityはJoint_1～4が1 rad/s、Joint_5が2 rad/s。今回のXY指令は既存の低速ソフト枠0.03 rad/s/0.15 rad/s²、TCP加速度0.0012 m/s²を使用し、501点の両アーム計算で95%以下を確認する。新しい物理定格の推定ではない。

手首F/Tと指反力センサはURDFの既存100 Hz force_torque sensor、指接触は左右各9segmentの30 Hz contact sensorを既存aggregatorでまとめる。センサトピックの詳細と型は各試験graph.json、raw WrenchStampedのframe/stampはtimeseries.csvの`*_wrench_frame`/`*_wrench_stamp_s`で保存する。接触Boolの元stampと指反力の元stampはこのCSVにない。

固定headingかつM/D等が等方のPhase 1では、worldへの回転Rに対し、F_W=R F_B、v_W=R v_B、J_W=R J_Bであり、減衰DLSも `J_W# v_W = J_B# v_B`。このためFollowerにworld GTやLeader情報を追加せず、既存base軸の局所制御を使える。yaw=0/π/2/πで実URDFのDLS結果が一致する単体試験も追加した。ベース移動を許すPhase 2/3にこの省略を流用せず、実ベース速度と基準系移動の補償が必要。

最終構成はXの既存3 mN死域を保持し、Yだけ静止ノイズから決める。両軸とも死域を縮小した比較でX30 mmの指反力が瞬間的に8 N未満となった試行は未合格として保存する。接触は継続し停止後把持も保持されたが、死域との因果は断定しない。運転の力・把持停止値や厳密反力帯は変更しない。

共通安全監督には評価ロガーのGTドリフト/把持ずれ異常から出すstopも含む。GTはFollowerの速度・位置目標の生成には用いない。
