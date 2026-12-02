# Gazebo baseline audit — 2026-10-16 JST（2026-10-17追記）

## 調査範囲と既存変更

ユーザー提供Markdownを要求仕様として使用。例示されたJazzy/model/topic名を実構成とは扱わない。既存の未コミット変更を `gazebo_evidence/20261016/baseline/preexisting.patch` と `preexisting_diff_stat.txt` に保存。既存直進・指定軸回転・把持の実装は置換しない。このファイルが本作業最初のソース変更。コミット操作は行っていない。

## 環境（実機コマンドで確認）

- Ubuntu 22.04.5 LTS、`ROS_DISTRO=humble`、`/opt/ros/humble`。
- `ign gazebo --versions`: **6.16.0 (Fortress)**。`gz sim --version`: Invalid arguments。実行は既存launchの `ros_gz_sim/gz_sim.launch.py`, `gz_version=6` を使用。
- Debian: `ros-humble-gz-ros2-control=0.7.20`, `ros-humble-ros-gz-bridge=0.244.22`, controller-manager 2.54.0。Classicのgazebo_ros2_controlもインストール済みだが対象モデルは使用していない。
- シェルは別workspaceをsource済み。必ずこのworkspaceで `source install/setup.bash`。未sourceでの起動失敗は `baseline/launch.log` に保存。
- Humble/Fortress対応は [公式gz_ros2_control文書](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html) でも確認。

## モデル・センサ・把持

- 実エントリ: `amir_description/urdf/amir_mecanum3_sim.xacro` → `mecanum3.xacro`, `amir_for_rover.xacro`。spawn: `amir_gazebo/launch/robot_bringup.launch.py`。2台は **amir1/amir2**。leader/followerは役割でありモデル名ではない。
- 既存手首センサは可動関節 **Joint_5**: `link4_1` → `gripper_base_1`、axis=(0,1,0)。`wrist_ft_sensor`、child frame、child_to_parent、100 Hz、Gazebo `/amir2/ft_sensor`。
- 既存TCP: `tcp_fixed`, `gripper_base_1`→`tcp_link`, xyz=(0,0.0795,0), rpy=0。これはモデル上TCPであり、物体の実接触中心との一致は別途検証が必要。センサ原点・header frame・作用符号は実測校正前に確定しない。
- 既存bridge案Bのみを再利用: `gz.msgs.Wrench` → `geometry_msgs/msg/WrenchStamped` (`wrist_ft_bridge`)。Broadcasterを重複起動しない。
- `cooperative_payload/model.sdf`: 8 kg、箱1.20×0.03×0.08 m、`payload_link`。`ignition-gazebo-detachable-joint-system` / `ignition::gazebo::systems::DetachableJoint` が各 `gripper_base_1` に着脱固定。別構成 `cooperative_payload_friction` は接触・摩擦把持。両者の性能を混同しない。
- `simulation.launch.py` のworldにはForceTorque systemが無い。一方friction/contact worldには存在。固定把持構成でF/Tが出ると仮定しない。

## アーム（URDF値、rad / rad/s）

|joint|lower|upper|velocity|effort Nm|
|---|---:|---:|---:|---:|
|Joint_1|-2.96706|2.96706|1|33|
|Joint_2|0|2.356194|1|22|
|Joint_3|-2.792527|0|1|26|
|Joint_4|-2.094395|1.308997|1|13|
|Joint_5|-2.75762|2.75762|2|4|

## 駆動とコマンド（設定確認、実行時確認は追記）

- plugin: `gz_ros2_control-system`, `gz_ros2_control::GazeboSimROS2ControlPlugin`; hardware `gz_ros2_control/GazeboSimSystem`。managerは `/amir1/controller_manager`, `/amir2/controller_manager`。
- manager update_rate=250 Hz。arm: `joint_trajectory_controller/JointTrajectoryController`、position command、position/velocity state。設定 `amir_gazebo/config/arm_controllers.yaml`。`/amir2/arm_controller/joint_trajectory` は JointTrajectory（起動後にinfo確認）。forward position controllerとの同時activeは禁止。
- base: `mecanum_drive_controller/MecanumDriveController`, velocity command、`use_stamped_vel=false`。`/amir2/mecanum_drive_controller/reference_unstamped` は Twist（起動後にinfo確認）。`rover_twist_relay_ign` も発行するので運転権排他が必要。
- wheel: `front_left_joint`, `front_right_joint`, `back_left_joint`, `back_right_joint`、radius=.076、kinematics sum=.24。円筒車輪＋異方性摩擦、ローラ個別の回転jointはない。FL/BR fdir1=(1,-1,0), FR/BL=(1,1,0)、base_footprint表現。spawn時SDF変換後にexpressed_inを補修する既存処理あり。+vx/+vy/+wzの物理検証が必要。
- **重要** `/amir2/odom` と同namespaceの `odom→base_footprint` TFはOdometryPublisherによるworld真値。今回Followerは使用禁止。wheel controllerのローカルodometryを実topic確認後に使用し、TF入力はbase_link以下のURDF FKから生成する。
- TFはフレーム名無prefix、topic `/amirN/tf`, `/amirN/tf_static` で隔離。グローバルTFをFollowerに注入しない。

## ベースライン再現とゲート

`simulation.launch.py`（固定把持）、`distributed_straight_simulation.launch.py`（直進）、`pivot_rotation_simulation.launch.py`（指定軸）、`straight_rotate_y_simulation.launch.py`（複合）を保全。
既存 `DistributedFollower` は `/cooperative_transport/measured_payload_pose` を購読するため本要求を満たさない。新Followerは独立実装とする。BTは `coop_transport_bt/bt_runner`、10 Hzの上位管理。高速演算は独立ROSノード。

Gate 0は起動・静止・直進・指定軸・把持の実測が揃うまで未完。以降の実行コマンド・実出力・ゲート判断は `GAZEBO_IMPLEMENTATION_REPORT.md` に記録する。

## 実測による追記

- 全4 controllerのactiveと型、JointTrajectory / Twistの購読を確認済み。車輪odomの実topicは `/amir2/mecanum_drive_controller/odometry`。
- `phase1_isolated/node_info.txt`: Followerは自機F/T・関節・encoder odom・把持state・clockのみ購読。Leader/world pose/GT odom/TFの購読なし。controller managerへのserviceも自機のみ。
- headerの実名 **amir2/Joint_5/wrist_ft_sensor**。無把持静止状態の既知±Fx/Fy/Fz/τz試験で、URDFの `gripper_base_1` 回転とGへのモーメント移動が一致、符号は **+1**。これはmodel TCPをGに選んだ較正であり、物体接触中心を測定したものではない。
- `home_kinematics.json`: base_footprintからTCPは (0.47498745, -0.00000174, 0.65690192) m。Q_HOMEの4×5 Jacobianは **rank=3**、最小特異値≈1.03e-16。固定台車で独立したFy/yとτz/yawを同時に実現する前提は成立しない。Fx/zは到達可能。DLSはこのランク不足を解消しない。
- `phase1_ready/analysis/summary.json`: 8 kg固定把持時のセンサ生平均は F=(41.3884,-71.2602,0.000284) N、τ=(-0.0000702,-0.01527,14.7672) Nm。**センサ座標での値**。静止biasを引く前の安全監視が必要。
- 既存接触把持の短距離直進・amir1中心の5°指定点回転を実行し、完了とHOLDINGをExcel/CSVで確認。目標と実測の差はreport参照。大距離・90°・0.10 m/sへの外挿はしない。


## 続行調査で確認した追加事項

- 元のQ_HOMEがrank 3である事実は変わらない。両端の高さと手首pitchを同一の傾斜物体軸へ整合させたopt-in姿勢0.2 radでは両側rank 4、最小特異値約0.08436。Followerと実Gazeboへ同じ生成URDFを渡し、そのhashを較正certificateで照合する。既定モデルの姿勢や元のhome処理は置換していない。
- 台車の実単体試験で+vx/+vy/+wzの全3符号を確認。vy=.01 m/s×2 sに対しGT y=.0201994 m、encoder y=.0202000 m。証跡 `continue/tilted_calibration/base_axes/summary.json`。対象は無把持の低速条件。
- 追加worldの `amir_follower::GraspHeartbeat` はECM内の実DetachableJointを照合し、10 sim Hzで自機stateを再送する。初期未接続から明示要求で生成する `controlled_grasp` は派生モデル内だけに作用する。元の固定把持plugin/SDFは保持。
- `robot_bringup.launch.py` の追加 `robot_description_file` は省略可能。省略時は既存xacro生成を維持する。追加launchだけで `gentle_grasp`, `posture_pitch_rad`, `contact_compliance`, `controlled_grasp`, `payload_mass_kg` を指定可能。質量0は選択した元モデルの値を保持し、正値は派生SDFの質量・慣性を同倍率で変更する。
- 8 kgの傾斜・穏やかな初期把持でもraw手首モーメント14.64398 Nm。安全な8 kg追従は未実証。0.5 kg固定把持でFxと短距離Leader先行試験を実施したが、Fyでは手首の伝達モーメントがURDF effort=4 Nmに到達する。rank 4だけでは剛把持の姿勢拘束・荷重許容を保証しない。
- JointState effortは実構成でNaN。アーム全関節の実駆動トルク検証済みとは扱わない。センサjointのURDF軸へ射影した手首F/Tモーメントは直接監視可能なため、この値にもURDF effort制限を適用した。
- 追加 `grasp_mode=friction` は既存 `cooperative_payload_friction`（0.5 kg、同形状、mu=10）を選択する。固定constraintを生成せず、各ロボットの自機指接触・指F/Tから得る局所heartbeatへ切り替える。固定把持の合格記録を摩擦把持へ流用せず、Fxから再検証する。結果はreportに記載。
- 最終実行中の購読境界は `continue/friction_async/follower_graph.json` に保存。入力5 topicsのみ、service clientも自機controller managerのみ。短時間のCLI発見でsubscriber欄が空だった `rigid_low_load/follower_node_info.txt` は境界検証の根拠に採用しない。


2026-10-17再開時の保存証跡確認では、初期化順序と局所保持を修正した25 mm挿入・0.5 kg摩擦版でFx/Fy/Fz/τzの正負8試験を完走（各2秒入力＋1秒整定、試験間pause）。過去のFy停止・接近timeoutは履歴として保持する。Cモードは全4軸のPhase 2証跡なしではenableを拒否する。仮想質量・減衰を調整した段階設定は `config/tilted_0p5kg_staged.yaml`。全身回復・BTを含む最新結果と未完ゲートはimplementation report末尾の追記を参照。

質量は主リンク値とモデル合計を区別する。固定版には各0.01 kgの補助把持linkが2本あり、8 kg/0.5 kgプロファイルの合計は8.02/0.52 kg。単一linkの既存摩擦版は合計0.5 kg。

2026-10-17の追加実測: 0.5 kg摩擦版のCモードでFx/Fy/yawの局所姿勢回復と、実指令中の台車G点速度寄与差引きを確認。BTの1秒静止enable/disableも成功。8 kg摩擦版は支持台撤去時の指荷重が約37 Nとなり、8 N判定で較正中停止。荷重・把持方式・開始差・閾値ごとの値、失敗ログ、未完の搬送ゲートはreport末尾に記載する。元の8 kgに安全な搬送性能を保証するものではない。

ユーザー確認: 指の許容荷重・グリッパ許容トルクの仕様値は提供なし。8 Nは暫定試験判定であり実機定格ではない。URDF Gripper effort=1.4 Nm、実験action max_effort=.8 Nmもモデル/指令の設定。指センサの実child linkはfinger_left_1/finger_right_1。従来verticalの8 kg停止記録からFKで確認すると、センサX軸は鉛直との内積絶対値約.98で、重量支持成分を強く含む。幾何診断と、その後の横方向姿勢候補の実測はreport後半に記載。8 N閾値は引き上げていない。

後続の横方向把持試験: opt-in `pinch_orientation=lateral`（Joint_5=0・物体roll=0）、`arm_reach_m`（既定0=元リーチ）と `contact_cfm`（既定.05）を追加。既定verticalの生成URDF hashは変更前の `caa4873...` と一致を確認。横方向0.5 kgでは新hashで8極性較正・単軸4軸・低速C回復を実測した。横方向8 kgは初期指荷重を回避できたが、元リーチでJoint_2荷重/追従不良が発生。静力学推定によるURDF effort監視を追加し、短リーチや接触設定を別条件として検証中。監査済みworld gravityは(0,0,−9.81)。変換後の左右18指collisionすべてmu=mu2=10を確認。合否・未達条件はimplementation report最新節を参照。

追加監視: 実験supervisorは両機の独立grasp heartbeatを確認するが、Followerの入力制限は変更しない。摩擦保持は既定.1秒のまま20 ms間隔を選択可能とし、補正速度上限.004 rad/sを維持。各機体のheartbeatは、その機体の直近.3秒raw指荷重ピークも確認する。これらは暫定8 N条件の検出・保持応答を改善する実験実装であり、ハードウェア定格や8 kg搬送の合格を意味しない。

20 ms保持の8 kg短リーチ試験はFx正負だけ通過し、Fy正方向は指荷重約8.8 Nで停止。実URDFと関節ログによる追加診断では、現在姿勢でFyとωz=0を満たす際に未指定ωxが約12.286 rad/m結合する。rank 4と把持姿勢の拘束を両立できるかは別の検証項目。詳細・失敗ログ・最新192件の回帰結果はreport末尾を参照。
