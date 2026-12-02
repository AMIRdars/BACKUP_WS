# Phase 3：Xアーム先行・Y台車主軸

2026-11-19のユーザー指定を適用。Xはアーム先行と必要時の台車補助、Yはフォロワー台車を主軸にして追従する。Phase 1/2のフォロワー台車停止は維持する。ROS 2 Humble、Gazebo Fortress 6.16.0、既存URDF・Joint_1〜5・controller API・名前空間は変更しない。

## 確認済みGUIコマンド

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  phase:=3 arm_only_trial:=dual_arm_xy enable_base_assist:=true \
  arm_xy_world_x_m:=0.250 arm_xy_world_y_m:=0.010 \
  leader_base_world_x_m:=0.050 leader_base_world_y_m:=0.010 \
  arm_xy_speed_m_s:=0.003 phase3_y_damping_ns_m:=0.5 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

既存の接近・把持動作を使う。搬送前にサーボ応答、leader補償、未把持follower±X/Y10 mmの校正を行うため、準備時間がある。校正publisherを破棄してから静止把持とhomeラッチへ進む。GTは校正・評価・独立停止監視だけに使用し、フォロワーの目標にはしない。

最初のY微動は、EE X=0/Y=0.010、leader base X=-0.0001/Y=0.010、speed=0.001へ変更する。leaderの小さいX移動はアームで相殺し、世界EEのX目標は0に保つ。Phase3ではleader台車Yを手先Yと一致させ、5関節アームの未制御yawを励起しない。

`arm_xy_*`はworldの手先/搬送目標、`leader_base_*`はleader台車の分担。これらをfollowerへ渡さない。旧`forward_distance_m`と`translation_velocity_m_s`はこのXYモードでは使用しない。Phase3の安全な初期既定は引き続きEE X60/Y0 mmで、上記コマンドは検証した延長条件を明示している。

別checkoutでbuildが必要な場合は、先に`colcon build --symlink-install --packages-select amir_compliance_control cooperative_transport_bringup`を行う。

## 制御と座標

入力は自身のF/T、joint_states、FK/J、自機odom、既存grasp/safetyだけ。leader状態・目標、world物体GT、物体中心を購読しない。静止把持後にFKの`p_home`を一度だけラッチする。

- `delta_p_adm`：初期follower body座標で積分した目標変位。
- `p_ref`：自機odomの並進・ヨーで現在body座標へ変換した目標。
- `e_track = p_ref - FK(q_actual)`：追従誤差。
- `e_arm = FK(q_actual) - p_home`：現在body内の実測アーム偏差。

現在bodyの手先速度`v_task = R v_adm - omega×p_ref + K_track e_track`を生成する。アームの2×5 DLSは`v_task - v_base_measured`を使う。8 Hz LPFの実測台車速度を補償し、指令速度を実測の代用にしない。

Xはabs(e_arm.x)の40 mm開始/20 mm終了、0.2 s継続判定で補助する。Yは偏差閾値を待たず`v_task.y + 2 e_arm.y`を台車へ配分する。Y速度を先に確保し、X補助だけを残余ノルム`sqrt(0.005²-v_y²)`へ制限する。X補助はY追従中にも停止・再開できる。

合成速度上限5 mm/s、Y上限1 mm/s、ベクトル加速度0.01 m/s²、yaw指令0。設定合成上限が1 mm/sより小さければY上限もその値以下にする。Yタスク5 µm/s未満かつYアーム偏差10 µm未満では数値微動を抑えてゼロへランプする。

状態ARM_PRIORITY/BASE_ASSISTはXの分担を表す。ARM_PRIORITY中もY台車は動く。HOLDでは既存home校正用静止基準0.1 mm/s未満を指令・実odomで0.2 s確認し、その後の共通停止で全軸厳密ゼロ、実odom/関節停止、把持保持を別に検査する。

## APIと保護

既存node名`/follower/follower_arm_only`を維持し、実行ファイルをPhase3だけ`follower_arm_first`へ切り替える。公開経路名control_modeはARM_ONLY、内部modeはARM_FIRST_BASE。新規cmd_vel writerは作らない。

`/follower/base_cmd`→既存safety gate/interlock→`rover_twist`→`mecanum_drive_controller/reference_unstamped`、アームは既存`arm_joint_cmd`→JTC位置trajectory。各指令段のwriterが1個であることを実測する。ARM_BASE/recentering/WHOLE_BODY/rotationはこの経路で起動しない。

関節/特異点、局所FK X50/Y1.5 mm、高さ10 mm/姿勢0.01 rad、台車総移動0.55 m/実速度6 mm/s/yaw2 mrad、F/T欠測・dt、反力8〜26 N、把持相対ずれ10 mmと接触を監視。X ARM_PRIORITY中は予期しないXドリフト1 mm/X速度1 mm/sを監視する。異常時は両機停止・把持保持。未校正の力停止値は追加しない。

Phase3のEE速度は3 mm/s以下、軌道Y成分速度1 mm/s以下、world Y10 mm以下。Yアームのホーム位置偏差の評価は10 mm。安全用の可動域制限Y1.5 mmとは別。Y仮想減衰0.5 Ns/mは明示的なシミュレーション比較値で、既定2.0とX減衰は変更していない。

## 実測結果とログ

`audits/phase3_y_base_primary_20261119/index.html`に成功・失敗を保存。

- v2 X250/Y10 mm GUI：100項目合格。follower X250.153/Y10.291 mm、最大追従差0.676 mm、Y台車寄与99.985%、最大Yアーム偏差0.0073 mm。X補助を5回開始・終了し、その間もY追従を維持。16,539 stepの保存数値ソース再生は誤差0。
- v2 Y走行中の実F/Tブリッジ欠測：0.112 s wallで両機停止・最終指令ゼロ、実停止、把持保持を確認。19項目合格。
- v1 Y10 mm GUI：90項目合格。v1 Y4 mm/減衰2.0は進捗と反力帯、v1 XY60/Y10 mmはY配分性能で不合格。元の結果JSONは変更しない。

GUI試験後の小速度上限ガード1行追加は、試験設定5 mm/sでは出力を変えない。保存版と現在版が16,539入力stepで完全一致する証拠と、追加4境界値の試験を監査報告へ保存した。

```bash
/usr/bin/python3 tools/amir_phase3_xy_report.py --case <output>/trial
/usr/bin/python3 tools/phase3_local_replay.py --case <output>/trial
```

上記ROS環境で実行する。`phase3_index.html`、PNG/PDF、`timeseries.csv`、raw F/T・JTC・control JSONL、未把持校正CSV/JSONを保存。関節実測グラフはJTCのopen-loop設定と区別し、joint_statesを使う。

停止確認後のGUIは物理を一時停止して表示する。`held_result.json`を保存し、GUI終了で`result.json`と所有プロセス清掃を確定する。一時停止表示はライブ把持耐久試験ではない。

未評価：負Y、より大きいY/速度、自由曲線・往復、全条件の摩擦把持耐久。回転、全身最適化、Gazebo/ROS移行、実機搬送は行っていない。


## 2026-11-20: 位置追従許容差を10 mmへ統一

現在のdual-arm X/XY（Phase 1〜3）は `dual_arm_follow_tolerance_m:=0.01` を共通値として、リーダー・フォロワー手先の位置追従、高さ、台車経路、終点、物体との把持点相対位置、評価時の横ずれに適用します。10 mm以下を許容し、超過時に停止します。関節限界、可操作度、アーム可動域、ベース支援のヒステリシス、停止指定台車のドリフト、姿勢、接触・反力、欠測・時刻監視は独立の安全条件です。URDFと50 Hzは変更しません。過去の試験値・合否は当時の閾値のまま保存します。変更は次回起動から適用され、実行中のプロセスへは反映しません。


## 2026-11-20: 重複計算・ログ保持の軽量化

XY起動では完全一致qに対するFK/Jキャッシュを既定で有効化する。`kinematics_cache_enabled:=false` で無効化可能。50 Hzの非指令周期でも関節余裕と特異値の安全監視を継続し、ゼロ速度の逆解のみ省略する。受信JSONは全件保存し、フラット辞書履歴の保持を廃止して停止後にCSVへ変換する。URDF、制御周期、ゲイン、10 mm許容差、物理・接触・欠測の監視は維持。計測と試験結果は `audits/phase3_lightweight_20261120/REPORT.md` を参照。

## 2026-11-20: 全工程の記録・評価・報告処理を検証

Phase 3 extendedは完成済み時系列・イベントの列構成を共有して保持する。全サンプル・時刻・異常列を残し、CSVの列検索を構成ごとに再利用する。停止後評価では左右把持点に共通の物体姿勢計算を一度にまとめる。報告書生成も同じ共有保持方式を使い、件数確認だけのJTC履歴保持と重複配列の生成を削減する。追加依存パッケージ・起動引数はない。

指定のX 1 m / Y 0.5 m・2 mm/s・50 Hz・10 mm許容差をGUI付きで、接近・校正・把持から搬送・停止・CSV出力・終了まで実行。搬送86/86、報告書116/116合格。最大追従差5.388 mm、物体終端誤差2.583 mm。停止時の実停止・把持保持・グリッパ制御有効と残存子PIDなしを確認した。実測制御50 Hz、アドミッタンス約100 Hz、受信制御ステップの再生誤差0。

同じ搬送初期60～100 sim秒で評価ノードの最大RSSは1041.7→695.1 MiB。RTFは0.4057→0.4105で大幅な高速化は未確認。記録保持は全件残すため、実行時間に比例して増える。既存のROS/Gazebo・URDF・controller/API・制御ゲイン・安全条件は変えていない。

[全工程の報告・変更差分・コマンド・失敗した追加観測の記録](../../../audits/phase3_full_workflow_20261120/REPORT.md)と、[全距離グラフ](../../../audits/phase3_full_workflow_20261120/optimized_gui/case/trial/phase3_index.html)を参照。独立したCSV出力後F/T再観測は、計測ノードのodom待ちと終了処理との競合で未確認。標準試験の停止時判定と区別して記録した。

停止後のGUI確認は、安全停止・把持保持・ログ出力を終えてから実時間30秒で自動終了する
（2026-11-21変更）。シミュレーション時計が一時停止していても30秒で閉じる。
既定の `keep_gui_open:=true` と従来の起動コマンドで適用される。
`keep_gui_open:=false` は確認時間を省いて終了、Ctrl+CやGUIを閉じた場合は30秒を待たず終了する。
30秒でGazeboと進捗表示の所有GUIプロセスへ終了を要求し、その後サーバー等を後始末する。
異常時の即時停止・確認失敗の判定は維持し、タイマー終了を搬送合格として扱わない。
