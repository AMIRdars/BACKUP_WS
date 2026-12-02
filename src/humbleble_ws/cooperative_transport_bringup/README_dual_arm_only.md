# 接近後、両台車停止・両アーム協調追従

`compliance_round_trip.launch.py` の既定 `ARM_ONLY / dual_arm` は、車輪で接近後に両台車を停止し、リーダーアームの最大213 mm水平移動へフォロワーアームが自身のF/Tから追従するGazebo実験です。速度の既定値を3 mm/sから53.6 mm/sへ変更しました。URDF/xacro、既存controller/API、力・接触・関節実速度・台車停止の監視閾値は変更していません。高速な補償参照の検査には、実測サーボ応答を使う明示的な検査方式を追加しました。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amir_compliance_control cooperative_transport_bringup
source install/setup.bash

ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  headless:=false gui_nvidia_offload:=true \
  forward_distance_m:=1.0 \
  translation_velocity_m_s:=0.1 record_data:=true
```

このモードでは旧走行引数 `forward_distance_m` と `translation_velocity_m_s` は走行目標に使用しません。既定は `dual_arm_distance_m:=0.213`、`dual_arm_speed_m_s:=0.0536`、`dual_arm_return:=true`、`dual_arm_push_distance_m:=0.213`、`dual_arm_push_speed_m_s:=0.015` です。引く213 mm → 静止保持 → 押す213 mm → 静止保持を行い、リーダー手先は開始位置へ戻ります。引く53.6 mm/s・押す15 mm/sは五次補間のピーク要求で一定速度ではありません。押す距離・速度は引く設定以下に制限します。以前の全量押し戻しでは既存2 mmずれ監視で停止しました。2 mm終端条件ではCFM=0.025の比較も行いました。2026-11-16の10 mm追従条件では、元worldのCFM=0.05を維持する設定へ戻しています。接触パラメータ変更を含む再検証の成功・失敗は `audits/dual_arm_full_return_20261114/REPORT.md` を参照してください。以前の一方向ゲイン・接触設定は `dual_arm_return:=false dual_arm_contact_cfm:=0.05 dual_arm_admittance_scale:=0.25`、小距離の回帰試験は `dual_arm_distance_m:=0.03`（押す距離も30 mmに制限）です。

高速側のソフト設定は関節指令速度0.75 rad/s、関節指令加速度0.5 rad/s²、手先加速度0.05 m/s²です。URDFの定格を書き換えた値ではなく、段階試験で明示したシミュレーション設定です。両アームのURDFから速度・加速度を501点で計算し、設定枠の95%を超える要求は減速します。この枠の計算上限約53.64 mm/sに対し53.6 mm/sを採用しています。フォロワーの局所アドミッタンスはx速度上限0.1072 m/s、x加速度上限0.1 m/s²を使用し、M/Dの時定数・K=0と力・把持停止境界は維持します。

最終の現在点サーボ検査方式で、50 mm/s・53.6 mm/sの213 mm搬送に合格しました。53.6 mm/sはGUIでも搬送を完了し、接触継続・停止後把持保持を含む厳密71/71項目を検査しています。以前の方式では50 mm/sの2 mmずれ停止や、約53.64 mm/sの先頭点検査停止があり、両者とも把持は保持されました。これらの失敗も `audits/dual_arm_acceleration_20261113/REPORT.md` に残します。

15 mm/sの完走試験2回では接触は継続しましたが、指反力の単発下振れにより厳密判定は67/71でした。以前の3〜4 mm/s試験でも同様の下振れが記録されています。全試験が合格したとは扱いません。反力の生値、接触、実ずれ、停止後把持を別々に記録しています。

従来の3 mm/sと元のソフト枠を明示して再現する場合:

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  dual_arm_return:=false dual_arm_contact_cfm:=0.05 dual_arm_admittance_scale:=0.25 dual_arm_speed_m_s:=0.003 dual_arm_joint_speed_rad_s:=0.03 \
  dual_arm_joint_acceleration_rad_s2:=0.15 dual_arm_acceleration_m_s2:=0.0012
```

動かさずに速度目標を分析する場合:

```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 \
  tools/amir_dual_arm_speed_audit.py --target-speed 1.0 \
  --output <未作成の分析JSON保存先>
```

53.6 mm/s設定の解析は `--target-speed .0536 --joint-speed .75 --joint-acceleration .5 --acceleration .05` を指定します。URDF上限だけで求めた速度は把持搬送の合格速度ではありません。1 m/s要求は起動前に拒否します。

開始時と折り返しの31点IK事前確認はspawnした別プロセスで実行し、ROS受信/制御とGILを分離します。受信期限・計算期限を延長しません。先頭点を未来40 msへ配置する案は、更新周期に依存する再補間遅れを生じたため最終設定では使用しません。補償した現在点の位置参照に対し、各自の把持前実測から得たtauで(q_ref−q_actual)/tauを検査し、後続点の参照傾きと共に同じURDF速度上限へ制限します。受信時刻に進んだ区間は補間した参照を検査します。5関節の応答・URDF digest・プラグインSHA・open_loop設定が合致し、両台車ゼロの明示的なGazebo実験である場合だけ有効です。従来モードは元の検査を維持し、関節実速度・反力・位置・接触の独立監視も残しています。

Humble 2.53.1 JTCの既存ワークスペース修正版が必要です。未ビルドの場合のみ先に実行してください。

```bash
colcon build --packages-select joint_trajectory_controller \
  --allow-overriding joint_trajectory_controller --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

INITで把持前10 mmアーム単体試験を実施して復帰し、BASE_APPROACH → BASE_STOP → DUAL_GRASP → SETTLE_AND_BIAS → ARM_ONLY（引く）→ HOLD → ARM_ONLY（指定距離を押す）→ HOLDを進みます。折り返し前の保持中に逆方向31点IKを非同期確認し、合格するまで保持中の目標を変更しません。フォロワーのhome・tare・アドミッタンス状態は折り返し時に再初期化しません。異常時は共有停止し、グリッパを開きません。把持後に両台車へ出す最終速度はゼロに限定します。世界固定治具は使用しません。台車の物理的な微小ずれはwheel odomとは別に記録します。

フォロワーは既存 `StrictArmOnly` を流用します。自身のWrist F/TをTCP参照点・台車座標軸へ変換し、静止荷重をtare後、`M=0.25 kg, D=4.325 Ns/m, K=0`の速度型アドミッタンスと2×5 DLSを使用します。仮想M・Dは初期値M=2,D=34.6の1/8にして応答時定数M/Dを維持し、追従に必要な反力を抑えます。`dual_arm_admittance_scale:=1.0`で従来M=2,D=34.6に戻せます。3 mN死域は過去の静止ログに基づく暫定実験設定です。両機のアームAPIと関節名を継承しています。CFM以外のGazebo物理値は維持します。

往復試験はCSVの `leader_translation`（引く）、`pull_hold`（折り返し保持）、`leader_push`（押す）を別区間として記録し、`pull_push_evidence.json`で両方向の実測移動と指定された終端位置への到達を判定します。終端は押し完了後2秒の保持中の実測値で判定し、折り返し保持や停止後の値は使用しません。途中の把持相対ずれ監視は10 mm（2026-11-20改訂）で継続します。往復の合計変位ゼロを移動失敗と扱いません。

終了後は停止・把持確認して物理を一時停止し、GUIを残します。GUIを閉じるかCtrl+Cで終了します。長時間の動的把持耐久試験にはなりません。出力先は起動ログの`Dual arm output`です。

```bash
# 記録された試験を再評価（GUI保持中）
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 \
  tools/amir_dual_arm_evidence.py --case <出力先>/trial --held

# GUIを閉じた試験は --held を付けずに再評価
# この試験だけのGazeboウィンドウを動画化する手順
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/amir_gazebo_window_video.py \
  --case <出力先>/trial --output <新規保存先>.avi \
  --include-preparation --duration-s 900 --fps 2
```

以前のモードは `arm_only_trial:=native_stroke` または `arm_only_trial:=micro` で選択できます。`arm_only_experiment.enabled:=false` は旧native_strokeを選択します。`control_mode:=WHOLE_BODY`は既存アーカイブの検証経路を使用します。今回、台車追従・回転は動かしません。

最新の実測値、成功・失敗ログ、差分、残課題は `audits/dual_arm_acceleration_20261113/REPORT.md` を参照してください。可動域の監査は `audits/dual_arm_range_20261112/REPORT.md`、以前の3〜4 mm/s比較は `audits/dual_arm_speed_20261113/REPORT.md` に残しています。力・トルクの実験停止境界は既存設定を継承しており、実機の校正済み安全定格ではありません。

押す動作の成功・失敗・未解決事項は `audits/dual_arm_pull_push_20261114/REPORT.md`、実測グラフ・姿勢スライダは同ディレクトリの `index.html` を参照してください。

2026-11-14の比較設定 `dual_arm_contact_cfm:=0.025` は、既存 `DartContactParameters` プラグインが読み込む数値的接触柔らかさの比較設定です。元worldとURDF/xacroは変更せず、各実験の生成worldのCFMだけを変更し、XMLの他の値・プラグインライブラリ・源worldのSHAを検査します。新しい固定拘束・外力・摩擦係数の変更ではありません。変更worldは明示的に比較モードを指定したsceneだけが起動可能です。CFM=0.05は従来のworldをそのまま使用します。新しい数値的接触条件での実験であり、以前の条件と同一の物理設定と主張しません。

全量往復のレポートは `audits/dual_arm_full_return_20261114/REPORT.md`、グラフ・CSV・実測姿勢スライダは同ディレクトリの `index.html` です。過去の50 mm押し戻しの記録は履歴として残します。


## 2026-11-16: 追従誤差10 mmの指定

既定を `dual_arm_follow_tolerance_m:=0.01` に変更しました。実測world手先の搬送変位差の最大値とフォロワーの保持後終端誤差へ適用します。リーダー自身の終端判定2 mm、把持点ずれ2 mm、F/T・接触・関節・台車・時刻差の停止監視は変更しません。評価用world手先情報は記録器のみで使用し、フォロワーには送りません。

この許容値では、元world（CFM=0.05）のままで全量往復した比較実績に基づき、`dual_arm_admittance_scale:=0.125`（M=0.25 kg / D=4.325 Ns/m / K=0）と `dual_arm_contact_cfm:=0.05` を既定にします。元world・URDF・controller/APIは変えません。上記のCFM=0.025は過去の比較設定として明示指定で利用できます。引く213 mm（ピーク53.6 mm/s）→保持→押す213 mm（ピーク15 mm/s）を維持します。

```bash
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  headless:=false gui_nvidia_offload:=true record_data:=true \
  dual_arm_distance_m:=0.213 dual_arm_return:=true \
  dual_arm_push_distance_m:=0.213 dual_arm_follow_tolerance_m:=0.01
```

今回の試験結果・CSV・グラフは `audits/dual_arm_follow10mm_20261116/REPORT.md` に記録します。元の失敗結果は書き換えません。

## 2026-11-17：Phase 1・アームのみXY（明示選択）

従来の既定X引く→押すを残し、`arm_only_trial:=dual_arm_xy` を追加しました。接近・停止・摩擦接触把持は従来と同じです。搬送中は両台車の最終cmdをゼロに限定し、フォロワーの入力は自身のF/T・関節・台車状態だけです。Phase 2/3と台車補助は有効になりません。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select amir_compliance_control cooperative_transport_bringup
source install/setup.bash

ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  arm_only_trial:=dual_arm_xy enable_base_assist:=false \
  arm_xy_world_x_m:=0.002 arm_xy_world_y_m:=0.002 \
  arm_xy_speed_m_s:=0.005 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

目標は把持後のリーダー手先の**相対world XY変位**です。`arm_xy_speed_m_s`は五次補間のピーク要求で、短距離では加速度制限により実ピークは小さくなります。`forward_distance_m` / `translation_velocity_m_s` はこのモードの台車走行目標には使いません。`dual_arm_virtual_mass_kg` / `dual_arm_virtual_damping_ns_m` は既存比較範囲内の明示値を指定でき、既定M2/D2です。接近後に台車を動かしたり、グリッパを開いたりして横移動を補いません。

現把持姿勢の5自由度ではJoint_1による横移動でyawも変化します。Y=30 mmの完全姿勢固定は到達不能です。姿勢の既存0.01 rad監視は維持し、計算は0.009 radで拒否します。X30 mm、Y3 mm、斜め各2 mmを両アームURDFで事前確認します。距離を拡大しても起動前の姿勢・関節・速度事前確認を通らなければ動きません。元URDF、world、controller APIを変更しません。

小さいY1 mmの初期試験は、把持は維持してもFollower移動量80%の確認に未達でした。M0.25への低減も改善せず、失敗として保存しています。計算合格をGazebo摩擦搬送の合格とは扱いません。実測合否・GUI確認・全試験履歴は `audits/arm_xy_phase1_20261117/REPORT.md` を参照してください。

Xのみは `arm_xy_world_x_m:=0.03 arm_xy_world_y_m:=0`、Yのみは `arm_xy_world_x_m:=0 arm_xy_world_y_m:=0.003` に変更します。結果の評価はX専用の旧評価ツールでなく次を使用します。

```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 \
  tools/amir_xy_report.py --case <起動ログの出力先>/trial
```

`xy_index.html`、`xy_measured.png/pdf`、`xy_safety.png/pdf`、`xy_evidence.json`と`xy_timeseries.csv`を出力します。実際のノード・topic・controller・writerはその試験の`graph.json`、元データは`timeseries.csv`に記録します。

XYモードでは、tare後にFollower自身の静止F/Tを1秒程度収集し、X死域は従来の3 mNを維持し、Yだけ観測最大絶対増分力の10倍を死域としてenable時に固定します。100点未満・欠測・非静止・古いサンプル・従来3 mNより大きいノイズではenableしません。実測の死域と計測区間は`adm_effective_force_deadband_xy_N_0/1`等のCSV列に保存します。力の停止値・把持監視は変更しません。旧X往復はこの初期化を使いません。

最終の静止死域計測付き設定ではY3 mmとGUI上の斜めXY各2 mmが実測92/92項目に合格しました。YのFollower実移動2.843 mm、斜めのFollower実移動はworld X=2.101 mm/Y=1.886 mm。斜めの最大3D変位追従差0.321 mm、把持点ずれ最大0.172 mm。既存X30 mm往復も86/86項目に合格。把持・接触・台車cmd/実odom・関節・姿勢を指令とは別に評価しています。成功・失敗をまとめた閲覧用ページは`audits/arm_xy_phase1_20261117/index.html`です。

最終構成はXの既存3 mN死域を保持し、Yだけ静止ノイズから決める。両軸とも死域を縮小した比較でX30 mmの指反力が瞬間的に8 N未満となった試行は未合格として保存する。接触は継続し停止後把持も保持されたが、死域との因果は断定しない。運転の力・把持停止値や厳密反力帯は変更しない。

共通安全監督には評価ロガーのGTドリフト/把持ずれ異常から出すstopも含む。GTはFollowerの速度・位置目標の生成には用いない。

最終のX従来死域＋Y静止計測の構成で、X30 mm、Y3 mm、斜めXY各2 mmの3試験すべてが92/92に合格した。最新結果はaxis_x/axis_y/axis_xy_gui各trialのxy_evidence.jsonを参照。旧X30 mm往復の回帰も86/86。最終単体試験44件に合格。上記の比較値を含む全履歴はREPORT.mdへ保存し、未合格結果は残す。


## 2026-11-20: 位置追従許容差を10 mmへ統一

現在のdual-arm X/XY（Phase 1〜3）は `dual_arm_follow_tolerance_m:=0.01` を共通値として、リーダー・フォロワー手先の位置追従、高さ、台車経路、終点、物体との把持点相対位置、評価時の横ずれに適用します。10 mm以下を許容し、超過時に停止します。関節限界、可操作度、アーム可動域、ベース支援のヒステリシス、停止指定台車のドリフト、姿勢、接触・反力、欠測・時刻監視は独立の安全条件です。URDFと50 Hzは変更しません。過去の試験値・合否は当時の閾値のまま保存します。変更は次回起動から適用され、実行中のプロセスへは反映しません。
