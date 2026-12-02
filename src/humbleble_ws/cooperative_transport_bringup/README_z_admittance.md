# Zアドミッタンス・XYZアーム優先追従

最新実測（2026-11-25）：**逐次集計版250 mm上昇→初期高さへ50区間下降が実行・全ログ判定とも合格**。
通常on15/off20 mmで始動14.634 mm→回復20.540 mm、odom移動11.042 mm、補助中手先XY差最大1.013 mm。
全往復最大3D差9.457 mm、follower最終Z=-6.782 mm。上端判定62.65 µs、元の履歴判定と完全一致。
動作中88,763行の時刻不整合0。停止後把持・gripper保持・所有PID解放を確認した。
leaderは車輪odomほぼ0でも評価GTで3.176 mm移動しており、物理的な完全固定とはしない。
厳密245 mmの補助往復、下降側低余裕の補助、補助を使うX/Z複合は未合格/未実行のまま。
[今回のCP報告・動画・CSV・残課題](../../../audits/z_grip_hold_calibration_20261123/normal250_D5_incremental/CP_REPORT.md)。
続けて現行コードのX/Z 3 mm ARM_ONLY回帰も合格（最大3D差0.740 mm）。
補助付き複合の数値候補では+Xに回復候補があるが、-Xは20 mm台車予算でoff条件に届かず除外。
[次工程設計と数値検査](../../../audits/z_grip_hold_calibration_20261123/PHASE3_DESIGN.md)。

2026-11-25追加：上端での全履歴走査を、各実測行からの逐次集計へ変更。
301試験、微動2,062行/長距離36,972行の全判定一致を確認。
新しい10 mm上下実験も合格し、停止後に逐次判定と元の履歴判定が完全一致した。
微動最大3D差1.713 mm、時刻不整合0。指先力に短い8 N未満の過渡があり、
元の0.3 sim秒継続監視を維持する。全瞬間の力範囲や実機安全の保証ではない。
前の250 mmは上昇/通常補助の回復後に観測時刻不整合で停止し、下降未実行・不合格。
逐次集計版の250 mm上下往復は別の新規ログで検証する。

現在版の微動GUI確認：
`bash audits/z_grip_hold_calibration_20261123/run_incremental_micro10.bash`。
通常15/20 mm・250 mmの比較プロファイルは
`bash audits/z_grip_hold_calibration_20261123/run_native250.bash`。
いずれも保存後のGUI確認は30 wall秒で終了する。合否は上記の最新ログを参照。

2026-11-25の修正：共有native把持監視の時刻差−20 msちょうどがfloat丸めで
範囲外になる誤検知を、同じ境界の整数ns比較へ修正した。1 ns範囲外は引き続き拒否する。
283単体試験と修正後の既存X 5 mm実回帰（オフライン95/95）が合格。
元49ファイルの保護基準は変更せず、48件一致＋共有監視1件の意図的な修正をSHAで検証する。
250 mm専用executor版の中途停止は失敗として保存し、Z微動・長距離を再検証する。
[最新の実測結果とグラフ](../../../audits/z_grip_hold_calibration_20261123/index.html)に
合否・停止後把持・未実行事項を保存する。下記250 mm合格は11月23日の別試験である。

2026-11-23追記：**通常15 mm始動条件で250 mm指令の上下往復が実測合格**。
把持位置指令固定の明示プロファイルで、台車始動余裕14.572 mm→回復20.540 mm、
odom移動10.519 mm、補助中のworld XYずれ最大1.277 mmを確認した。
最大3D追従差9.992 mm、復帰後follower Z=-6.726 mm、物体Z=-3.400 mm。
10 mm予算内だが上限までの記録上の余裕は0.008 mmで、再現性・連続時間保証は未確認。
既存のX 5 mm実回帰も合格（最大3D差0.042 mm）。

245 mm指令の従来の補助必須試験は、残余裕約18 mmで台車が動かず未合格だった。
搬送完了と補助の実観測を分ける明示指定を追加し、245 mm・0.8 mm/sの上下試験を継続中。
過去の早期補助20 mm・上昇のみ・通常条件での中途停止は各保存結果に残す。

新設 `compliance_z_admittance.launch.py` を明示的に使う。従来の
`compliance_round_trip.launch.py` の既定X/XY動作は変更しない。
ROS 2 Humble / 既存Gazebo Fortress、既存の5関節position JTC、名前空間と安全中継を使用する。
本ページの値は監督下のシミュレーション実験値で、実機の安全定格ではない。

## 補助周期中の微小な速度反転（追加修正）

245 mm試験では上端でZアドミッタンスが約-2.8 µm/sへ反転した瞬間、
補助の評価が下降側へ切り替わり、十分な下降余裕で候補が同じプローブ上限となって停止した。
補助の評価方向を始動時に保持し、同じ方向の余裕回復後に新方向を受け付けるよう修正した。
回復済みの余裕で候補が頭打ちの場合は速度ランプで停止する。余裕不足での候補欠如は安全停止を維持する。
on/off、継続時間、速度・加速度・移動予算、F/T基準・homeは維持。247件の対象テストが成功。
修正後は通常補助の上昇に成功したが下降goalが時刻鮮度で拒否された。goal直前のclock更新で49区間下降を完了。
この245 mm試験は終了後のrecorder時刻不整合1行によりオフライン総合判定が不合格となった。
上昇判定中は受信を継続し、Z完了後は歴史ログ集計より先に両機の共有停止を確認する追加修正を検証する。
元の失敗ログを削除せず、10 mm・センサ鮮度・把持監視条件を維持する。

## 通常15 mm始動の250 mm上下往復

```bash
bash /home/dars5070/ros2_humble_ws/audits/z_grip_hold_calibration_20261123/run_normal250_hold.bash
```

スクリプトに完全なGUI launchコマンドを保存した。上昇/下降1 mm/s、台車補助の実観測が必須。
判定に用いたFz基準・homeは反転時も固定。停止後の把持保持を確認し、保存後のGUI表示は30 wall秒で終了する。
台車補助の有効化は`enable_base_assist`、実補助を必須とする試験指定は`z_require_base_assist_observed`（既定true）。
後者をfalseにする通常2C上昇往復では、補助未発生時に全記録の上向き余裕>15 mmとbase_cmd=0を要求し、
搬送の完了を判定する。実際に補助が動いた場合は通常の始動・回復・停止判定を全て適用する。
未発生の補助の資格フラグはfalseのまま。過去の不合格結果は書き換えない。

## 把持位置指令固定の切り分け（2026-11-23追加）

`z_grip_position_hold_validation:=true` は純Z上昇往復だけの診断指定。既定false。
元の`local_grip_maintenance`に代えて`z_grip_position_hold`を1台に1ノードだけ起動し、
準備時のgripper position指令を保持する。追加の閉じ/開きgoalを発行しない。
物理的な固定ジョイントではなく、元のgripper controllerと接触力学を維持する。
独立した接触・8..26 N・鮮度・共有停止監視を維持し、搬送前に両ノードのREADYと追加goalゼロを検査する。

この指定で10 mm上下往復は合格。最大3D差1.506 mm、復帰後follower高さ残差0.195 mm、
指先力17.17..20.20 N、追加goal数ゼロを確認した。
同じ指定の245 mm試験では上端leader244.996 / follower239.104 / object242.005 mm、
全体の最大3D差9.938 mmで、上昇の到達・力覚・把持保持は満たした。
ただし残り可動余裕約18 mmで台車が始動せず、補助の実動作を要求する判定が不合格となり下降は未実行。
通常15 mm条件の245 mm上下往復の合格を意味しない。
追加goalゼロでも実測gripper qの短い変動があり、把持補正だけを根本原因とはしない。

[診断報告・起動スクリプト](../../../audits/z_grip_hold_calibration_20261123/REPORT.md)と
[実測グラフ・動画・CSV](../../../audits/z_grip_hold_calibration_20261123/index.html)を参照。

## 連続上昇ランプの10 mm往復（2026-11-23）

```bash
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=2C enable_base_assist:=true \
  z_return_to_start:=true z_ascent_ramp_enabled:=true z_ascent_step_m:=0 \
  z_return_step_m:=0.005 z_return_speed_m_s:=0.001 \
  z_distance_m:=0.010 speed_m_s:=0.002 \
  z_mass_kg:=2 z_damping_ns_m:=10 z_force_deadband_n:=0.003 \
  z_margin_off_m:=0.020 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

上端leader9.999 / follower9.827 mm、最大3D追従差1.522 mm、復帰後follower0.179 mm。
再試験でも最大1.594 mm、復帰後0.197 mmで合格。
Fz基準・homeを反転時にリセットせず摩擦把持を保持。台車補助は許可されるが、この微動では余裕約55 mmで台車指令はゼロ。
実際の台車補助が動いた実績としては扱わない。

`z_ascent_ramp_enabled`は既定false。trueは純Z上昇往復かつ上昇区間分割なしに限定する。
既存の下降用五次速度ランプを使用し、既存の速度・加速度・関節上限を維持する。
10 mm超の新しい定速上昇では、leader速度が`z_max_speed_m_s`未満でなければ起動前に拒否する。
leaderとfollower上限が同速だと、定速区間で生じた遅れを取り戻す速度余裕がないため。
この正の速度余裕は必要条件であり、長距離の合格保証ではない。
上昇2 mm/sはこの10 mm試験で確認した値で、長距離全域の合格速度ではない。
同じ軌道のM2/D50ではフォロワー到達量5.331 mmで微動到達判定に不合格だった。
固定Fz基準だけでは荷重分配の変化を処理しきれておらず、未校正のモーメント補正や移動中の自動tareは有効化していない。
詳細は[追加試験報告](../../../audits/z_normal_round_trip_20261123/REPORT.md)、
[グラフ・GUI動画](../../../audits/z_normal_round_trip_20261123/index.html)を参照。

## ビルドと微小上下試験

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
colcon build --packages-select amir_compliance_control cooperative_transport_bringup --symlink-install
source install/setup.bash

# +5 mm。フォロワー台車は単一writerのゼロ指令。
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=1C enable_base_assist:=false \
  z_distance_m:=0.005 speed_m_s:=0.001 \
  z_mass_kg:=2.0 z_damping_ns_m:=10.0 z_force_deadband_n:=0.003 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

下降は `z_distance_m:=-0.005`。`z_phase:=2A enable_base_assist:=false` は同じ力覚追従に
上下IK余裕・水平台車候補のdry-runを追加する。候補を計算しても実台車指令はゼロ。
補助許可モードでの微小下降は `z_phase:=2C enable_base_assist:=true z_distance_m:=-0.005`。
この5 mm試験は合格したが、余裕約55 mmで台車は始動しなかった。低余裕での下降補助は未実行。
専用launchは常にCSVを記録する。
各試験は把持前に両アームの未把持+3/-3 mmの位置指令試験を行い、元の位置へ戻ってから
既存の接近・摩擦接触把持・静止tareへ進む。これは力覚試験とは別の位置API検証である。

起動時に出る `Z experiment output:` が保存先。正常終了・ログ保存・把持再確認後、
既定ではGUIを実時間30秒残して自動終了する。`keep_gui_open:=false` なら確認待機を省く。

## X/Z微動

```bash
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=1C enable_base_assist:=false \
  x_distance_m:=0.003 z_distance_m:=0.003 speed_m_s:=0.001 \
  z_mass_kg:=2.0 z_damping_ns_m:=10.0 z_force_deadband_n:=0.003 \
  headless:=false gui_nvidia_offload:=true
```

新XYZ経路でもXの力学状態は既存 `PlanarAdmittance` を使う。
Xは既存Phase 1と同じM2/D2/K0を既定とし、`x_mass_kg` / `x_damping_ns_m`で
既存運用値を明示できる。初回X/Z実測は試験プロファイルM0.5/D0.5だったため、値を区別して記録する。
既存と同じM2/D2でも各3 mmの実搬送を再試験し合格した。Yは開始位置保持。
既存X経路は別の既存ノードのままで、2DLSの実装やゲインをZのために書き換えていない。
初期X/Zベクトルの長さは10 mm以下、指令速度は5 mm/s以下。
実測合格値は上記1 mm/sで、許可範囲全体を試験済みとはしない。
姿勢条件を含む両アームのURDF経路検査に失敗した指令は開始しない。

## 台車補助

`z_phase:=2B` または `2C` と `enable_base_assist:=true` を明示する。
既存と同じ接近・把持を行い、フォロワー自身のwheel odom校正を未把持で追加する。
台車はXのみ、最大1 mm/s、加速度5 mm/s²、累積移動20 mm。
上下余裕は5 mm刻みで探索し、最初の不成立区間のみ1 mm刻みで再探索する。
刻みを細かくしても5 mmの安全余裕の差し引きは維持する。通常の探索上限60 mm、候補台車変位は[-5,0,+5] mm。

初期姿勢で±5 mm動くだけでは余裕低下が起きず、補助が動かないのが正しい。
数値的に余裕が小さい姿勢での検査結果は監査ディレクトリに保存。

上昇に限り、微動合格後の明示的な拡張実験がある。初回は途中停止で不合格。復帰25 mm版も台車20 mm移動上限で停止した。
以下は境界探索修正と復帰余裕20 mmへの見直し後、完走・余裕回復停止まで実測合格したコマンド。

```bash
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=2C enable_base_assist:=true reach_limited_upward_reference:=true \
  x_distance_m:=0.0 z_distance_m:=0.245 speed_m_s:=0.002 \
  z_mass_kg:=2.0 z_damping_ns_m:=50.0 z_force_deadband_n:=0.003 \
  z_margin_off_m:=0.020 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

この実験では固定±30 mmの上側クランプを、更新された自機IK上昇余裕から求める上限へ
置き換える。積分高さやhomeをモード切替でリセットしない。下側は元の-30 mm制限を残す。
大下降時の床・自己衝突は未検証なので、同様の大下降をこの引数では許可しない。
上昇目標も最大250 mmまでで、全経路の姿勢IK/関節速度事前検査に通る必要がある。

始動は `h_dir<15 mm` が0.3 sim秒継続。通常の復帰閾値は30 mm、拡張上昇試験では
実測と20 mm台車予算に基づく20 mmを使用する。`z_margin_off_m:=auto` はこの選択。
復帰25 mmの試験は上限20 mmで余裕22.5 mmまでしか回復できず不合格だった。復帰は閾値超過0.3秒。
これらは姿勢調整の実験閾値で、正式な安全距離ではない。
同点・改善なしの候補では台車を動かさず、補助が必要なのに候補がなければ両機停止を要求する。

上昇実測：leader244.995 / follower249.159 / object247.033 mm、最大3D追従差4.272 mm。
台車は推定余裕14.762 mmで始動し、20.554 mmでARM_ONLYへ戻り、移動16.501 mmで停止。
台車補助中の手先world XY変位は最大0.427 mm。未試験の大下降をこの上昇実績で合格扱いしない。

## 座標系と式

`B=follower/base_footprint`、`O=follower/odom`（+Zは平坦床上のworld +Zに整列）。
odom原点・yawをGazebo worldと同一とは仮定しない。制御にモデルGTを入力しない。
既存 `WrenchPreprocessor` がsensor→base-aligned graspへ回転・r×F変換し、静止tareと8 Hz LPFを行う。
追加の100個の静止filteredサンプルから残留平衡値を一度だけ凍結する。

```
delta_Fz = ez.T * R_B_to_O * (filtered_tared_force_B - frozen_static_mean_B)
Mz * dvz/dt + Dz * vz = deadband(delta_Fz)     # Kz = 0
delta_z += vz * dt
z_ref_O = z_home_O + delta_z
v_z_des_O = interval_average(vz) + kpz * (z_ref_O - z_actual_O)
```

原Fz支持荷重はゼロと仮定しない。`Fz_ref_N` を固定して記録し、`Fz_filtered_N` は
「固定基準＋制御に用いたfiltered増分」を足し戻した表示値。`delta_Fz_N` が実際の入力。
移動中の自動tareや目標高さの実測値上書きは行わない。
implicit Euler、5 ms以下の内部刻み、速度・加速度・到達範囲制限で積分する。
IK不能・偏差超過・飽和は積分を凍結し、両機停止へ進む。

```
v_arm_B = R_O_to_B * v_ee_des_O
          - [v_base_x - wz*p_body_y, v_base_y + wz*p_body_x, 0]
qdot = J_xyz.T * inv(J_xyz*J_xyz.T + lambda^2*I3) * v_arm_B
```

台車成分は校正済み実odom速度から減算する。XYZ 3×5が主タスクで、残る2次元nullspaceで
実現可能な姿勢変化を抑制し、全姿勢偏差を別監視する。任意6DoF追従とはしない。
既存のposition trajectory/servo補償・関節速度/加速度/余裕制限を通じて5関節へ送る。
同じ関節への別のZ writerは作らない。

## パラメータ

| 項目 | 新launchの既定/試験値 |
|---|---:|
| X仮想質量 / 粘性 / 剛性 | 既存Phase 1と同じ2 kg / 2 Ns/m / 0 N/m |
| Z仮想質量 / 粘性 / 剛性 | 2 kg / 10 Ns/m / 0 N/m |
| 拡張上昇のZ粘性 | 50 Ns/m（+5 mmと245 mm上昇で実測確認） |
| Z deadband | 0.003 N（静止ノイズ再確認が必要） |
| Z速度 / 加速度 | 0.002 m/s / 0.05 m/s² |
| Z位置ゲイン | 1 s⁻¹ |
| 最初のZ offset上限 | ±0.03 m |
| FTとアドミッタンス | native約100 Hz、source時刻で積分 |
| XYZ DLS/関節指令 | 50 Hz、区間平均アドミッタンス速度を使用 |
| 関節速度 / 加速度 / 余裕 | 既存0.03 rad/s / 0.15 rad/s² / 0.01 rad |
| XYZ tracking guard | 既存10 mm |
| grasp orientation guard | 既存0.01 rad |

仕様書の例Mz=2/Dz=50/deadband=0.5も実行したが、今回の微動の力増分が0.5 N未満で
追従不合格だった。deadband=0.02も不足し、上記の実験値を分けて記録している。
力・トルク停止値、URDF、既存Xゲインを緩和して成功扱いにしていない。

## 実測トピックとログ

- 入力：`/follower/ft_sensor`→既存前処理→`wrench_filtered`、`wrench_at_grasp_raw`。
- 自己状態：`/follower/joint_states`、`/follower/mecanum_drive_controller/odometry`。
- 唯一の要求writer：`/follower/follower_arm_only`。既存の`base_cmd`・`arm_cmd`要求から
  safety gate/interlockを経て、`rover_twist`/controller referenceとarm joint_trajectoryへ渡す。
- リーダー目標は `/leader/transport_goal` にだけ送る。フォロワーは購読しない。
- `trial/timeseries.csv`、`control_samples.csv/jsonl`、`events.jsonl`、`graph.json`、
  `experiment_policy.json`、`source_snapshot`、`z_motion_evidence.json`。
- `z_progress.json` とコンソールの `Z_PROGRESS` は評価用の実測進捗。フォロワーへは送らない。

図は次で生成する（終了したtrialディレクトリを指定）。

```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  /usr/bin/python3 tools/amir_z_report.py --case audits/z_trial_実行時刻/trial
xdg-open audits/z_trial_実行時刻/trial/z_index.html
```

Fz/高さ、上下余裕/閾値、XY偏差、台車指令/実odom、モード、台車間GT距離、把持力、IK残差を
同じsim時間軸で表示する。未計算の余裕は空欄とし、指令値から実測変位を作らない。
5 mm目標に対して単に10 mmの安全予算内というだけでは合格にしない。実測到達量も検査する。

## 動画取得

このPCの `org.gnome.shell.keybindings show-screen-recording-ui` はCtrl+Shift+Alt+R。
Gazeboの側面表示を開き、このキーで録画UIを表示し、Gazeboだけが入る領域を選んで開始する。
腕・台車・物体全体と、Z上下および水平台車移動が同時に見える範囲にする。
停止後は画面の録画停止操作で保存し、実行ディレクトリ名と動画ファイル名を対応させる。
既存の保存例は `~/Videos/スクリーンキャスト/`。
動画は実時間、CSV/グラフはsim時間。録画の描画負荷も加わるため、速度比較にはCSVを使う。
合格した復帰20 mm版は
`audits/z_admittance_20261121/up_assist245_recovery20/z_review.webm` にブラウザ表示用動画を保存。
元のAVIは同じディレクトリの`z_transport.avi`。録画の626フレーム・1 fpsとwall/sim対応を保持し、
レビュー版ではCSVの直近過去値で状態字幕を表示する。`z_review_provenance.json`に変換根拠・SHAを保存。

復帰25 mm版は `audits/z_admittance_20261121/up_assist245_D50/z_transport.avi` に
実際のGazebo画面を1 fpsで取得済み（不合格ケースの動画）。同名JSONにwall/sim対応を保存。
保存済み・未取得を区別し、動画を等速シミュレーションとは扱わない。

GUI実行中に別ターミナルから、このtrial所有のGazeboウィンドウだけを収録する方法：

```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  /usr/bin/python3 tools/amir_gazebo_window_video.py \
  --case audits/実行ディレクトリ/trial --output audits/実行ディレクトリ/new_capture.avi \
  --fps 1 --duration-s 1000 --title 'Z transport'
```

出力先は未作成のファイル名を使う。`command.json`のpartitionとウィンドウPIDを照合し、
他の画面を撮影しない。動画と同名JSONに各フレームのwall/sim時刻を記録する。

## 検証と未確認範囲

[Phase 0監査](../../../audits/z_admittance_20261121/PHASE0.md)、
[試験結果と残課題](../../../audits/z_admittance_20261121/REPORT.md)を参照。
大下降の台車補助、自己衝突の完全な配置空間検査、実機の荷重校正・IMU/距離センサによる
単独安全保証は未検証。Z台車候補はURDF位置/姿勢IKと関節制約の判定であり、
完全な接触力学・衝突証明ではない。共有の実験用距離/姿勢/把持停止監視を併用する。


## 上昇後に開始高さへ戻す（追加）

`z_return_to_start:=true` を付けると、上昇の実測到達・把持・台車停止を確認してから、
リーダーだけへ開始高さまでの負Z目標を順に送る。`z_top_hold_s:=2.0` は上端の保持時間（sim秒、2〜10）。
フォロワーのtare・Fz基準・home・Z積分値を反転時にリセットしない。
往復モードの下降は、既存の速度・加速度上限を守る五次速度ランプ＋定速＋減速ランプ。
長距離の位置五次補間で下降開始が遅れ、正側の残留Fzで上昇が続く初期版の失敗に対応した。
上昇と片道下降の軌道は従来どおり。`z_return_speed_m_s:=auto` はmin(上昇速度,1 mm/s)。
下降2 mm/sでは10 mm往復の残留高さが到達条件を満たさず、下降速度を抑えた。
明示した下降速度も上昇速度を超える設定は拒否する。
連続下降では途中の力変動で10 mm監視が作動したため、`z_return_step_m:=0.005`で最大5 mmずつ下降する。
区間の指定範囲は1〜5 mm。区間間も局所追従を継続し、局所速度とFK誤差が収束した後に次のリーダー目標を送る。
245 mmは49区間。1 mm/sで軌道運動時間の合計321.5625 sim秒に、各区間のリーダー終端保持と
フォロワー収束待ちを加える（上昇・準備・最終保持を除く）。
一定粘性50の連続下降は遅れが蓄積して姿勢監視で停止したため、区間間の収束待機を追加した。
途中で試した非対称粘性は最終実装から削除し、既存のフォロワー・一定粘性・力基準を維持する。
リーダー目標・物体GTはフォロワーへ入力せず、評価側の10 mm実測差監視で共有停止する。
元の把持高さより下へ降ろす機能とは区別する。既定falseでは従来の上昇のみ。
補助で移動した台車を強制的に元位置へ戻すことはせず、下降方向の余裕が十分なら停止を維持する。

確認済みの10 mm往復（一定粘性、フォロワー台車停止）：

```bash
ros2 launch cooperative_transport_bringup compliance_z_admittance.launch.py \
  z_phase:=1C enable_base_assist:=false \
  z_return_to_start:=true z_top_hold_s:=2.0 \
  z_return_step_m:=0.005 z_return_speed_m_s:=0.001 \
  z_distance_m:=0.010 speed_m_s:=0.001 \
  z_mass_kg:=2.0 z_damping_ns_m:=50.0 z_force_deadband_n:=0.003 \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

`micro_steps5_D50_10mm`では往復11項目とオフライン確認に合格。
開始高さへの復帰差はフォロワー約0.36 mm、物体約0.18 mm、最大3D追従差3.023 mm。
245 mm往復は未達。`full_245mm_steps5_D50`では上昇中に実測差10.005 mmで停止し、下降未実行。
従来の245 mm上昇だけの合格実績を往復の合格とはしない。
上昇の既存10 mm監視・把持力・接触・台車移動上限を下降中も維持する。
アームの下降方向の余裕はh_downで判定し、台車の実速度を引き続きXYZ IKで相殺する。

ログの `leader_translation` / `HOLD` は上昇と上端保持、
`z_lowering` / `z_lower_settle` / `z_lower_hold` は下降・フォロワー収束待ち・下降後の保持。
収束待ちは各区間でフォロワー自身の積分速度50 µm/s未満・FK追従誤差0.1 mm未満が0.5 sim秒継続するまで。
1区間で30 sim秒を超えたら停止し、不合格とする。最後にさらに2 sim秒保持し、実測高さを判定する。
`z_motion_evidence.json` で両方向の実測変位と全行程の追従差・Fz基準固定を判定する。
グラフでは下降区間を青く塗る。反転経路は両アームの未変更URDFで事前検査し、
実際の下降直前にもリーダーが現在qから非同期IK検査する。

追加分の試験結果は [往復検証報告](../../../audits/z_round_trip_20261121/REPORT.md)。

## 台車補助を含む分割上昇（2026-11-22追加）

`z_ascent_step_m:=0.005` を明示すると、往復モードの上昇も最大5 mmずつ指令する。
既定0は元の連続上昇。範囲は0または1〜5 mmで、往復を指定しない場合は有効化を拒否する。
局所速度50 µm/s未満・FK誤差0.1 mm未満が0.5 sim秒続いてから次のリーダー目標を送る。
各区間の待機は最大30 sim秒、Fz基準・home・積分値は維持する。
フォロワーの制御則、台車始動条件、移動上限、指令writerは変更しない。

台車を許可した10 mm微動と、可動余裕が不足する高さでの実補助を別試験として判定する。
台車許可だけで「台車補助を実測した」としない。
[今回の試験と起動条件](../../../audits/z_base_round_trip_20261122/REPORT.md)。

### 早期補助の20 mm統合検証

`z_early_assist_validation:=true` は通常15 mm始動条件と別の、明示的な検証用プロファイル。
台車を許可した2C・純Z上昇復帰・距離20 mm以下に限る。
初期姿勢の未変更URDFの探索値243 mm（保守余裕20 mm込み）からon228/off233 mmを導いた。
探索上限280 mm、刻み20 mm、境界精査1 mmを使用する。刻みを大きくした分も保守余裕として差し引く。
`z_margin_on_m`・`z_reach_probe_step_m`・`z_reach_probe_max_m`の非既定値はこの明示的試験だけ許可する。
通常のon15/off20 mm・5 mm探索、台車速度/移動上限、アーム制御則は変更しない。
結果の `assist_validation_profile=early_reserve` / `normal_15mm_assist_policy_qualified=false` で区別する。
詳細な起動条件・合否・動画は上記の今回の報告書を参照。

## Z記録入力の時刻整合（2026-11-24）

上昇判定は読み取り専用workerで行いmainで受信を継続。Z完了後は履歴集計より先に共有停止する。
さらに、Zの計測行を作る前にclock・両機joint/F/T/odom・filtered F/T・評価GT receiptを既存鮮度内へ整合させる。
時刻書換え・補間はしない。待機中の全実入力を`z_observer_unaligned.jsonl`、eventsに索引として保存。
有効観測間隔50 ms sim、整合待ち50 ms sim/150 ms wallを超えたら共有停止する。
CSV行数・有効観測間隔・待機時間・未整合入力全件の保存もオフライン判定する。
247件の単体試験が成功。X/Y制御・記録経路と元のセンサ/URDF/controller/APIは変更しない。

M2/D5/K0・0.8 mm/sの10 mm試験では最大3D差1.55 mmで合格した。
245 mm試験は余裕約18 mmで補助未観測、かつHOLDに受信時刻不整合6行があり不合格。
上記整合処理の追加後、微動から再検証する。既定ゲインの変更ではなく比較用の明示指定である。


### 軽量シミュレーション環境（2026-11-27）

`compliance_z_admittance.launch.py` は `simulation_profile:=lightweight` を既定とする。
既存の上下往復スクリプトにも適用される。新しいGUI設定ファイルの導入時に一度ビルドする。

```bash
colcon build --symlink-install --packages-select cooperative_transport_bringup
source install/setup.bash
```

- 36分割の接触監視は既存Gazebo直結aggregatorを維持し、未使用のROS Contactsブリッジ2プロセスを起動しない。
- 描画センサが存在しないことを実URDFで検査し、サーバーの描画用Sensorsプラグインだけを除去する。Contact/ForceTorqueは残す。
- GUIは同じ視点・操作で1000×680にし、光源の影を無効化する。ウィンドウは手動で拡大可能。
- 元URDF/controller/worldは編集しない。生成worldだけの表示差分を検証し、その実際のworldに安全プロファイルを導出する。
- 4 ms物理刻み、100 Hz F/T、30 Hz接触センサ、50 Hzフォロワー制御、10 mm追従監視を維持する。

旧表示・raw ROS Contactsが必要な場合は `simulation_profile:=baseline` を指定する。
lightweightでraw Contacts購読者が見つかった場合は、把持後の輸送を開始せず停止する。
このprofileはnative friction専用で、base fixture/contact CFM比較との併用は拒否する。
通常の `compliance_round_trip.launch.py` の既存モード選択・制御既定値は変更していない。

比較結果・変更差分・実測グラフは `audits/sim_environment_20261127/index.html` を参照。
