# 固定追従：姿勢ログ

対象: `/home/dars5070/ros2_humble_ws/audits/gazebosim_commands_20261202/x_arm_pull_push/case/trial`

解析区間: leader_translation + leader_push, sim 105.936–147.272 s。図の0秒は sim 101.212 s。

関節角はJointState実測値。TCPの位置・クォータニオン・相対回転ベクトルは、保存されたgenerated URDFのbase_footprint→tcp_link全チェーンで再計算した値です。独立した姿勢センサの測定ではありません。

TCPはEuler角の特異姿勢付近を取るため、姿勢変化は相対回転ベクトル[deg]とそのノルムで表示します。左右はそれぞれ自身の台車座標です。

同じJointState時刻の繰り返し行は除去し、各CSVに元の関節時刻と最初の観測時刻を残しました。観測時刻はロガーのsim時刻であり、非同期のclock更新により関節スタンプより数ms遅れる行もそのまま保持しています（時刻差範囲はsummary.json）。台車は元ログの平面yawのみを出力し、未記録のroll/pitchを補っていません。台車・物体の相対回転は解析区間開始を基準にしています。GTは評価専用で、GT受信時刻と元スタンプをCSVに保持しています。

| Robot | Joint | 開始 [deg] | 終了 [deg] | 変化 [deg] |
|---|---|---:|---:|---:|
| leader | Joint_1 | 0.00000 | -0.00014 | -0.00014 |
| leader | Joint_2 | 80.21409 | 122.37019 | 42.15610 |
| leader | Joint_3 | -91.67325 | -125.68525 | -34.01200 |
| leader | Joint_4 | 11.45916 | 3.31507 | -8.14409 |
| leader | Joint_5 | 89.99998 | 89.99998 | -0.00000 |

leader: TCP変位 [-212.99929935086143, 0.00012125897192760774, -6.443576072712176e-05] mm。初回active姿勢からの回転角最大 0.0084172 deg。最小URDF関節余裕 4.41288 deg (Joint_3)。

| follower | Joint_1 | 0.00000 | -0.00162 | -0.00162 |
| follower | Joint_2 | 80.21409 | 28.47051 | -51.74358 |
| follower | Joint_3 | -91.67325 | -10.37530 | 81.29794 |
| follower | Joint_4 | 11.45916 | -18.05194 | -29.51110 |
| follower | Joint_5 | 89.99998 | 89.99998 | -0.00000 |

follower: TCP変位 [210.666834660303, -0.02017104072970976, 0.25273708993345245] mm。初回active姿勢からの回転角最大 0.2099000 deg。最小URDF関節余裕 9.60445 deg (Joint_3)。

元手順判定: True。リーダー完了: True。error: None。

厳密受入判定: 未評価。未合格項目: []。姿勢図の作成によって元の判定は変更していません。

再生成:
```bash
cd /home/dars5070/ros2_humble_ws
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 tools/amir_posture_logs.py --case /home/dars5070/ros2_humble_ws/audits/gazebosim_commands_20261202/x_arm_pull_push/case/trial --output /tmp/amir_posture_new
```

閲覧: `index.html`をブラウザで開き、スライダで実測姿勢を確認できます。PNG/PDFは時系列・静止姿勢図、CSVは全保存区間を収録しています。
