# 固定追従：姿勢ログ

対象: `/home/dars5070/ros2_humble_ws/audits/dual_arm_extended_push_20261116/gui_inertia/trial`

解析区間: leader_translation + leader_push, sim 97.268–138.600 s。図の0秒は sim 91.876 s。

関節角はJointState実測値。TCPの位置・クォータニオン・相対回転ベクトルは、保存されたgenerated URDFのbase_footprint→tcp_link全チェーンで再計算した値です。独立した姿勢センサの測定ではありません。

TCPはEuler角の特異姿勢付近を取るため、姿勢変化は相対回転ベクトル[deg]とそのノルムで表示します。左右はそれぞれ自身の台車座標です。

同じJointState時刻の繰り返し行は除去し、各CSVに元の関節時刻と最初の観測時刻を残しました。観測時刻はロガーのsim時刻であり、非同期のclock更新により関節スタンプより数ms遅れる行もそのまま保持しています（時刻差範囲はsummary.json）。台車は元ログの平面yawのみを出力し、未記録のroll/pitchを補っていません。台車・物体の相対回転は解析区間開始を基準にしています。GTは評価専用で、GT受信時刻と元スタンプをCSVに保持しています。

| Robot | Joint | 開始 [deg] | 終了 [deg] | 変化 [deg] |
|---|---|---:|---:|---:|
| leader | Joint_1 | -0.00000 | -0.00014 | -0.00014 |
| leader | Joint_2 | 80.21409 | 122.37017 | 42.15608 |
| leader | Joint_3 | -91.67325 | -125.68524 | -34.01199 |
| leader | Joint_4 | 11.45916 | 3.31508 | -8.14407 |
| leader | Joint_5 | 89.99998 | 89.99998 | -0.00000 |

leader: TCP変位 [-212.99919634558606, 0.00012125843150288504, -6.48142729486878e-05] mm。初回active姿勢からの回転角最大 0.0001440 deg。最小URDF関節余裕 4.41251 deg (Joint_3)。

| follower | Joint_1 | 0.00000 | 0.01041 | 0.01041 |
| follower | Joint_2 | 80.21409 | 28.19346 | -52.02063 |
| follower | Joint_3 | -91.67325 | -9.76493 | 81.90832 |
| follower | Joint_4 | 11.45916 | -18.29926 | -29.75842 |
| follower | Joint_5 | 89.99998 | 89.99998 | -0.00001 |

follower: TCP変位 [210.8128094336671, 0.1241109061912925, 0.8260711669245691] mm。初回active姿勢からの回転角最大 0.1987711 deg。最小URDF関節余裕 9.71871 deg (Joint_3)。

元手順判定: True。リーダー完了: True。error: None。

厳密受入判定: True。未合格項目: []。姿勢図の作成によって元の判定は変更していません。

再生成:
```bash
cd /home/dars5070/ros2_humble_ws
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 tools/amir_posture_logs.py --case /home/dars5070/ros2_humble_ws/audits/dual_arm_extended_push_20261116/gui_inertia/trial --output /tmp/amir_posture_new
```

閲覧: `index.html`をブラウザで開き、スライダで実測姿勢を確認できます。PNG/PDFは時系列・静止姿勢図、CSVは全保存区間を収録しています。

<!-- WORLD_FOLLOWING_REPORT -->

## 追加：world座標での変位追従

HTML上部に両手先と物体中心の変位比較（X/Y/Z切替）と3D追従誤差を追加した。各対象の最初の引き動作時のworld位置を差し引く。最大3D誤差は2.510893 mm。時刻スライダは姿勢図と近傍記録で連動し、同期補間はしない。最終保持判定時刻まで4457行を使用する。

`following_world.png/pdf`、`following_timeseries.csv`、`following_summary.json`と`FOLLOWING.md`を参照。再生成は`tools/amir_following_plot.py --case <trial> --posture <既存姿勢出力>`。元CSV・実行結果・制御コードは変更しない。数値検査9件と実ブラウザの操作検査を通過。

<!-- GRIPPER_FORCE_REPORT -->

## 追加：各時刻のグリッパー把持力

同じHTMLにLeader/Follower各左右、計4本の指先センサ|Fx| [N]を追加。指ごとに表示切替でき、時刻スライダと変位・姿勢表示が近傍観測時刻で連動する。選択時刻の力と左右接触状態を数値表示する。

sim 97.268–140.600 sの4457観測行。指先センサ元時刻は元CSVにないため厳密なセンサ同期・鮮度は主張しない。各行の最新監視値で、数値補間せず欠測を0にしない。8–26 Nは既存シミュレーション監視範囲。今回の表示区間は4指すべて接触あり、欠測なし。全指を通した力の範囲13.7483–21.2892 N。

`gripper_forces.csv/png/pdf`と`gripper_summary.json`を参照。ツール`tools/amir_following_plot.py`で再生成可能。数値検査17件合格、実ブラウザ検査38件合格、全4457行の埋め込み値と元CSVの一致・元CSVハッシュ不変を確認。制御・URDFは変更していない。
