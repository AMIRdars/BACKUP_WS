# world座標での変位追従

元CSV: `/home/dars5070/ros2_humble_ws/audits/dual_arm_extended_push_20261116/gui_inertia/trial/timeseries.csv`

t0=97.268 s。最初の引き動作から押し終端の保持まで4457行を使用。

各手先・物体のworld位置から、それぞれのt0位置を減算する。ローカルxの符号を単に反転した図ではない。TCPは実測関節角のFKと台車GT姿勢から算出、物体はGazebo GT。いずれも評価用。同じロガー行の直近記録を用い、同時刻補間やゼロGTスタンプの補完はしない。

最大3D追従誤差: 2.510893 mm（許容10 mm）。元の合格判定の最大値とも一致。横軸は動作開始からの観測sim時間。既存の関節姿勢グラフの0秒基準とは異なるため、両方に絶対sim時刻を表示する。

HTMLのX/Y/Z選択は変位グラフの表示軸だけを変える。誤差は常に3Dノルム。姿勢スライダ操作に追従してマーカーが移動し、追従グラフの時刻操作も姿勢表示を近傍記録へ合わせる。最終HOLDは元の姿勢スライダ範囲外のため、その区間では姿勢を同期せずその旨を表示する。

グリッパー力は左右それぞれの指先F/Tセンサ座標の|Fx| [N]。各ロガー行の最新監視値であり、指センサ元時刻はCSVにない。欠測は0に置き換えない。時刻スライダを変位・姿勢図と連動し、接触状態も表示する。gripper_forces.csv/png/pdfとgripper_summary.jsonに保存。8..26 N線は既存のシミュレーション監視範囲。

再生成:
```bash
PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 tools/amir_following_plot.py --case /home/dars5070/ros2_humble_ws/audits/dual_arm_extended_push_20261116/gui_inertia/trial --posture /home/dars5070/ros2_humble_ws/audits/dual_arm_extended_push_20261116/posture
```
