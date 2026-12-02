# AMIR740 独立検証ワールド（従来上下試験の物体）

ROS 2 Humble / Gazebo Fortress 6 / SDF 1.8。既存ワールド・URDF・搬送制御を変更せず、`avoid`（迂回）、`over`（乗り越え）、`regrasp`（持ち替え）を追加します。

## 起動

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

# ワールド＋既存の2台bringup。把持・搬送コマンドは発行しません。
ros2 launch amir_transport_world validation_world.launch.py \
  scenario:=avoid headless:=false gui_nvidia_offload:=true

# 別試験では scenario:=over または scenario:=regrasp
# ワールドのみを表示する場合：spawn_robots:=false
# GUIを使わない場合：headless:=true
```

既定でROS domain 230、起動ごとに固有のIGN_PARTITIONを使用します。起動ログに保存先、domain、partitionを表示します。`output_directory:=/absolute/new/run`で保存先を指定できます。終了はCtrl+Cです。既存bringupを`launch_sim=false`で再利用するため、そのlaunchの全Gazeboプロセス終了処理は呼びません。

Gazeboのリソース探索はインストール済み`ros_gz_sim`を再利用します。終了時はこのlaunchが作ったGazeboプロセスグループだけを終了し、`gazebo_cleanup.json`に残存確認を保存します。GUIは壁越しに配置を確認しやすい俯瞰視点です。

モデル名・ROS名前空間は既存の`leader` / `follower`です。TFは各namespace内で`leader/…`、`follower/…`に分けます。台車パラメータは既存YAMLを複製し、フレーム名と自機odomのTF出力だけをこの試験用に設定します。車輪寸法、関節、controller APIやゲインは変更しません。カメラ・LiDARと未使用の描画センサ系は起動せず、Contact・ForceTorqueは有効です。

## ワールドの内容

| scenario | 内容 |
|---|---|
| avoid | 幅3.5 mの通路、北側の0.60×2.25×0.80 m障害物、南側1.25 mの隙間。候補レーンy=−1.125 m。 |
| over | 幅2.9 m、中央0.60×0.65×0.23 m障害物、台車候補レーンy=±1.05 m。搬送物長手軸はY。 |
| regrasp | 幅4.0 m、幅0.70 m・奥行1.50 mのゲート、一時支持台x=−1.5 m。 |

共通の床は10×6 m、重力9.81 m/s²、ステップ1 msです。2026-12-02の追加指定により、搬送物`cooperative_payload`を`compliance_z_lower_return.launch.py`の実行済みSDFと同じパラメータへ変更しました。ローカル寸法は**1.20×0.03×0.08 m、質量0.5 kg、roll=π/2**です。横倒し姿勢でのworld寸法は1.20×0.08×0.03 m（overはさらにyaw=π/2）になります。慣性は元SDFのIxx=0.000304、Iyy=0.060267、Izz=0.060038 kg m²、非対角0をそのまま使用し、均質直方体から再計算して丸め値を変えることはしません。

物体中心Zは**0.650 m**を保ち、world鉛直厚さ0.03 mに合わせて開始・終了・持ち替えの全支持台上面を**0.635 m**へ変更しました。開始/終了中心x=−3.5/+3.5 m、初期浮上隙間0です。物体の摩擦μ=μ2=10、contact kp=100000、kd=50、max_vel=0.01、min_depth=0.0001と、可視・衝突形状、色、self_collide=false、allow_auto_disable=falseも従来モデルに合わせています。元仕様書の1 kg条件は現在の既定には適用しません。固定拘束や補助把持力プラグインは追加しません。

`avoid`の両機はY=−0.20 m、`over`の両機はX方向に−0.20 mずらした待機配置を引き継ぎます。`over`の台車レーンy=±1.05 mと、`regrasp`の初期配置、各物体のXYと長手方向は維持します。

## 生成・モデル監査

```bash
python3 src/humbleble_ws/amir_transport_world/scripts/generate_worlds.py
ros2 run amir_transport_world audit_model.py --output /tmp/amir_world_model_audit
```

パラメータは`config/obstacle_parameters.yaml`に集約しました。`robot_lane_y`は実際のoverスポーン位置へ反映します。迂回レーンは通路幅と隙間から導出します。生成対象はこのpackageのworlds、launch時は試行保存先内のworldsだけです。実在するSTL・primitive衝突形状、FK、homeからの既存IKを使った監査結果をJSONに出します。初期AABB衝突チェックは掃引体積・自己衝突の検証を代替しません。

## 現在の成立範囲

現在の初期TCP高さは約0.657 mです。物体中心0.650 mについて、既存IKのhome近傍・姿勢保持解が成立しました。物体モデルは既存上下試験と一致しますが、この3ワールドでの接近・把持動作はまだ実装・検証していません。初期配置は把持済み状態ではありません。

今回の高さ合わせはユーザー指定による元仕様の仮定支持台高さ0.18 mからの変更です。`over`の障害物高さ0.23 mは維持しているため、物体下面0.635 mは既に通過基準0.28 mより上です。この設定だけで「持ち上げが必須の乗り越え課題」とは判定しません。持ち上げ量を評価する際は障害物高さを別途設計・検証する必要があります。

このlaunchの完了範囲は**ワールド表示・動的物体の支持・2台の静止配置・既存センサ/controller接続**です。把持、持ち上げ、迂回、乗り越え、設置、解除・再把持・ゲート通過は各ワールドで検証が必要です。床・支持台の摩擦、物理刻みやworldプラグインは検証環境の設定を維持しており、従来と同じ把持成功率を保証するものではありません。自動搬送や自動行動選択ノードは起動しません。

## 記録

試行保存先の`scene_status.json`と`scene_timeseries.csv`に、評価用物体姿勢・実姿勢を考慮した最低点、支持台接触、取得できた指先力・関節/FTの有無、controller状態、command publisher一覧を記録します。world GTはこの読取専用observerへだけ接続し、フォロワへの目標にはしません。

支持台の実接触センサから提供されたwrenchは原文をJSONに残します。座標系と正味支持反力の校正は未完了であり、欠測をゼロに置き換えません。これを用いた荷重抜けの成立判定や把持解除の自動インターロックはまだ実装していません。overの最低点基準は障害物高さ+0.05 m（既定0.28 m）です。

## 既存サーバへの追加スポーン

二重スポーンを防ぐため通常は上記launchだけを使用してください。ワールドを先に`spawn_robots=false`で起動した場合のみに、同じ`IGN_PARTITION`と`ROS_DOMAIN_ID`で次を使用できます。

```bash
# 先に起動したワールドのログに表示された値を使う
export IGN_PARTITION=amir_validation_...
export ROS_DOMAIN_ID=230
ros2 run amir_transport_world spawn_amir.sh avoid
```

このwrapperも既存bringupを再利用します。独自URDFを渡す場合はnamespaceに対応する展開済みleader/followerモデルを別々に渡してください。モデル名を変えた裸のspawnや、namespace未設定モデルの複製は行いません。

## 検証結果

既存上下試験SDFをfixtureにした比較で、全ワールドの可視・衝突寸法、質量、全慣性成分、摩擦・接触パラメータの一致を確認しました。単体試験12件合格。3ワールドの2台・GUI付き起動でも中心Z≈0.649999 m、下面Z≈0.634999 m、支持台接触と既存controller/センサを確認し、終了後の所有プロセス残存は0です。既存上下試験の117ソースはハッシュ一致。既存搬送の動力学的な回帰試験は再実行していません。

[従来物体への統一後のHTML報告](../../../audits/validation_world_native_payload_20261202/index.html)に比較・GUI・実測結果を記載しています。[以前の高さのみ修正した報告](../../../audits/validation_world_height_20261202/index.html)と[初期の1 kg仕様の報告](../../../audits/independent_worlds_20261201/index.html)も保存しています。把持を含む仕様書全体の合格判定は未達です。
