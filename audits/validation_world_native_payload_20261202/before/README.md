# AMIR740 独立検証ワールド（1 kg）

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

共通の床は10×6 m、重力9.81 m/s²、ステップ1 msです。搬送物`cooperative_payload`は1.50×0.20×0.10 m、質量1.0 kgの動的直方体で、慣性は寸法から計算します。開始/終了中心x=−3.5/+3.5 mです。2026-12-02の高さ修正では、`compliance_z_lower_return.launch.py`の実SDFと同じ**物体中心Z=0.650 m**に変更しました。直方体の厚さが0.10 mなので、開始・終了・持ち替えの全支持台上面は**0.600 m**です。初期浮上隙間は0で、支持台に自然接触して静置します。固定拘束や補助把持力プラグインは追加しません。

高さ変更に伴う初期アームと物体の重なりを避けるため、`avoid`の両機はY=−0.20 mへ、`over`の両機はX方向に−0.20 mずらして待機させます。`over`の台車レーンy=±1.05 mと、`regrasp`の初期配置は維持します。実衝突形状の初期AABB間隔は50 mm以上を確認しています。物体XY・長手方向・寸法・質量は高さ修正前と同じです。

## 生成・モデル監査

```bash
python3 src/humbleble_ws/amir_transport_world/scripts/generate_worlds.py
ros2 run amir_transport_world audit_model.py --output /tmp/amir_world_model_audit
```

パラメータは`config/obstacle_parameters.yaml`に集約しました。`robot_lane_y`は実際のoverスポーン位置へ反映します。迂回レーンは通路幅と隙間から導出します。生成対象はこのpackageのworlds、launch時は試行保存先内のworldsだけです。実在するSTL・primitive衝突形状、FK、homeからの既存IKを使った監査結果をJSONに出します。初期AABB衝突チェックは掃引体積・自己衝突の検証を代替しません。

## 現在の成立範囲

現在の初期TCP高さは約0.657 mです。高さ修正後の物体中心0.650 mについて、既存IKのhome近傍・姿勢保持解が成立しました。ただし、新しい1 kg物体の把持方向・開口・接近経路は未校正です。初期配置は把持済み状態ではありません。

今回の高さ合わせはユーザー指定による元仕様の仮定支持台高さ0.18 mからの変更です。`over`の障害物高さ0.23 mは維持しているため、物体下面0.60 mは既に通過基準0.28 mより上です。この設定だけで「持ち上げが必須の乗り越え課題」とは判定しません。持ち上げ量を評価する際は障害物高さを別途設計・検証する必要があります。

このlaunchの完了範囲は**ワールド表示・動的物体の支持・2台の静止配置・既存センサ/controller接続**です。新しい1 kgブロックの把持、持ち上げ、迂回、乗り越え、設置、解除・再把持・ゲート通過は個別の未校正工程です。既存0.5 kg物体の把持証明やゲインを、そのまま新しい物体の成功証明として使用しません。自動搬送や自動行動選択ノードは起動しません。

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

高さ修正後は3ワールドの2台・GUI付き起動を再確認しました。全ケースで実測中心Z≈0.6499994 m、下面Z≈0.5999994 m、支持台接触、両機のF/T・joint_states、各4 controller active、未要求のarm/base command writerなし、終了後の所有プロセス残存0を確認しています。生成・幾何・検証ロジックのpytestは12件合格です。既存Z試験117ソースのハッシュは今回の修正で変化していません。既存搬送の動力学的な回帰試験は再実行していません。

[高さ修正後のGUI・時系列・判定JSON付きHTML報告](../../../audits/validation_world_height_20261202/index.html) に変更理由と実測値を記載しています。[修正前の0.18 m支持台での報告](../../../audits/independent_worlds_20261201/index.html)も保存しています。把持を含む仕様書全体の合格判定は未達です。
