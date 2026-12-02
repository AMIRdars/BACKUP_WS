# Phase 3 全工程の軽量化・実測検証（2026-11-20）

## 状態

**全工程の標準試験は完了・合格。追加の独立したCSV出力後F/T再観測はデータ不足で未確認。成功と追加観測の失敗を区別して保存した。**

- `baseline_gui`: 元の記録方式。接近・把持・搬送初期103.96 sim秒まで測定後、比較用の予定SIGINTで停止。`passed=false`（`requested stop signal: SIGINT`）。安全停止・把持保持・グリッパ制御有効、残存子PIDなしを確認。
- `optimized_gui`: 新しい記録保持方式で、X 1 m / Y 0.5 mの全距離をGUI付きで実行し正常終了。停止後の判定・CSV出力・子プロセス終了まで確認した。全工程は3105.78壁時計秒（約51.76分）。
- 比較元と変更後で、制御・安全監視のソースSHAは同一。実行開始時点の差は `tools/amir_af_trial.py` と追加 `tools/compact_history.py` のみ。
- 両試験とも指令・ゲイン・50 Hz・許容差10 mmをユーザー指定どおり維持。URDF、物理刻み、controller/API、センサ、接触、力の停止値は変更していない。


## 全工程の最終結果

- **搬送86/86、報告116/116合格**。`optimized_gui/case/trial/result.json` と `phase3_evidence.json`。
- リーダー手先の実変位: X 1000.127 / Y 499.885 mm。物体中心: X 1001.177 / Y 502.299 mm。フォロワー手先: X 1002.443 / Y 504.231 mm。
- 最大3D追従差 **5.387510 mm**（許容10 mm）。物体終端誤差 **2.582775 mm**。最大把持点相対ずれ: leader 3.520608 / follower 3.166889 mm。
- 両機の実停止・停止時の物理把持保持・グリッパcontroller有効を確認。残存子PID **0**。
- 制御更新 **50.000 Hz**、アドミッタンス **99.999 Hz**。名目搬送/HOLDの受信制御55,146更新にsource間隔欠落なし。開始前4秒も含む55,346更新の保存数値ソース再生は指令誤差 **0**。
- 時系列 **138,844行 / 1,017,602,246 bytes**、詳細制御 **242,864行 / 725,629,271 bytes**。双方とも元ファイル・旧方式・新方式の全ファイルSHA256一致（`optimized_gui/full_csv_integrity.json`）。全受信ログを維持。
- 最大評価ノードRSSは4270.1 MiB。全距離の旧方式RAMとの直接比較は行っていない。約33%減という比較は前述の同じ60～100 sim秒区間。
- 全工程51.76壁時計分。名目搬送とHOLDの表示計測は1103.324 sim秒 / 2587.750 wall秒（RTF約0.426）。指定2 mm/sの長い五次軌道であり、GUI表示を実時間動作として扱わない。

### 停止後の処理時間と追加の削減

物理試験では、実停止確認後の評価55.39秒、時系列CSV52.45秒、詳細制御CSV108.37秒を測定。受信JSON全件保持・CSV化には依然負荷がある。

| 同じ全距離データの解析比較 | 旧版 | 新版 |
|---|---:|---:|
| 数値評価CPU | 56.766秒 | 52.885秒（6.8%減） |
| 報告書全プロセスCPU | 118.870秒 | 107.460秒（9.6%減） |
| 報告書ピークRSS | 8,495,716 KiB | 6,500,788 KiB（23.5%減） |

数値評価は実行時・旧版・新版の86項目と評価JSONが完全一致。報告書の116項目とPNG全3枚もバイト一致。全点を描画し、過去の元結果は書き換えていない。CPU/RSSはいずれも単回測定で、ソフトウェア変更による全体RTFの改善とは別の指標。

### 把持の判定範囲と追加観測の失敗

受信native monitor各129,279件で両機の左右接触継続を確認。瞬時の力が全点8～26 Nという結果ではない。8 N未満はleader最大20 ms、follower最大12 msで、既存の0.3 sim秒の脱落確定条件に達していない。26 N超過なし。元の生波形と厳しい瞬時帯の不合格値も保存した。

独立したCSV出力後再観測は**未確認**。

1. `optimized_gui/post_export_physical_check.attempt1_missing_odom.json`: 停止で台車controllerがinactiveとなりodom配信が止まるのに、追加観測側が必須としたため観測値を組み立てられなかった。CSV出力後のgripper controller activeはサービスで確認できたが、力・接触の追加観測には成功していない。
2. `optimized_gui/post_export_physical_check.attempt2_shutdown_race.json`: 観測実装のodom扱いを修正した再試行は、終了処理と重なって入力を取得できなかった。

標準の全工程試験は停止時の力・接触・q・車輪・実GT停止を合格判定している。追加観測の成功を標準結果から推測せず、失敗記録と未検証範囲を残した。

## 変更ファイルと成果物

- `tools/compact_history.py`（追加）
- `tools/amir_af_trial.py`
- `tools/phase2_xy_evidence.py`
- `tools/amir_phase3_xy_report.py`
- `tools/test_compact_history.py`（追加）
- `tools/test_shared_grasp_evidence.py`（追加）
- `src/humbleble_ws/cooperative_transport_bringup/README_phase3_xy.md`

`changes.diff` は今回作業開始時点からの差分だけを含む。先行作業の変更は保持。元URDF/world/controller設定7ファイルの保護ハッシュは全一致。実トピック・単一writer・自身のF/T/joint/odomのみという入力境界は `optimized_gui/measured_interfaces.json` に記録。

[グラフと結果一覧](index.html) / [全距離の変位・F/T・関節・台車グラフ](optimized_gui/case/trial/phase3_index.html) / [工程別CPU・メモリCSV](optimized_gui/resource_summary.csv) / [新旧の全距離報告比較](full_report_comparison.json)。`optimized_gui/screenshots/` に所有Gazeboウィンドウのみの0～100%・HOLD・停止画面と実測メタデータを保存。

## 実装

1. `tools/compact_history.py`: 完成済みの時系列辞書とイベント辞書を、共有した列構成＋値tupleで保持。全受信サンプル・重複時刻・後から増える異常列・元の精度・順序を保持する。安全判定は従来どおり、その場で作る辞書に対して行う。
2. `tools/amir_af_trial.py`: 上記方式をPhase 3 extendedだけで使用。その他のモードは元の辞書リストを使用。CSV出力も列の並べ替えを構成ごとに一度計算し、各セルでのPython検索を削減。出力時間と列構成数をresultに記録する。
3. `tools/test_compact_history.py`: 列変化、None/NaN/Inf/ゼロ、Unicode・CSV引用、遅延異常、重複時刻、停止後判定の凍結を検証。
4. `tools/amir_phase3_xy_report.py`: CSV保持を共有構成にし、件数確認だけに必要なJTC全件保持をカウンタへ変更。繰り返し構築する描画配列を再利用。
5. `tools/phase2_xy_evidence.py`: extendedの把持点評価だけ、同じ物体姿勢からの回転行列計算を左右で共有。形状・非有限値・不正クォータニオンの検出を維持。通常のPhase 2枝は変更なし。追加9件の試験と全距離再生で照合した。

4・5の停止後解析用変更は、物理試験完了後に適用。制御・安全監視ソース49ファイルは物理試験の前後で同一。変更前後の全距離評価が実行時の86項目・数値と一致し、報告116項目とPNG全3枚も一致することを確認した。

受信済みログの間引き、F/Tや安全監視周期の削減、評価結果の書き換えは行わない。DDS上のすべての送信サンプルが届くという保証とは区別する。

## 検証済みの結果

### 記録方式の再生比較

同じ18,400時系列行・172,141イベントを旧方式と新方式で保持・出力・再評価した結果（`history_benchmark.json`）：

- 計測区間のPython保持メモリ: 591,196,214 → 355,142,631 bytes（約39.9%減）。プロセス全体のRSSではない。
- CSV生成CPU: 4.102 → 3.243秒（約20.9%減、単回測定）。
- 旧方式と新方式のCSV SHA256が一致。
- 物理判定86/86と評価JSONが一致。元の短距離試験のnominal end窓で再生した。

### 変更後の実プロセス比較（搬送開始60～100 sim秒）

`resource_comparison.json` と各試験の `resources.csv`：

| 指標 | 旧方式 | 新方式 |
|---|---:|---:|
| 評価ノード最大RSS | 1041.7 MiB | 695.1 MiB |
| 評価ノード平均CPU（100%=論理CPU 1個） | 92.4% | 91.8% |
| 実時間比RTF | 0.4057 | 0.4105 |

同区間のプロセスRSSは約33%減。全体の速度向上を実証する差ではない。GUIは約148～159%、Gazeboサーバーは約120%、そのほか制御・安全監視・センサ処理にも負荷がある。単回比較であり、反復測定・温度・スケジューラの影響は未分離。

### 報告書生成の変更候補

同一の保存済み短距離試験から、変更前後のHTML/PDF/PNG/評価を生成（`report_benchmark.json`）：

- 評価116/116項目と、来歴以外の評価JSONが一致。
- PNG 3枚すべてバイト一致。点を間引いていない。
- ピークRSS: 880,148 → 600,024 KiB（約31.8%減）。
- CPU: 10.834 → 10.503秒（約3.1%減）。描画負荷が残る。
- 元の試験ディレクトリは更新せず、比較用ディレクトリへ出力。

### テスト

- `tests.log`: 回帰・安全監視・Phase 2/3・CSV・FK等 **288 passed / 619.05秒**。
- `history_tests.log`: 変更適用後の記録・停止判定等 **37 passed**（上記と重複あり）。
- `post_analysis_tests.log`: 解析用変更後 **151 passed / 102.75秒**（既存試験との重複を含み、幾何共有の新規9件を含む）。
- 全距離の搬送86/86、報告書116/116合格。

## その他の調査

- Humbleの `rclpy.spin_once` が通常、ノードを登録してから1コールバックを処理し、解除することを導入済みソースで確認。
- 専用Executorの別ROSドメイン比較では、コールバックCPU約6.3%減、非ready待機CPU約3.6%増。各回4,800受信を確認したが、実運転での効果は未確認。今回は採用せず（`executor_benchmark.json`）。
- GPUはNVIDIA GeForce RTX 5070 Laptop GPU、測定時利用率10%、メモリ277 MiB。GUIをCPUだけで描画しているとは判断しない。
- 校正パルス、把持確認、静止待ち、安全監視、ros2_control更新250 Hzと物理刻みの削減は未採用。今回の根拠だけで省略・変更しない。

## 実行・確認

通常の起動はユーザー指定コマンドのままで新しい記録方式が適用される。今回の自動評価だけ `keep_gui_open:=false`、隔離 `ros_domain_id:=209`、固有 `output_directory` を追加し、GUI表示のまま停止後のログ出力・終了まで測定した。通常の既定GUIレビュー動作は変えない。

```bash
cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ros2 launch cooperative_transport_bringup compliance_round_trip.launch.py \
  phase:=3 arm_only_trial:=dual_arm_xy enable_base_assist:=true \
  phase3_extended_travel:=true \
  arm_xy_world_x_m:=1.0 arm_xy_world_y_m:=0.5 \
  leader_base_world_x_m:=0.8 leader_base_world_y_m:=0.5 \
  arm_xy_speed_m_s:=0.002 \
  dual_arm_virtual_damping_ns_m:=0.5 phase3_y_damping_ns_m:=0.05 \
  follower_control_rate_hz:=50 dual_arm_follow_tolerance_m:=0.01 \
  headless:=false gui_nvidia_offload:=true record_data:=true
```

外部計測は2壁時計秒ごとに `/proc` を読み、ROS指令を発行しない。プロセスCPU・RSS・進捗を保存。表示用プロセスと同様、外部計測は空きEコアへ寄せた。グラフの全工程時間軸は壁時計、制御と搬送の時間軸はsim時計として区別する。

## 残課題

- 独立したCSV出力後F/T再観測を、入力準備と観測開始時期を修正して改めて行う。初回はinactive台車controllerのodomを必須扱いして観測組立に失敗。再試行は終了処理と重なり入力不足。両失敗を保存し、物理的な把持破綻とは判定していない。標準試験の停止時把持保持とは区別する。
- 記録は全件残すため、削減後も保持量は実行時間に比例して増える。上限一定の永続ストア化は別の設計・評価が必要。
- 物理・接触・通信・GUIを含むRTFの大幅改善は未達。追従誤差や安全確認を緩めて速度向上を主張しない。
