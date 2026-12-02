from pathlib import Path
import json,shutil
D=Path(__file__).resolve().parent;R=D.parents[1];W=Path(json.loads((D/'worktree.json').read_text())['path']);info=W/'基本動作'
(W/'README.md').write_text('''# 基本動作

AMIR740 2台によるROS 2 Humble + Gazebo Fortress協調搬送の、2026-12-03時点のバックアップです。

- アームのみのX引き・押し、XY追従
- アーム先行・台車補助によるXY搬送
- Z下降・復帰、上昇・下降と台車補助
- 迂回・乗り越え・持ち替えの3種の検証ワールド（環境表示まで）

[実行コマンド集](gazebosim.md) / [復元・収録内容](基本動作/README.md) / [直近の再検証報告](audits/gazebosim_revalidation_20261203/REPORT.md)

**既知の未達も含む現状保存です。** 直近の再試行では中距離XYの瞬間反力、上下の下降反転、長距離到達後の整定待ちが未達でした。全機能の合格版という意味ではありません。停止後の把持保持は確認しています。制御・URDF・安全条件をバックアップのために変更していません。

既存の「固定追従」とmainは維持し、専用ブランチ「基本動作」に保存しています。HTMLはclone後にブラウザーで開いてください。
''')
(info/'README.md').write_text('''# 基本動作：復元と保存範囲

2026-12-03の現在実装を保存した専用ブランチです。既存の固定追従ブランチ・mainを上書きしません。

## 復元

生成済みモデル・校正証明・旧ランタイムには元ワークスペースの絶対パスが含まれます。元と同じ `/home/dars5070/ros2_humble_ws` 配置が前提です。別パス・別環境への可搬性は未検証で、資格証明のハッシュを推測で書き換えないでください。

既存のワークスペースがあるPCでは、その場所へ上書きcloneしないでください。新規の復元先で取得します。

```bash
git clone --branch '基本動作' --single-branch https://github.com/AMIRdars/BACKUP_WS.git /home/dars5070/ros2_humble_ws
cd /home/dars5070/ros2_humble_ws
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
colcon build --symlink-install --packages-up-to joint_trajectory_controller cooperative_transport_bringup amir_transport_world
source install/setup.bash
```

ROS 2 Humble・Gazebo Fortress 6を使用します。現在の同版JTC 2.53.1修正を `src/vendor/joint_trajectory_controller` に収録しています。導入済みパッケージは[debian_packages.tsv](debian_packages.tsv)に保存しました。

## 実行

[コマンド集](../gazebosim.md)で目的のモードを選んでください。例えば既定の下降・復帰は次のとおりです。

```bash
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true
```

台車補助を許可する試験と両台車固定試験は別です。検証ワールド3種は環境表示・センサ/controller接続の確認までで、自動把持・迂回搬送等の実装ではありません。

## 検証結果

[初回16設定の報告](../audits/gazebosim_commands_20261202/REPORT.md)は13件合格・3件未達。[未達3件の同条件再試行](../audits/gazebosim_revalidation_20261203/REPORT.md)も3件とも未達です。

| 再試行 | 結果 |
|---|---|
| 中距離XY | X250 mm/Y10 mm到達。瞬間反力帯の未達を再現。最大追従差0.756 mm |
| 250 mm上昇往復 | 上昇後に下降へ進んだが10 mm監視で停止。最大差10.017 mm |
| 長距離XY | 物体X1001.75 mm/Y498.59 mm到達。GUI終了は再現せず、到達後HOLD整定待ちでタイムアウト。CSV診断の最大差3.159 mm |

全3件で安全停止・停止後の把持保持・所有プロセス清掃を確認。制御と安全判定は変更していません。各設定1回の再試行であり、再現率の保証ではありません。

```bash
xdg-open "$PWD/audits/gazebosim_revalidation_20261203/index.html"
xdg-open "$PWD/audits/gazebosim_commands_20261202/index.html"
```

## 収録と生ログ

現在のsrc/tools/docs、ルートの資料、必要なnativeモデル・校正と準備キャッシュの参照結果、旧sealedランタイム、選択した検証報告・HTML・グラフを収録しています。現在のソースは[source_manifest.json](source_manifest.json)、取得元は[snapshot.json](snapshot.json)で確認できます。

通常のcolcon build/install/log、ネストしたGit管理情報、キャッシュ、全実験履歴の巨大な生ログは収録していません。旧WHOLE_BODYのsealedランタイムは保存していますが、その再ビルド・再走行はこのバックアップ検証の対象外です。

直近3件の `timeseries.csv`・`events.jsonl`・`finger_source.csv` は可逆gzipで保存し、大きいgzipは48 MiBごとに分割しています。すべての分割ファイルを取得してください。

```bash
# 圧縮ファイルと展開後データのSHA-256を検証（原文の展開保存はしない）
python3 基本動作/restore_logs.py --verify-only

# 生ログを元の相対パスへ展開。既存の異なるファイルは上書きしません。
python3 基本動作/restore_logs.py
```

HTMLの生CSVリンクや解析CLIを使用する場合は展開してください。過去の代表試験は小さな結果・グラフを選択収録しているため、全過去試験の生CSVは含みません。除外対象は[excluded_large_logs.json](excluded_large_logs.json)に記録しています。
''')
for name in ('prepare_backup.py','finish_backup.py'):
 shutil.copy2(D/name,info/name)
