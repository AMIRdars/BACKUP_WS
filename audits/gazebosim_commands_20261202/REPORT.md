# gazebosim.md 実行確認

開始：2026-12-02 22:39:27 +0900

終了：2026-12-03 01:23:21 +0900

| 試験 | 判定 | 実時間 [min] | 最大追従差 [mm] |
|---|---|---:|---:|
| 下降5 mm→復帰 / GUI | PASS | 3.31 | 3.810 |
| 迂回ワールド・静止配置 | PASS | 0.46 | — |
| 乗り越えワールド・静止配置 | PASS | 0.52 | — |
| 持ち替えワールド・静止配置 | PASS | 0.47 | — |
| ワールドのみ表示 | PASS | 0.21 | — |
| 台車補助なしZ上昇5 mm | PASS | 3.96 | 0.835 |
| 両台車停止：引き213 mm→押し426 mm | PASS | 4.81 | 2.587 |
| 両台車停止：XY Phase 1 | PASS | 3.31 | 0.618 |
| リーダー台車移動：XY Phase 2 | PASS | 5.66 | 0.140 |
| リーダー台車9 mm / 既存固定fixtureあり | PASS | 3.11 | — |
| 台車補助：X250 / Y10 mm | FAILED | 12.07 | 0.947 |
| 準備短縮・376 mm下降往復 / GUI | PASS | 24.88 | 4.224 |
| 250 mm上昇往復 / GUI | FAILED | 12.67 | 9.101 |
| 通常校正・376 mm下降往復 / GUI | PASS | 27.24 | 9.628 |
| 376 mm下降往復 / GUIなし | PASS | 22.43 | 9.615 |
| 台車補助：X1 m / Y0.5 m | FAILED | 37.40 | 4.504 |

実行コマンドは各試験のcommand.json、実測判定はcase/trial/result.json、CSVはcase/trial/timeseries.csv。追加引数は新規output_directoryのみ。静止ワールドはscene_status.jsonとscene_timeseries.csvで判定。

変更はtools/amir_xy_report.pyとtools/amir_phase3_xy_report.pyの報告用許容差。各保存結果の値を使用するよう修正。制御本体・URDF・安全監視は変更なし。差分はreport_changes.patch。

中距離Phase 3は瞬間反力帯未達、250 mm上昇往復は上端HOLDタイムアウトで未達。長距離XYはGUI終了検知で中断し通常完走は未確認。3件とも停止後の把持保持は確認。詳細・残課題・時系列グラフは[index.html](index.html)。

3ワールドでの自動把持・搬送は未実装。簡易9 mm台車試験は既存Gazebo固定fixtureを使用。各設定1回の今回結果であり、再現率・耐久試験ではない。
