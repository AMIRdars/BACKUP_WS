"""Compare repeated trials against the archived failures without changing acceptance."""
from pathlib import Path
import hashlib,html,json
D=Path(__file__).resolve().parent;R=D.parents[1];OLD=R/'audits/gazebosim_commands_20261202'
def read(p):return json.loads(p.read_text()) if p.exists() else None
s=read(D/'summary.json');records=[]
for case in s['cases']:
 n=case['name'];T=D/n/'case/trial';prev=read(OLD/n/'verification.json');r=read(T/'result.json');fact={'name':n,'state':case['state'],'elapsed_s':case.get('elapsed_s'),'previous_state':prev['state'],'previous_error':prev.get('error'),'current_error':case.get('error'),'peak_following_error_m':None,'report_html':case.get('report_html'),'finger_source':read(D/n/'finger_source_analysis.json')}
 if r:
  fact.update({k:r.get(k) for k in ('passed','safe_stop_verified','grasp_held_after_stop','gripper_hold_verified','remaining_owned_pids')})
  for filename,key in [('z_plot_summary.json','following_difference_peak_m'),('phase3_evidence.json',None)]:
   e=read(T/filename)
   if e:fact['peak_following_error_m']=e.get(key) if key else e.get('motion',e).get('peak_3D_following_error_m')
  sources=read(T/'source_hashes.json');old_sources=read(OLD/n/'case/trial/source_hashes.json')
  if sources and old_sources:fact['source_hash_differences_vs_previous']={k:{'previous':old_sources[k],'current':v} for k,v in sources.items() if k in old_sources and old_sources[k]!=v}
  partial=read(T/'interrupted_xy.json')
  if partial:
   fact['peak_following_error_m']=partial['partial_peak_3D_displacement_difference_mm']/1000
   fact['measurement_scope']=partial['scope']
   fact['report_html']='interrupted_index.html'
   fact['hold_diagnostics']=read(D/n/'hold_diagnostics.json')
  progress=read(T/'motion_progress.json')
  if progress:fact['final_actual_displacements_m']=progress.get('measured_displacement_m')
 records.append(fact)
protected=read(D/'protected_model_hashes.json');unchanged={k:(R/k).exists() and hashlib.sha256((R/k).read_bytes()).hexdigest()==v for k,v in protected.items()}
final={'complete':bool(s.get('completed_at')),'started_at':s['started_at'],'completed_at':s.get('completed_at'),'command_equivalence':read(D/'command_equivalence.json'),'protected_model_hashes_unchanged':unchanged,'cases':records,'note':'Independent read-only F/T recorder and GUI lifecycle watcher added for diagnostics. Launch distance/speed/gains/guards unchanged. No force acceptance substitution.'}
(D/'comparison.json').write_text(json.dumps(final,ensure_ascii=False,indent=2))
body='<!doctype html><html lang="ja"><meta charset="utf-8"><title>未達3件の再検証</title><style>body{font:16px/1.7 sans-serif;max-width:1400px;margin:25px auto;padding:18px}td,th{border:1px solid #bcd;padding:10px}table{border-collapse:collapse}img{max-width:100%}pre{white-space:pre-wrap}</style><h1>未達3件の同条件再検証</h1>'
body+='<p>'+html.escape(str(s['started_at']))+'開始。'+('全試験終了。' if final['complete'] else '実行中。ページを再読み込みしてください。')+'</p><p>前回と同じlaunch引数（新規output_directoryのみ追加）で順番に再走行。制御本体・URDF・controller・安全条件は変更していません。追加の指先F/T記録は読取専用で、判定には既存基準を使います。</p><table><tr><th>試験</th><th>前回</th><th>今回</th><th>実時間 [min]</th><th>最大3D追従差 [mm]</th><th>停止理由・証拠</th></tr>'
for f in records:
 n=f['name'];links=f'<a href="{n}/launch.log">起動ログ</a> / <a href="{n}/case/trial/result.json">停止・把持結果</a>'
 if f['report_html']:links+=f' / <a href="{n}/case/trial/{f["report_html"]}">時系列グラフ</a>'
 if (D/n/'finger_source_analysis.json').exists():links+=f' / <a href="{n}/finger_source_analysis.json">指先力の源時刻解析</a>'
 err='—' if f['peak_following_error_m'] is None else f'{f["peak_following_error_m"]*1000:.3f}'
 body+='<tr>'+''.join('<td>'+x+'</td>' for x in (n,html.escape(str(f['previous_state'])),html.escape(str(f['state'])),f'{f["elapsed_s"]/60:.2f}',err,html.escape(str(f['current_error'])[:180])+'<br>'+links))+'</tr>'
body+='</table><p>欠損値「—」は計測ゼロや合格を意味しません。各設定1回の再試行であり、再現率の評価ではありません。</p>'
for f in records:
 n=f['name']
 if f['finger_source']:
  body+=f'<h2>{n}：指先の実測F/T</h2><img src="{n}/finger_source.png"><p>源時刻の記録を受信時の搬送区間で選別しています。低反力の観測時間と、両隣の正常サンプルまでの区間をJSONへ保存しました。源時刻ギャップや境界に接する区間には不確かさがあります。既存native把持監視の判定を置き換えません。</p>'
body+='''<h2>中距離XY：瞬間反力の未達を再現</h2><p>X250 mm／Y10 mm搬送は到達。最大3次元追従差は今回0.756 mm、前回0.947 mmでした。4指ともセンサ時刻261.760 sの各1サンプルで8 N未満となりました。低反力サンプルを挟む正常サンプル間隔は約20 msでしたが、サンプリング間の波形は未確認です。全サンプル反力判定の不合格を維持しています。停止後の把持保持は確認しました。</p>
<h2>250 mm上昇往復：今回の停止は下降中</h2><p>今回は上端の待機を抜けて下降へ進み、前回の上端タイムアウトは再現しませんでした。ただし下降中に10 mm変位差監視が作動しました。最初の停止イベントは10.005 mm、その後を含む最大値は10.017 mmです。台車実移動は約19.26 mm。停止後の把持保持は確認しました。</p><p>下降停止直前の局所Fz差は負でしたが、Z目標の方向は上昇の+1のままでした。反転確認時間は5M/D=5×2/5=2秒、実測の反転待ち継続は最長1.228秒で、確認に届いていません。局所アーム位置追従誤差は約4.5 µmでした。方向反転と目標生成の遅れが変位差拡大に関係している可能性があります。今回は制御を変更していません。</p><p><a href="upper250_gui/descent_diagnostics.json">下降停止の診断値</a></p><img src="upper250_gui/descent_reversal.png" alt="Measured downward reversal and following guard">'''
body+='''<h2>長距離XY：距離到達、HOLD整定待ちで未達</h2><p>今回はGUI終了を再現せず、物体X1001.75 mm／Y498.59 mmまで搬送できました。ただし到達後のHOLD整定待ちで120秒の実時間タイムアウトとなりました。停止後の把持保持を確認しています。</p><p>既存条件は、アーム優先状態・アーム偏差40 mm未満・X/yaw指令ゼロ・Y指令絶対値と実odomのXY速度がともに0.1 mm/s未満の状態を、シミュレーション時間で連続0.2秒保つことです。CSV再構成では、Y速度と実odom速度が閾値付近で変動し、連続成立時間は最大0.14秒でした。距離の10 mm許容差による停止ではありません。</p><p>完走時のxy_motion_evidence.jsonは未生成のため、標準のPhase 3報告CLIも不足ファイルを検出して終了しました。別途、保存CSVの最初の有効な搬送行を基準として再計算した最大3次元変位差は3.159 mmです。距離到達後を含む診断値であり、正式な完走合格を意味しません。</p><p>拡張モードの既存把持基準は8 N未満の0.3秒継続確認と即時26 N監視です。中距離の瞬間全サンプル反力判定とは異なり、今回の再検証で変更していません。</p><p><a href="xy_phase3_extended/hold_diagnostics.json">整定条件の診断JSON</a> / <a href="xy_phase3_extended/case/trial/interrupted_index.html">到達までの変位グラフ</a></p><img src="xy_phase3_extended/hold_settling.png" alt="HOLD settling velocity and continuous good time">'''
body+='<p>モデル・controller等の保護対象ハッシュ一致：'+str(all(unchanged.values()))+'。</p><p><a href="comparison.json">比較JSON</a> / <a href="REPORT.md">比較報告書</a> / <a href="command_equivalence.json">コマンド一致確認</a> / <a href="gui_lifecycle.jsonl">GUIプロセス記録</a> / <a href="../gazebosim_commands_20261202/index.html">前回の全16件</a></p></html>'
(D/'index.html').write_text(body)
print(json.dumps({'complete':final['complete'],'states':{f['name']:f['state'] for f in records},'models_unchanged':all(unchanged.values())}))
