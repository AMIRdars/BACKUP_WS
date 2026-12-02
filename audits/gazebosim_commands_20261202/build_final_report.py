"""Summarize original results without modifying archived measurements."""
from pathlib import Path
import difflib
import hashlib
import html
import json

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]


def read(path):
    return json.loads(path.read_text()) if path.exists() else None


def main():
    suite=read(OUT/'summary.json')
    facts=[]
    for item in suite['cases']:
        directory=OUT/item['name'];trial=directory/'case/trial'
        runtime=read(trial/'result.json')
        gui='headless:=true' not in item['executed_argv']
        actual_window=directory/'gui_actual_windows.txt'
        window_ok=not gui or (actual_window.exists() and '("ign-gazebo-gui" "Gazebo GUI")' in actual_window.read_text())
        fact={'name':item['name'],'state':item['state'],'elapsed_s':item['elapsed_s'],
              'documented_command':item['documented_command'],
              'actual_gui_verified':window_ok,'peak_following_error_m':None,
              'report_html':item.get('report_html'),'error':item.get('error')}
        if runtime:
            fact.update({k:runtime.get(k) for k in ('safe_stop_verified','grasp_held_after_stop',
                'gripper_hold_verified','remaining_owned_pids')})
            fact['source_result']=str((trial/'result.json').relative_to(OUT))
            if runtime.get('pull_push_evidence'):
                proof=runtime['pull_push_evidence']
                fact['peak_following_error_m']=proof['following']['peak_error_m']
                fact['pull_push_measured_legs']=proof['legs']
            for filename in ('z_plot_summary.json','xy_evidence.json','phase2_evidence.json','phase3_evidence.json'):
                evidence=read(trial/filename)
                if not evidence:
                    continue
                if filename=='z_plot_summary.json':
                    fact['peak_following_error_m']=evidence.get('following_difference_peak_m')
                    fact['base_assist_observed']=evidence.get('base_assist_observed')
                else:
                    motion=evidence.get('motion',evidence)
                    fact['peak_following_error_m']=motion.get('peak_3D_following_error_m')
                    fact['measured_motion']=motion.get('metrics')
                    fact['position_tracking_tolerance_m']=evidence.get('position_tracking_tolerance_m')
        else:
            cleanup=read(directory/'case/gazebo_cleanup.json')
            fact['source_result']=str((directory/'measured_scene.json').relative_to(OUT))
            fact['remaining_owned_pids']=cleanup.get('remaining_group_pids') if cleanup else None
            fact['scene_checks']=item.get('scene_checks')
        partial=read(trial/'interrupted_xy.json')
        if partial:
            fact['partial_motion']=partial
            fact['peak_following_error_m']=partial['partial_peak_3D_displacement_difference_mm']/1000
            fact['report_html']='interrupted_index.html'
        fact['passed']=(fact['state']=='passed' and window_ok and fact.get('remaining_owned_pids')==[]
            and (not runtime or all(runtime.get(k) is True for k in ('safe_stop_verified','grasp_held_after_stop','gripper_hold_verified'))))
        facts.append(fact)
    protected=read(OUT/'protected_model_hashes.json')
    unchanged={key:(ROOT/key).is_file() and hashlib.sha256((ROOT/key).read_bytes()).hexdigest()==value for key,value in protected.items()}
    cli=read(OUT/'cli_checks.json')
    static=read(OUT/'static_checks.json')
    final={'suite_complete':bool(suite.get('completed_at')),'started_at':suite['started_at'],
           'completed_at':suite.get('completed_at'),'cases':facts,'passed_count':sum(f['passed'] for f in facts),
           'protected_models_unchanged':unchanged,'cli_checks_complete':cli is not None,
           'cli_checks_passed':cli is not None and all(c['returncode']==0 for c in cli),
           'static_checks_passed':all(static.values()),
           'manual_stop':read(OUT/'manual_stop/verification.json'),
           'html_open_checks':read(OUT/'html_open_checks.json'),
           'medium_force_diagnostics':read(OUT/'medium_force_diagnostics.json'),
           'upper_hold_diagnostics':read(OUT/'upper_hold_diagnostics.json'),'notes':[
               'output_directory is the sole addition to each documented launch command.',
               'Independent worlds qualify scene display/placement only; automatic grasp/transport is not implemented.',
               'leader_base_micro uses the existing Gazebo follower base fixture after grasp.',
               'XY reports now use each archived run\'s recorded position tolerance; controller and force guards are unchanged.',
           ]}
    (OUT/'verification_final.json').write_text(json.dumps(final,ensure_ascii=False,indent=2))
    changes=[]
    for name in ('amir_xy_report.py','amir_phase3_xy_report.py'):
        before=(OUT/'report_before'/name).read_text().splitlines(True)
        after=(ROOT/'tools'/name).read_text().splitlines(True)
        changes.extend(difflib.unified_diff(before,after,fromfile='before/tools/'+name,tofile='tools/'+name))
    (OUT/'report_changes.patch').write_text(''.join(changes))
    labels={
        'lower_micro_gui':'下降5 mm→復帰 / GUI',
        'world_avoid':'迂回ワールド・静止配置', 'world_over':'乗り越えワールド・静止配置',
        'world_regrasp':'持ち替えワールド・静止配置', 'world_scene_only':'ワールドのみ表示',
        'z_arm_only_micro':'台車補助なしZ上昇5 mm', 'x_arm_pull_push':'両台車停止：引き213 mm→押し426 mm',
        'xy_phase1':'両台車停止：XY Phase 1','xy_phase2':'リーダー台車移動：XY Phase 2',
        'leader_base_micro':'リーダー台車9 mm / 既存固定fixtureあり',
        'xy_phase3_medium':'台車補助：X250 / Y10 mm',
        'lower_full_fast_gui':'準備短縮・376 mm下降往復 / GUI',
        'upper250_gui':'250 mm上昇往復 / GUI',
        'lower_full_calibration_gui':'通常校正・376 mm下降往復 / GUI',
        'lower_full_headless':'376 mm下降往復 / GUIなし',
        'xy_phase3_extended':'台車補助：X1 m / Y0.5 m',
    }
    rows=[];md=[]
    for fact in facts:
        name=fact['name'];passed='PASS' if fact['passed'] else fact['state'].upper()
        error='—' if fact['peak_following_error_m'] is None else f'{fact["peak_following_error_m"]*1000:.3f}'
        links=f'<a href="{name}/launch.log">起動ログ</a> / <a href="{fact["source_result"]}">実測結果</a>'
        if fact['report_html']:
            links+=f' / <a href="{name}/case/trial/{fact["report_html"]}">グラフHTML</a>'
        if (OUT/name/'posture/index.html').exists():
            links+=f' / <a href="{name}/posture/index.html">姿勢HTML</a>'
        screenshot=next((p for p in ('gui_stopped.png','gui_ready.png','gui_actual.png') if (OUT/name/p).exists()),None)
        if screenshot:links+=f' / <a href="{name}/{screenshot}">GUI画面</a>'
        cells=(html.escape(labels.get(name,name)),passed,f'{fact["elapsed_s"]/60:.2f}',error,links)
        rows.append('<tr>'+''.join('<td>'+v+'</td>' for v in cells)+'</tr>')
        md.append(f'| {labels.get(name,name)} | {passed} | {fact["elapsed_s"]/60:.2f} | {error} |')
    body='''<!doctype html><html lang="ja"><meta charset="utf-8"><title>gazebosim.md 動作確認結果</title>
<style>body{font:16px/1.7 sans-serif;max-width:1450px;margin:25px auto;padding:16px;color:#203146}table{border-collapse:collapse;width:100%}td,th{border:1px solid #ccd;padding:9px}pre{white-space:pre-wrap;background:#eef3f8;padding:15px}a{color:#17669a}</style>
<h1>gazebosim.md：実コマンドによる動作確認</h1>'''
    body+=f'<p>開始：{html.escape(final["started_at"])} / 終了：{html.escape(str(final["completed_at"]))}。{final["passed_count"]}/{len(facts)}試験合格。</p>'
    body+='''<p>各launchは一つずつ実行しました。追加した引数は新規ログ保存先output_directoryのみです。速度・距離・controller・URDF・把持監視・停止閾値は変更していません。GUIは実際のGazeboのウィンドウクラスで確認し、画像を保存しました。</p>
<table><tr><th>試験</th><th>判定</th><th>実時間 [min]</th><th>最大追従差 [mm]</th><th>証拠・グラフ</th></tr>'''+''.join(rows)+'</table>'
    body+='''<p>最大追従差は各試験の保存ログ解析から取得。ワールド静止配置の「—」は搬送未実施であり、誤差ゼロを意味しません。GUIなしの試験ではGUI確認を要求しません。実時間はlaunch終了までで、終了後の追加グラフ生成時間を含みません。</p>
<h2>確認範囲と修正</h2><p>ビルドは15パッケージ成功。シェル構文・launch引数は32項目確認。実測関節・F/T・FK変位・台車指令とodom、終了時の停止・把持保持、所有プロセス清掃を各試験結果で判定しています。</p>
<p>XY報告処理の旧2 mm固定表示・高さ判定を、その試験に記録された位置許容差へ合わせました。今回のXY試験は10 mmです。過去ログの記録値を使うため、過去試験を一律10 mmへ読み替えません。姿勢・力・関節・欠測監視と制御本体は変更していません。</p>
<p>3ワールドは環境表示・物体支持・静止ロボット・センサ/controller接続までの確認です。自動把持・迂回・乗り越え・持ち替え搬送の成功とは扱いません。簡易リーダー台車9 mm試験は、把持後に既存のGazeboベース固定fixtureを使います。</p>'''
    body+='''<h2>中距離Phase 3の未達</h2><p>X250 mm / Y10 mmは搬送を終えましたが、瞬間反力帯の全サンプル判定で不合格です。リーダー各指1サンプル、フォロワー各指3サンプルが8 N未満でした。連続接触・停止後の把持保持・グリッパー保持は確認できています。元の不合格判定と低反力サンプルを残し、基準を変更して合格へ読み替えていません。</p>
<p>この通常プロファイルでは指先F/Tの元時刻とnative monitorの全イベント列を保存していないため、低反力の正確な源時刻上の継続時間や0.3 s確認判定の独立再生は未確認です。瞬間反力変動の発生原因と再現性は残課題です。</p>
<p><a href="medium_force_diagnostics.json">反力の診断JSON</a> / <a href="medium_force_context.csv">低反力前後の実測CSV</a></p><img style="max-width:100%" src="medium_force_dips.png" alt="Measured instantaneous force dips in the medium Phase 3 run">'''
    body+='''<h2>250 mm上昇往復の未達</h2><p>250 mm上昇と実際の台車補助は確認しましたが、上端HOLDの整定待ちでタイムアウトし、下降へ進みませんでした。最大3次元追従差9.10 mmで、10 mm超過による停止ではありません。台車移動約19.92 mmに対し上限は20 mm、上向き可動余裕は約16 mmで補助終了の20 mmに届かず待機が解消していません。停止後の把持保持は確認できています。</p>
<p>終了直前の局所Fz差は約1.35 mNで既存の3 mNデッドバンド内でした。Kz=0の到達高さ保持と、補助終了待ち・移動量上限の組み合わせを再設計・検証する必要があります。この確認では移動上限・ヒステリシス・停止条件を緩和していません。</p>
<p><a href="upper_hold_diagnostics.json">上端待機の診断JSON</a> / <a href="upper250_gui/case/trial/z_index.html">失敗を含む時系列グラフ</a> / <a href="upper250_gui/gui_top_base_assist.png">上端のGUI画面</a></p>'''
    body+='''<h2>長距離XYの中断</h2><p>物体X996.6 mm／Y496.5 mmまで進みましたが、GUI_CLIENT_EXITを検知して安全停止しました。GUIログにはEGL警告がありましたが、終了原因を確定する証拠はありません。通常完走は未確認です。停止後の把持保持と所有プロセスの終了は確認しています。</p><p>完走時のxy_motion_evidence.jsonが生成されていないため、標準Phase 3報告CLIも不足ファイルを検出して終了しました。元CSVから別途作成した部分グラフを表から開けます。部分グラフの基準は最初の有効な搬送行です。この拡張モードの把持監視は既存の8 N未満0.3秒継続確認と即時26 N監視であり、中距離の瞬間値全サンプル判定とは異なります。</p>'''
    body+='<p>保護対象モデル・controller等のハッシュ一致：'+str(all(unchanged.values()))+'。読取専用ROS CLI確認：'+str(final['cli_checks_passed'])+'。</p>'
    body+='<p>専用微動試験での共通停止確認：'+html.escape(str(final['manual_stop']))+'。<a href="manual_stop/service_response.json">サービス応答</a> / <a href="manual_stop/case/trial/result.json">停止・把持保持の結果</a>。</p>'
    body+='''<p><a href="verification_final.json">集計JSON</a> / <a href="html_open_checks.json">HTML表示確認</a> / <a href="cli_checks.json">ROS CLI実行結果</a> / <a href="model_audit.json">モデル監査</a> / <a href="build.log">ビルドログ</a> / <a href="report_changes.patch">レポート修正差分</a> / <a href="gazebosim_tested.md">試験対象Markdown</a> / <a href="REPORT.md">報告書</a></p></html>'''
    (OUT/'index.html').write_text(body)
    report='# gazebosim.md 実行確認\n\n'+f'開始：{final["started_at"]}\n\n終了：{final["completed_at"]}\n\n'
    report+='| 試験 | 判定 | 実時間 [min] | 最大追従差 [mm] |\n|---|---|---:|---:|\n'+'\n'.join(md)+'\n\n'
    report+='実行コマンドは各試験のcommand.json、実測判定はcase/trial/result.json、CSVはcase/trial/timeseries.csv。追加引数は新規output_directoryのみ。静止ワールドはscene_status.jsonとscene_timeseries.csvで判定。\n\n'
    report+='変更はtools/amir_xy_report.pyとtools/amir_phase3_xy_report.pyの報告用許容差。各保存結果の値を使用するよう修正。制御本体・URDF・安全監視は変更なし。差分はreport_changes.patch。\n\n'
    report+='中距離Phase 3は瞬間反力帯未達、250 mm上昇往復は上端HOLDタイムアウトで未達。長距離XYはGUI終了検知で中断し通常完走は未確認。3件とも停止後の把持保持は確認。詳細・残課題・時系列グラフは[index.html](index.html)。\n\n'
    report+='3ワールドでの自動把持・搬送は未実装。簡易9 mm台車試験は既存Gazebo固定fixtureを使用。各設定1回の今回結果であり、再現率・耐久試験ではない。\n'
    (OUT/'REPORT.md').write_text(report)
    print(json.dumps({'completed':final['suite_complete'],'passed':final['passed_count'],'total':len(facts),'CLI':final['cli_checks_passed'],'models_unchanged':all(unchanged.values())}))


if __name__=='__main__':main()
