"""Measured preparation timing comparison; no command/goal interfaces."""
import hashlib
import html
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]


def intervals(data):
    p=data['phases'];start=p[0]
    entry={v['phase']:v for v in p}
    return {label:{'sim_s':entry[phase]['sim_s']-start['sim_s'],
                   'wall_s':entry[phase]['wall_s']-start['wall_s']}
            for label,phase in [('grasp_complete','explicit_monitor_handoff'),('motion_start','leader_translation')]}


def main():
    baseline=json.loads((OUT/'baseline_phases.json').read_text())
    fast=json.loads((OUT/'fast_phases.json').read_text())
    times={'full':intervals(baseline),'fast':intervals(fast)}
    times['grasp_sim_reduction_fraction']=1-times['fast']['grasp_complete']['sim_s']/times['full']['grasp_complete']['sim_s']
    times['grasp_wall_reduction_fraction']=1-times['fast']['grasp_complete']['wall_s']/times['full']['grasp_complete']['wall_s']
    (OUT/'timing_comparison.json').write_text(json.dumps(times,indent=2))
    case=OUT/'fast_gui_micro/trial';r=json.loads((case/'result.json').read_text())
    analysis=json.loads((case/'z_plot_summary.json').read_text())
    assert r['passed'] and analysis['overall_passed']
    cache=ROOT/'src/humbleble_ws/cooperative_transport_bringup/config/native_preparation_cache'
    used=json.loads((case/'preparation_calibration_reuse.json').read_text())
    assert hashlib.sha256((cache/'manifest.json').read_bytes()).hexdigest()==used['cache_manifest_sha256']
    # Archive the manifest after the run, verifying the hash captured live.
    (OUT/'used_cache_manifest.json').write_bytes((cache/'manifest.json').read_bytes())
    fig,axes=plt.subplots(1,2,figsize=(10,4),constrained_layout=True)
    for ax,key,label in zip(axes,('sim_s','wall_s'),('Simulation time [s]','Measured wall time [s]')):
        values=[times[k]['grasp_complete'][key] for k in ('full','fast')]
        bars=ax.bar(('Original full calibration','Verified calibration reuse'),values,color=('#8b9db5','#2477b3'))
        ax.bar_label(bars,fmt='%.1f s');ax.set_ylim(0,max(values)*1.2);ax.set_ylabel(label)
        ax.set_title('Startup to measured bilateral grasp')
    fig.savefig(OUT/'preparation_timing.svg');fig.savefig(OUT/'preparation_timing.png',dpi=140);plt.close(fig)
    changes={}
    for before in (OUT/'before').rglob('*.py'):
        rel=before.relative_to(OUT/'before');current=ROOT/rel
        if before.read_bytes()!=current.read_bytes():changes[str(rel)]={'before_sha256':hashlib.sha256(before.read_bytes()).hexdigest(),
            'after_sha256':hashlib.sha256(current.read_bytes()).hexdigest()}
    additions=['tools/native_preparation_cache.py','tools/test_native_preparation_cache.py']
    additions += [str(f.relative_to(ROOT)) for f in cache.glob('*.json')]
    (OUT/'changes.json').write_text(json.dumps({'modified':changes,'added':additions},indent=2))
    checks={k:r.get(k) for k in ('passed','error','safe_stop_verified','grasp_held_after_stop','gripper_hold_verified','remaining_owned_pids')}
    checks['log_analysis_passed']=analysis['analysis_passed']
    (OUT/'summary.json').write_text(json.dumps({'timing':times,'checks':checks,'cache_reused':used['reused'],
        'following_difference_peak_m':analysis['following_difference_peak_m']},indent=2))
    command='''cd ~/ros2_humble_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ros2 launch cooperative_transport_bringup compliance_z_lower_return.launch.py \\
  headless:=false gui_nvidia_offload:=true keep_gui_open:=true'''
    text=f'''<!doctype html><html lang="ja"><meta charset="utf-8"><title>上下試験の把持準備時間短縮</title>
<style>body{{font:16px/1.7 sans-serif;max-width:1100px;margin:30px auto;padding:16px;color:#203146}}pre{{padding:18px;background:#edf3f8;white-space:pre-wrap}}img{{max-width:100%}}table{{border-collapse:collapse;width:100%}}td,th{{padding:9px;border:1px solid #ccd}}a{{color:#17669a}}</style>
<h1>現在の配置を維持したまま把持準備を短縮</h1>
<p>従来の上下試験コマンドの既定準備を<code>fast</code>へ変更しました。検証済みの未把持校正を、同じモデル・controller・worldであることを確認して再利用。接近・把持・引き継ぎ・支持台除去・静止平衡・F/Tゼロ点は毎回行います。</p>
<table><tr><th>区間</th><th>従来（sim）</th><th>改善後（sim）</th><th>従来（実時間）</th><th>改善後（実時間）</th></tr>
<tr><td>起動から両機把持成立</td><td>{times['full']['grasp_complete']['sim_s']:.2f} s</td><td>{times['fast']['grasp_complete']['sim_s']:.2f} s</td><td>{times['full']['grasp_complete']['wall_s']:.2f} s</td><td>{times['fast']['grasp_complete']['wall_s']:.2f} s</td></tr>
<tr><td>起動から上下動作開始</td><td>{times['full']['motion_start']['sim_s']:.2f} s</td><td>{times['fast']['motion_start']['sim_s']:.2f} s</td><td>{times['full']['motion_start']['wall_s']:.2f} s</td><td>{times['fast']['motion_start']['wall_s']:.2f} s</td></tr></table>
<p>把持成立までのsim時間を約{100*times['grasp_sim_reduction_fraction']:.1f}%短縮。両試験ともGUI・同じ初期配置/物体/制御設定で、把持成立は両機の実測接触・各指17〜23 Nを満たすHOLDINGへの遷移時刻です。比較する上下距離は旧376 mm、今回5 mmで異なりますが、ここで比較しているのは搬送開始前の工程です。実時間はその実行時のPC負荷を含む実測値です。</p>
<img src="preparation_timing.svg" alt="Measured preparation time comparison">
<p><a href="baseline_phases.json">従来の段階時刻</a> / <a href="fast_phases.json">改善後の段階時刻</a> / <a href="timing_comparison.json">比較JSON</a></p>
<h2>遅かった原因と変更</h2><p>毎回、サーボ応答の±2 mrad測定、フォロワ台車の±X/±Y距離校正、リーダーアームの10 mm往復、両アームの±3 mm Z往復を行っていました。物理接近開始は従来sim 104.37 s、改善後18.75 sです。把持の力制御や接近速度を上げる代わりに、繰り返していた約86秒の未把持校正動作を再利用へ置き換えました。</p>
<h2>再利用できる条件</h2><ul><li>過去の試験が把持保持を含めて合格していること、元結果と保存校正ファイルのSHA256が一致。</li><li>両機URDF、arm/base controller YAML、world、staging、校正コードのSHA256が一致。</li><li>ロード済みJTCとGazebo hardware libraryが一致。ライブgain=0.1、update_rate=250 Hz、open_loop_control=trueを各機の実サービスで確認。</li><li>新しいjoint_states・F/T・odomで0.5 sim秒の静止を確認。初期関節値は従来サーボ測定の起動範囲内。接近前の既存ホーム確認は0.1 mrad以内を維持。</li><li>arm/base入力に既存の競合writerがないこと。新しい校正再利用処理は指令publisherを作りません。</li></ul>
<p>モデルや校正条件が一致しなければ、従来のフル再計測へ戻ります。ライブ状態が不健全な場合は続行しません。把持状態・接触・Fz基準・p_home・tareはキャッシュしません。グリッパーの閉じ幅/刻み、力・接触・欠測の停止条件、支持台除去の順序、単一writer引き継ぎは変更していません。</p>
<p><a href="fast_gui_micro/trial/preparation_calibration_reuse.json">ライブ再利用確認</a> / <a href="used_cache_manifest.json">実行時SHA256と一致した校正manifest</a> / <a href="fast_gui_micro/trial/handoff.json">把持引き継ぎ</a></p>
<h2>実行方法</h2><pre>{html.escape(command)}</pre><p>上記と同じコマンドで高速準備が使われます。毎回校正する場合は<code>preparation_profile:=full</code>を追加してください。短い動作確認には<code>z_distance_m:=0.005</code>を追加できます。</p>
<h2>検証結果</h2><pre>{html.escape(json.dumps(checks,ensure_ascii=False,indent=2))}</pre>
<p>関連312件の単体試験合格。モデル/証明破損・JTC変更時の再利用拒否、欠測/未来時刻/異常関節/台車移動時の待機拒否、キャッシュ不在時のフル経路への復帰、既存の把持引き継ぎ・力監視・Z往復を確認しました。<a href="tests_final.log">試験ログ</a>。</p>
<p>GUI試験では、実際の接近→摩擦把持→引き継ぎ→新規tare→5 mm下降/復帰→両機停止・把持保持を確認し、保存ログ解析も合格。高速準備を用いた376 mm全区間は今回再実行していません。従来の376 mm試験は校正再利用の参照として保存しています。上下制御の速度・ゲイン・追従許容値は変更していません。</p>
<p>初回の開発試験は起動直後の荷重による約9 mradの関節ずれを、把持前の厳密ホーム条件と混同して待機タイムアウトとなりました。起動確認を既存の初期許容範囲へ合わせ、接近前の厳密ホーム確認を維持して再試験しました。<a href="fast_micro/trial/result.json">初回不合格結果</a>。</p>
<p><a href="fast_gui_micro/trial/z_index.html">上下グラフと独立ログ解析</a> / <a href="fast_gui_micro_launch.log">GUI実行ログ</a> / <a href="changes.json">変更ファイル・SHA256</a></p>
<img src="fast_gui_micro/grasp_gui.png" alt="Gazebo grasp hold after the short round trip">
<h2>変更ファイル</h2><ul>{''.join('<li>'+html.escape(v)+'</li>' for v in [*changes,*additions])}</ul>
</html>'''
    (OUT/'index.html').write_text(text)
    print(OUT/'index.html')


if __name__=='__main__':main()
