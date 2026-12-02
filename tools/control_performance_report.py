"""Compare measured control work and physical outcomes after safe stop."""
import argparse,csv,html,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def summarize(case):
    case=Path(case).resolve()
    result=json.loads((case/'result.json').read_text())
    if not (result.get('safe_stop_verified') and result.get('grasp_held_after_stop')):
        raise ValueError('verified stop and retained grip required before analysis')
    steps=[];ticks=[];seen=set()
    for line in (case/'control_samples.jsonl').open():
        item=json.loads(line);v=item['value'];stamp=v.get('source_stamp_s')
        if (v.get('enabled') and v.get('state')=='TRANSPORT'
                and item['phase'] in ('leader_translation','HOLD')):
            ticks.append((v['sim_time'],v['control_tick_wall_s']))
        if (v.get('enabled') and v.get('state')=='TRANSPORT' and stamp is not None
                and stamp not in seen and item['phase'] in ('leader_translation','HOLD')):
            seen.add(stamp);steps.append((stamp,item['receipt_wall_time_s'],v))
    if len(steps)<10:raise ValueError('insufficient received unique nominal control steps')
    t=np.array([s[0] for s in steps]);wall=np.array([s[1] for s in steps]);v=[s[2] for s in steps]
    dt=np.diff(t);span=t[-1]-t[0];rtf=span/(wall[-1]-wall[0])
    # Matched central motion window avoids startup and post-stop analysis.
    central=np.flatnonzero((t-t[0]>=60.) & (t-t[0]<=min(100.,span-4.)))
    steady_rtf=((t[central[-1]]-t[central[0]])/(wall[central[-1]]-wall[central[0]])) if len(central)>1 else None
    tick_window=[(s,w) for s,w in ticks if 60.<=s-t[0]<=min(100.,span-4.)]
    tick_work=sum(w for _,w in tick_window)/(tick_window[-1][0]-tick_window[0][0])*1000 if len(tick_window)>1 else None
    metrics={}
    for key in ('control_compute_wall_s','control_compute_cpu_s','control_tick_wall_s'):
        a=np.array([r[key] for r in v])
        metrics[key]={'median_ms':float(np.median(a)*1000),'p95_ms':float(np.percentile(a,95)*1000),'max_ms':float(max(a)*1000)}
    total_cpu=v[-1]['control_compute_total_cpu_s']-v[0]['control_compute_total_cpu_s']
    total_wall=v[-1]['control_compute_total_wall_s']-v[0]['control_compute_total_wall_s']
    motion=json.loads((case/'xy_motion_evidence.json').read_text())
    report={'case':str(case),'requested_world_xy_m':result['requested_world_xy_m'],
        'control_rate_hz':result['follower_control_rate_hz'],'cache':result['kinematics_cache_enabled'],
        'received_steps':len(steps),'measured_update_rate_hz':(len(steps)-1)/span,
        'source_dt_min_max_s':[float(min(dt)),float(max(dt))],
        'motion_source_span_s':span,'motion_receipt_wall_span_s':float(wall[-1]-wall[0]),
        'observed_RTF':rtf,'work':metrics,
        'steady_RTF':steady_rtf,'steady_window_motion_s':[60.,min(100.,span-4.)],
        'received_callback_count_in_steady_window':len(tick_window),
        'received_tick_wall_ms_per_sim_s':tick_work,
        'control_compute_cpu_ms_per_sim_s':total_cpu/span*1000,
        'control_compute_wall_ms_per_sim_s':total_wall/span*1000,
        'runtime_passed':result['passed'],'failed_checks':[k for k,b in motion['checks'].items() if not b],
        'safe_stop_verified':result['safe_stop_verified'],'grasp_held_after_stop':result['grasp_held_after_stop'],
        'peak_3D_following_error_mm':motion['peak_3D_following_error_m']*1000,
        'grasp_residual_peak_mm':{robot:motion['metrics'][robot]['grasp_translation_residual_peak_m']*1000 for robot in ('leader','follower')},
        'physical_metrics':motion['metrics'],
        'scope':'received unique TRANSPORT updates and every received nominal callback; wall-time includes ROS/executor scheduling; heavy compute excludes safety; tick work includes safety but excludes debug serialization/publication and simulation physics'}
    trace=case/'control_performance.csv'
    with trace.open('w') as f:
        writer=csv.writer(f);writer.writerow(['source_time_s','motion_time_s','receipt_wall_time_s','control_dt_s','heavy_wall_ms','heavy_cpu_ms','tick_wall_ms'])
        for i,(stamp,w,r) in enumerate(steps):writer.writerow([stamp,stamp-t[0],w,r['dt_control_s'],r['control_compute_wall_s']*1000,r['control_compute_cpu_s']*1000,r['control_tick_wall_s']*1000])
    (case/'control_performance.json').write_text(json.dumps(report,indent=2))
    return report,t-t[0],v


def generate(cases,output):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=True)
    data=[summarize(c) for c in cases];reports=[r[0] for r in data]
    fig,ax=plt.subplots(2,2,figsize=(13,9),constrained_layout=True)
    labels=[f"{r['control_rate_hz']:g} Hz, cache {r['cache']}" for r in reports]
    for label,(r,t,v) in zip(labels,data):
        stride=max(1,len(t)//1500)
        ax[0,0].plot(t[::stride],[x['control_compute_cpu_s']*1000 for x in v[::stride]],label=label,alpha=.7)
        ax[0,1].plot(t[::stride],[x['dt_control_s']*1000 for x in v[::stride]],label=label,alpha=.7)
    ax[0,0].set(xlabel='Simulation time since first motion update [s]',ylabel='Heavy control CPU time [ms/update]')
    ax[0,1].set(xlabel='Simulation time since first motion update [s]',ylabel='Actual control source interval [ms]')
    x=np.arange(len(reports))
    ax[1,0].bar(x-.18,[r['control_compute_cpu_ms_per_sim_s'] for r in reports],width=.36,label='Heavy block: process CPU')
    ax[1,0].bar(x+.18,[r['received_tick_wall_ms_per_sim_s'] for r in reports],width=.36,label='All received ticks: wall time')
    ax[1,0].set(xticks=x,xticklabels=labels,ylabel='Measured work [ms/simulation s]');ax[1,0].legend()
    ax[1,1].bar(labels,[r['steady_RTF'] for r in reports]);ax[1,1].set(ylabel='Measured simulation / wall time ratio (central motion)')
    for a in ax.flat:a.grid(alpha=.2)
    ax[0,0].legend();ax[0,1].legend();fig.savefig(output/'comparison.png',dpi=150);plt.close(fig)
    summary={'cases':reports,'comparison_scope':'same short horizontal XY motion; repeated trials and full travel needed for generalization'}
    (output/'comparison.json').write_text(json.dumps(summary,indent=2))
    rows=''.join('<tr>'+''.join(f'<td>{html.escape(str(v))}</td>' for v in [l,round(r['measured_update_rate_hz'],2),round(r['steady_RTF'],3),round(r['control_compute_cpu_ms_per_sim_s'],2),round(r['peak_3D_following_error_mm'],3),r['grasp_residual_peak_mm'],r['runtime_passed']])+'</tr>' for l,r in zip(labels,reports))
    links=''.join(f'<li><a href="{Path(r["case"]).relative_to(output)}/phase3_index.html">{html.escape(l)}: physical motion, force, joints</a></li>' for l,r in zip(labels,reports))
    qualification=''
    if (output/'decision.json').exists():
        decision=json.loads((output/'decision.json').read_text())
        qualification='<h2>Adoption status: long-distance qualification failed</h2><p>軽量化・周期比較の機能を追加しましたが、長距離は未合格です。既定の100 Hz・FK/J再利用無効を維持します。10 mmの追従許容差で2 mmの把持監視を緩めていません。</p>'
        qualification+='<p><a href="REPORT.md">変更理由・起動手順・未解決事項</a> / <a href="implementation.diff">変更差分</a> / <a href="cached50_prearm_failure.json">初回準備失敗の記録</a></p>'
        qualification+='<ul>'+''.join('<li><a href="'+r['case']+'/partial_index.html">'+html.escape(r['name'])+': incomplete motion, guard-stop graph and CSV</a></li>' for r in decision['long_trials'])+'</ul>'
        qualification+='<details><summary>Exact adoption decision and failed qualifications</summary><pre>'+html.escape(json.dumps(decision,ensure_ascii=False,indent=2))+'</pre></details>'
    (output/'index.html').write_text('<!doctype html><html lang="ja"><meta charset="utf-8"><title>Control performance comparison</title><style>body{font:16px sans-serif;max-width:1250px;margin:24px auto}img{width:100%}table{border-collapse:collapse}td,th{border:1px solid #bbb;padding:8px}</style><h1>Control performance comparison</h1><p>追従差10 mm、把持ずれ2 mmの既存判定を維持。F/Tと安全監視は間引かない。CPU時間とGazebo全体の実時間比は別の指標です。</p><table><tr><th>Mode</th><th>Measured Hz</th><th>RTF</th><th>Heavy CPU ms/sim s</th><th>Peak following mm</th><th>Grip residual mm</th><th>Runtime passed</th></tr>'+rows+'</table><img src="comparison.png"><ul>'+links+'</ul><a href="comparison.json">Full measured JSON</a><p>単回の短距離比較です。接触物理・計測・通信の負荷は残り、処理全体が制御計算と同じ比率で速くなるとは限りません。</p></html>')
    if qualification:
        index=output/'index.html'
        index.write_text(index.read_text().replace('<h1>Control performance comparison</h1>',
            '<h1>Control performance comparison</h1>'+qualification))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',action='append',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args();r=generate(a.case,a.output)
    print(json.dumps([{'rate':x['control_rate_hz'],'cache':x['cache'],'RTF':x['observed_RTF'],'peak_follow_mm':x['peak_3D_following_error_mm']} for x in r['cases']],indent=2))
