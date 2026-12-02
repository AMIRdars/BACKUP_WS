"""Stream a stopped/failed trial without presenting an incomplete path as passed."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from amir_compliance_control.tracking_tolerance import position_error_within


def generate(case):
    case=Path(case).resolve()
    result_path=case/'result.json'
    if not result_path.exists():result_path=case/'held_result.json'
    result=json.loads(result_path.read_text())
    policy_path=case/'experiment_policy.json'
    policy=json.loads(policy_path.read_text()) if policy_path.exists() else {}
    # Historical runs used a separate 2-mm grasp guard. Never relabel those
    # archived results with the new 10-mm policy.
    following_limit=float(policy.get('position_tracking_tolerance_m',result.get('position_tracking_tolerance_m',.01)))
    grasp_limit=float(policy.get('native_grasp_translation_guard_m',result.get('native_grasp_translation_guard_m',.002)))
    if not result.get('safe_stop_verified') or not result.get('grasp_held_after_stop'):
        raise ValueError('verified stopped, retained grasp required before analysis')
    origins=None;points=[];last_t=-math.inf;peak_follow=0.;peaks={r:0. for r in ('leader','follower')}
    force_range={r:{s:[math.inf,-math.inf] for s in ('left','right')} for r in peaks};contacts={r:True for r in peaks}
    stop=None;first=None;last=None;n=0
    # Small typed subset only; no retained 570-MB dictionary table.
    with (case/'timeseries.csv').open() as f:
        for row in csv.DictReader(f):
            if row.get('phase') not in ('leader_translation','HOLD'):continue
            if not row.get('leader_tcp_world_evaluation_0'):continue
            pos={r:np.array([float(row[p+'_'+str(i)]) for i in range(3)]) for r,p in (
                ('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position'))}
            if not all(np.all(np.isfinite(p)) for p in pos.values()):raise ValueError('nonfinite evaluation pose')
            t=float(row['sim_time']);first=t if first is None else first;last=t;n+=1
            if origins is None:origins={r:p.copy() for r,p in pos.items()}
            delta={r:p-origins[r] for r,p in pos.items()};follow=float(np.linalg.norm(delta['follower']-delta['leader']))
            peak_follow=max(peak_follow,follow);grips=[];forces=[]
            for r in peaks:
                val=row.get(r+'_native_grasp_translation_residual_m')
                grip=float(val) if val else float('nan');grips.append(grip)
                if math.isfinite(grip):peaks[r]=max(peaks[r],grip)
                for side in ('left','right'):
                    val=row.get(r+'_native_'+side+'_force_N');force=float(val) if val else float('nan');forces.append(force)
                    if math.isfinite(force):
                        rng=force_range[r][side];rng[0]=min(rng[0],force);rng[1]=max(rng[1],force)
                    c=row.get(r+'_native_'+side+'_contact')
                    if c:contacts[r]=contacts[r] and c=='True'
            if t-last_t>=.1:
                points.append([t-first,*delta['leader'][:2],*delta['follower'][:2],*delta['object'][:2],follow,*grips,*forces]);last_t=t
            final_delta={r:p.tolist() for r,p in delta.items()}
    # Preserve the first concrete cause before shared-stop secondary faults.
    with (case/'events.jsonl').open() as f:
        for line in f:
            event=json.loads(line)
            if 'guard_stop' in event.get('kind',''):
                stop=event;break
    checks={'requested_motion_completed':False,'following_within_recorded_tolerance':position_error_within(peak_follow,following_limit),
        **{r+'_grasp_residual_within_recorded_tolerance':position_error_within(v,grasp_limit) for r,v in peaks.items()},
        **{r+'_bilateral_contacts_in_received_CSV':c for r,c in contacts.items()},
        'safe_stop_verified':result['safe_stop_verified'],'grasp_held_after_stop':result['grasp_held_after_stop']}
    summary={'passed':False,'scope':'partial failed/stopped trial, not full-path qualification','result_source':result_path.name,'stop_error':result.get('error'),'checks':checks,'samples':n,
        't0_sim_s':first,'end_sim_s':last,'requested_world_xy_m':result['requested_world_xy_m'],
        'position_tracking_tolerance_m':following_limit,'native_grasp_translation_guard_m':grasp_limit,
        'peak_3D_following_error_m':peak_follow,'trigger':stop,'metrics':{r:{'world_displacement_xyz_m':final_delta[r],
            **({'grasp_translation_residual_peak_m':peaks[r],'finger_force_range_N':force_range[r]} if r in peaks else {})} for r in final_delta}}
    (case/'partial_motion_evidence.json').write_text(json.dumps(summary,indent=2))
    a=np.array(points);fig,ax=plt.subplots(4,1,figsize=(13,13),constrained_layout=True)
    for name,j in [('Leader',1),('Follower',3),('Object',5)]:
        ax[0].plot(a[:,0],a[:,j]*1000,label=name+' X');ax[1].plot(a[:,0],a[:,j+1]*1000,label=name+' Y')
    ax[0].set_ylabel('World X displacement [mm]');ax[1].set_ylabel('World Y displacement [mm]')
    ax[2].plot(a[:,0],a[:,7]*1000,label='3D displacement following difference')
    ax[2].plot(a[:,0],a[:,8]*1000,label='Leader object-frame grasp residual')
    ax[2].plot(a[:,0],a[:,9]*1000,label='Follower object-frame grasp residual')
    ax[2].axhline(grasp_limit*1000,color='red',ls='--',label=f'Recorded grasp guard: {grasp_limit*1000:g} mm');ax[2].set_ylabel('Measured difference [mm]')
    for j,label in enumerate(['Leader left','Leader right','Follower left','Follower right']):ax[3].plot(a[:,0],a[:,10+j],label=label)
    ax[3].set_ylabel('Finger normal force [N]')
    for axis in ax:axis.set_xlabel('Simulation time since motion start [s]');axis.grid(alpha=.2);axis.legend()
    fig.savefig(case/'partial_failure.png',dpi=130);fig.savefig(case/'partial_failure.pdf');plt.close(fig)
    (case/'partial_index.html').write_text('<!doctype html><html lang="ja"><meta charset="utf-8"><title>Incomplete trial</title><style>body{max-width:1200px;margin:24px auto;font:16px sans-serif}img{width:100%}pre{white-space:pre-wrap}</style><h1>Incomplete trial — failed qualification</h1><p>終点未達。記録された監視または停止要求により停止。停止理由は下記の記録を参照してください。物理的な把持を維持。共有停止後のFAULT/detached表示と、実測の接触喪失は区別します。図は表示用に10 Hzへ間引き、最大値と反力範囲は全CSVサンプルで計算しています。許容差は試験時の保存ポリシーを参照します。過去ログの閾値は変更しません。</p><img src="partial_failure.png"><a href="timeseries.csv">Full timeseries CSV</a> / <a href="partial_motion_evidence.json">Measured failure evidence</a><pre>'+json.dumps(summary,ensure_ascii=False,indent=2)+'</pre></html>')
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',required=True,type=Path);a=p.parse_args();r=generate(a.case)
    print(json.dumps({'passed':r['passed'],'peak_follow_mm':r['peak_3D_following_error_m']*1000,'trigger':r['trigger'],'metrics':r['metrics']},indent=2))
