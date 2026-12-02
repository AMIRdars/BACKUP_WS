#!/usr/bin/env python3
"""Offline Phase 1 XY evidence/figures from actual q, wrench, contact and odom."""
import argparse,csv,html,json,hashlib
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from amir_p0_evidence import evaluate
from dual_arm_xy_evidence import motion_evidence


def generate(case):
    case=Path(case).resolve()
    result_name='held_result.json' if (case/'held_result.json').exists() else 'result.json'
    result=json.loads((case/result_name).read_text())
    if not result.get('dual_arm_xy'):raise ValueError('explicit Phase 1 XY trial required')
    from amir_compliance_control.tracking_tolerance import position_tolerance,position_error_within
    tolerance=position_tolerance(result.get('follower_tracking_tolerance_m',.002))
    inherited,all_rows=evaluate(case,result_name)
    phase2=result.get('xy_phase2') is True
    analysis_rows=all_rows;analysis_window=None
    if phase2 and (case/'xy_motion_evidence.json').exists():
        # Runtime freezes this measurement window BEFORE evaluating it and
        # requesting the shared stop. Queued callbacks drained during stop
        # are neither new motion data nor evidence of controller-input age.
        frozen=json.loads((case/'xy_motion_evidence.json').read_text())
        if 'end_sim_s' in frozen:
            end=float(frozen['end_sim_s']);analysis_rows=[r for r in all_rows if float(r['sim_time'])<=end]
            analysis_window={'end_sim_s':end,'source':'original xy_motion_evidence.json, frozen before evaluation/stop',
                'full_CSV_stop_checks_retained':True}
    selected=[r for r in analysis_rows if r.get('admittance_enabled')=='True' and not r.get('stop_reason')
        and not r.get('follower_reason') and r.get('phase') in ('leader_translation','HOLD')]
    if phase2:
        from phase2_xy_evidence import motion_evidence as split_evidence
        evidence=split_evidence(analysis_rows,result['requested_world_xy_m'],result['leader_base_world_xy_m'],result['follower_tracking_tolerance_m'])
    else:evidence=motion_evidence(all_rows,result['requested_world_xy_m'],result['follower_tracking_tolerance_m'])
    checks={**inherited['checks'],**evidence['checks']}
    # Early failed trials may leave these runner-summary fields unset. Judge
    # zero commands from actual recorded messages, never substitute absence
    # of a summary field for a measured nonzero command.
    checks['base_cmd_all_zero']=bool(selected) and all(
        float(r['follower_base_cmd_'+str(i)])==0. for r in selected for i in range(3))
    graph=json.loads((case/'graph.json').read_text())
    for robot in ('leader','follower'):
        for suffix in ('base_cmd','rover_twist','mecanum_drive_controller/reference_unstamped','arm_controller/joint_trajectory'):
            checks[robot+'_single_writer_'+suffix]=len(graph['/'+robot+'/'+suffix])==1
    checks['physical_approach_stopped_before_grasp']=result['physical_base_approach']['passed'] and result['physical_base_approach']['stop_before_grasp']
    checks['no_world_base_fixture']=not result.get('follower_base_fixture') and not (case/'generated/base_fixture_proof.json').exists()
    policy=json.loads((case/'experiment_policy.json').read_text())
    checks['K_zero']=policy['controller_parameters']['virtual_stiffness']==[0.,0.]
    checks['base_assist_disabled']=policy['controller_parameters'].get('enable_base_assist') is False
    checks['leader_completed']=result.get('final_endpoints',{}).get('leader',{}).get('completed_goals')==1
    deadband=None
    if policy['controller_parameters'].get('calibrate_stationary_deadband'):
        vector_band=bool(selected) and selected[0].get('adm_effective_force_deadband_xy_N_0') not in (None,'')
        keys=(['effective_force_deadband_xy_N_0','effective_force_deadband_xy_N_1'] if vector_band else ['effective_force_deadband_N'])+['stationary_noise_peak_xy_N_0','stationary_noise_peak_xy_N_1',
            'deadband_calibration_start_s','deadband_calibration_end_s','deadband_calibration_samples']
        present=bool(selected) and all(r.get('adm_'+k) not in (None,'') for r in selected for k in keys)
        checks['own_stationary_deadband_evidence_present']=present
        if present:
            values=np.array([[float(r['adm_'+k]) for k in keys] for r in selected])
            offset=1 if vector_band else 0
            checks['deadband_frozen_before_motion']=bool(np.all(np.ptp(values,axis=0)==0) and values[0,4+offset]<=float(selected[0]['sim_time']))
            checks['deadband_from_100_stationary_own_samples']=bool(values[0,5+offset]>=100 and values[0,4+offset]-values[0,3+offset]>=.8)
            ceiling=policy['controller_parameters']['force_deadband_N']
            if vector_band:
                checks['deadband_X_unchanged_Y_from_measured_noise']=bool(np.all(np.isfinite(values))
                    and values[0,0]==ceiling and 0<=values[0,1]<=ceiling
                    and np.isclose(values[0,1],10*values[0,3],atol=1e-18,rtol=1e-12))
            else:
                checks['deadband_equals_ten_times_measured_noise_inside_original_ceiling']=bool(
                    np.all(np.isfinite(values)) and np.isclose(values[0,0],10*max(values[0,1:3]),atol=1e-18,rtol=1e-12)
                    and 0<=values[0,0]<=ceiling)
            deadband=dict(zip(keys,values[0].tolist()))
    checks={k:bool(v) for k,v in checks.items()}
    summary={'phase':2 if phase2 else 1,'passed':all(checks.values()),'case':str(case),'checks':checks,
        'analysis_window':analysis_window,'position_tracking_tolerance_m':tolerance,
        'source_csv_sha256':hashlib.sha256((case/'timeseries.csv').read_bytes()).hexdigest(),
        'stationary_force_deadband':deadband,
        'motion':evidence,'inherited':inherited,'source_timing':'asynchronous recorded observer rows, not interpolated; finger source times absent'}
    (case/'xy_evidence.json').write_text(json.dumps(summary,indent=2))
    if not selected:return summary
    def a(prefix,n):return np.array([[float(r[prefix+'_'+str(i)]) for i in range(n)] for r in selected])
    def v(key):return np.array([float(r[key]) for r in selected])
    t=v('sim_time');t-=t[0]
    paths={name:a(prefix,3) for name,prefix in [('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
    deltas={name:p-p[0] for name,p in paths.items()}
    colors={'leader':'#2563eb','follower':'#d97706','object':'#0f766e'}
    fig,ax=plt.subplots(7,2,figsize=(16,24),constrained_layout=True)
    for name,d in deltas.items():
        ax[0,0].plot(d[:,0]*1000,d[:,1]*1000,label=name,color=colors[name]);ax[0,0].plot(d[-1,0]*1000,d[-1,1]*1000,'o',color=colors[name])
        for j in range(2):ax[1,j].plot(t,d[:,j]*1000,label=name,color=colors[name])
    req=np.array(result['requested_world_xy_m'])*1000
    ax[0,0].plot([0,req[0]],[0,req[1]],'k:',label='leader world goal')
    ax[0,0].set(xlabel='World delta X [mm]',ylabel='World delta Y [mm]')
    ax[0,0].set_aspect('equal',adjustable='datalim')
    ax[0,1].plot(t,np.linalg.norm(deltas['follower']-deltas['leader'],axis=1)*1000,label='measured 3D following error')
    ax[0,1].set_ylabel('3D displacement difference [mm]')
    for j,axis in enumerate('XY'):
        ax[1,j].set_ylabel('World delta '+axis+' [mm]')
        ax[2,j].plot(t,a('wrench_filtered',6)[:,j],label='follower own local force '+axis+' [N]')
        other=ax[2,j].twinx();other.plot(t,a('adm_delta_p_dot_adm_m_s',2)[:,j]*1000,'k--',alpha=.5,label='v_adm')
        other.set_ylabel('Own admittance velocity [mm/s]');ax[2,j].set_ylabel('Local incremental F'+axis+' [N]')
    for j,robot in enumerate(('leader','follower')):
        q=a(robot+'_q_actual',5);qd=a(robot+'_qdot_actual',5)
        for i in range(5):ax[3,j].plot(t,(q[:,i]-q[0,i])*180/np.pi,label='Joint_'+str(i+1))
        ax[3,j].set_ylabel(robot+' measured joint change [deg]')
        # Source-time differences use one copy per JointState, not repeated
        # observer values. Preserve the original joint source stamps.
        samples={float(r[robot+'_joint_stamp_s']):[float(r[robot+'_p_actual_'+str(i)]) for i in range(3)] for r in selected}
        stamp=np.array(sorted(samples));p=np.array([samples[s] for s in stamp])
        for i,axis in enumerate('XY'):ax[4,j].plot(stamp[1:]-float(selected[0]['sim_time']),np.diff(p[:,i])/np.diff(stamp)*1000,label='own local TCP '+axis)
        ax[4,j].set_ylabel(robot+' FK source-interval speed [mm/s]')
        body=a(robot+'_gt_position',3)
        scale,unit=(1000.,'mm') if phase2 else (1e6,'um')
        ax[5,j].plot(t,np.linalg.norm(body[:,:2]-body[0,:2],axis=1)*scale,label='physical base GT displacement ['+unit+']')
        other=ax[5,j].twinx()
        for i in range(3):
            other.plot(t,a(robot+'_base_final_reference',3)[:,i],':',label='final cmd '+str(i),alpha=.5)
            other.plot(t,a(robot+'_odom_twist',3)[:,i],'--',label='odom '+str(i),alpha=.5)
        other.set_ylabel('final cmd / measured odom [m/s; rad/s]');ax[5,j].set_ylabel(robot+' base displacement ['+unit+']')
        for side in ('left','right'):ax[6,j].step(t,v(robot+'_native_'+side+'_force_N'),where='post',label=robot+' '+side+' finger |Fx|')
        ax[6,j].set_ylabel('Finger force |Fx| [N]')
    for axes in ax.flat:axes.grid(alpha=.25);axes.legend(fontsize=7,loc='best')
    for axes in ax[1:].flat:axes.set_xlabel('Observer sim time from first motion row [s] (FK velocity: own source time)')
    fig.suptitle(('Phase 2: leader base + arm; follower base stopped' if phase2 else 'Phase 1: both bases stopped')+'; native friction grasp; own-force follower\nworld request '+str(result['requested_world_xy_m'])+' m; measured qualification='+str(summary['passed']))
    for ext in ('png','pdf'):fig.savefig(case/('xy_measured.'+ext),dpi=130)
    plt.close(fig)
    from amir_compliance_control.wrench import LocalModel
    from amir_compliance_control.admittance import rotation_error
    fig,axes=plt.subplots(4,2,figsize=(15,13),sharex=True,constrained_layout=True)
    measured_safety={}
    for column,robot in enumerate(('leader','follower')):
        model=LocalModel((case/'generated'/(robot+'.urdf')).read_text())
        q=a(robot+'_q_actual',5);qd=a(robot+'_qdot_actual',5)
        margin=np.min(np.minimum(q-model.lower,model.upper-q),axis=1)
        sigma=np.array([np.linalg.svd(model.jacobian(v)[:2],compute_uv=False)[-1] for v in q])
        p=a(robot+'_p_actual',3);home_rotation=model.frames(q[0])[1][:3,:3]
        angles=np.array([np.linalg.norm(rotation_error(home_rotation,model.frames(v)[1][:3,:3])) for v in q])
        checks[robot+'_measured_URDF_joint_margin']=bool(min(margin)>.01)
        checks[robot+'_measured_URDF_joint_velocity']=bool(np.max(abs(qd)/model.velocity)<=1.)
        checks[robot+'_measured_XY_singular_value']=bool(min(sigma)>.001)
        checks[robot+'_measured_height_within_recorded_position_tolerance']=position_error_within(max(abs(p[:,2]-p[0,2])),tolerance)
        checks[robot+'_measured_full_orientation_below_existing_0_01rad']=bool(max(angles)<.01)
        measured_safety[robot]={'minimum_joint_margin_rad':float(min(margin)),
            'minimum_XY_task_singular_value_m':float(min(sigma)),
            'actual_URDF_velocity_ratio_peak':float(np.max(abs(qd)/model.velocity)),
            'orientation_from_motion_start_peak_rad':float(max(angles))}
        axes[0,column].plot(t,np.linalg.norm(p[:,:2]-p[0,:2],axis=1)*1000,label=robot+' measured TCP delta from motion start')
        if robot=='follower':axes[0,column].plot(t,np.linalg.norm(a('adm_e_arm_m',3)[:,:2],axis=1)*1000,'--',label='e_arm: measured actual minus latched home')
        axes[0,column].set_ylabel('Actual arm displacement [mm]')
        axes[1,column].plot(t,margin,label='minimum actual joint margin');axes[1,column].axhline(.01,ls=':',color='red',label='existing margin stop')
        axes[1,column].plot(t,sigma,label='sigma_min(J_xy) [m]');axes[1,column].set_ylabel('Joint margin [rad]; sigma [m]')
        axes[2,column].plot(t,angles*1000,label='actual full SO(3) change');axes[2,column].axhline(10,ls=':',color='red',label='existing rotation stop')
        axes[2,column].set_ylabel('Orientation change [mrad]')
        residual=np.linalg.norm(deltas[robot]-deltas['object'],axis=1)*1000
        axes[3,column].plot(t,residual,label='TCP/object displacement residual');axes[3,column].axhline(tolerance*1000,ls=':',color='red',label=f'recorded position tolerance: {tolerance*1000:g} mm')
        axes[3,column].set_ylabel('Grasp translation residual [mm]')
    for axes_item in axes.flat:axes_item.grid(alpha=.25);axes_item.legend(fontsize=8)
    for axes_item in axes[-1]:axes_item.set_xlabel('Observer time from motion start [s]')
    fig.suptitle('Measured joint, pose and native-grasp margins; no invented six-DoF controllability')
    for ext in ('png','pdf'):fig.savefig(case/('xy_safety.'+ext),dpi=130)
    plt.close(fig)
    summary.update(checks=checks,passed=all(checks.values()),measured_arm_safety=measured_safety)
    (case/'xy_evidence.json').write_text(json.dumps(summary,indent=2))
    with (case/'xy_timeseries.csv').open('w',newline='') as f:
        keys=sorted(set().union(*(r.keys() for r in selected)));writer=csv.DictWriter(f,fieldnames=keys);writer.writeheader();writer.writerows(selected)
    failed=[k for k,v in checks.items() if not v]
    title='Phase 2：リーダー台車＋アーム・フォロワー台車停止' if phase2 else 'Phase 1：両台車停止・アームのみXY搬送'
    body=f'<h1>{title}</h1><p>実測判定：{summary["passed"]}（{sum(checks.values())}/{len(checks)}）</p><p>world変位目標 {html.escape(str(result["requested_world_xy_m"]))} m。GTは未把持の事前校正・評価・停止監視のみ。フォロワー制御は自身のF/Tと関節・台車状態だけ。</p>'
    body+='<p>未合格項目：'+html.escape(str(failed))+f'</p><p>Y方向は5自由度の姿勢余裕内に縮小。yawを含む姿勢変化0.01 rad、記録された位置・把持ずれ許容差{tolerance*1000:g} mmを使用。未校正の実機定格として扱いません。</p>'
    body+='<p><a href="xy_measured.pdf">PDF</a> / <a href="xy_safety.pdf">姿勢・安全余裕PDF</a> / <a href="xy_timeseries.csv">時系列CSV</a> / <a href="xy_evidence.json">全判定JSON</a> / <a href="graph.json">実測ノード・topic・writer</a></p><img style="max-width:100%" src="xy_measured.png" alt="実測XY軌跡、力、アドミッタンス、関節変位、実手先速度、台車停止、指把持力"><img style="max-width:100%" src="xy_safety.png" alt="実測姿勢・可操作度・関節余裕・把持ずれ">'
    (case/'xy_index.html').write_text('<!doctype html><html lang="ja"><meta charset="utf-8"><title>AMIR Phase 1 XY</title><body style="font-family:sans-serif;max-width:1400px;margin:25px auto;padding:20px">'+body+'</body></html>')
    return summary


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',type=Path,required=True);a=p.parse_args()
    result=generate(a.case);print(json.dumps({'passed':result['passed'],'checks':len(result['checks']),'failed':[k for k,v in result['checks'].items() if not v]},indent=2))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
