"""Plots of actual Z micro-trial CSV; failed trials remain failed."""
import argparse,csv,html,json,hashlib
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from z_downward_plan import MOTION_PHASES


def generate(case):
    case=Path(case).resolve();result=json.loads((case/'result.json').read_text());rows=[]
    with (case/'timeseries.csv').open() as source:
        for row in csv.DictReader(source):
            if row.get('adm_z_meas_m') and row['phase'] in MOTION_PHASES:rows.append(row)
    if not rows:raise ValueError('No measured Z samples; inspect preparation failure separately')
    t=np.array([float(r['sim_time']) for r in rows]);t-=t[0]
    def column(key):return np.array([float(r[key]) if r.get(key) else np.nan for r in rows])
    def vector(prefix,n):return np.column_stack([column(prefix+'_'+str(i)) for i in range(n)])
    fig,ax=plt.subplots(3,2,figsize=(16,14),constrained_layout=True)
    for key,label in [('Fz_raw_N','Measured raw Fz'),('Fz_filtered_N','Filtered Fz'),('Fz_ref_N','Frozen equilibrium Fz')]:
        ax[0,0].plot(t,column('adm_'+key),label=label)
    ax[0,0].set_ylabel('Force in follower odom Z [N]')
    for robot,key in [('Leader','leader_tcp_world_evaluation_2'),('Follower','follower_tcp_world_evaluation_2'),('Object','payload_model_gt_position_2')]:
        values=column(key);ax[0,1].plot(t,(values-values[0])*1000,label=robot+' measured world Z')
    reference=column('adm_z_ref_m');actual=column('adm_z_meas_m')
    ax[0,1].plot(t,(reference-reference[0])*1000,ls='--',label='Follower integrated Z reference')
    ax[0,1].set_ylabel('Z displacement from motion start [mm]')
    if np.any(np.isfinite(column('adm_h_up_m'))):
        for key,label in [('h_up_m','Estimated up margin'),('h_down_m','Estimated down margin')]:
            ax[1,0].plot(t,column('adm_'+key)*1000,label=label)
        parameters=result['z_experiment'].get('controller_parameters',{})
        on=parameters.get('z_margin_on_m',.015)*1000;off=parameters.get('z_margin_off_m',.03)*1000
        ax[1,0].axhline(on,ls='--',label=f'Assist on: {on:g} mm')
        ax[1,0].axhline(off,ls=':',label=f'Assist off: {off:g} mm')
    else:ax[1,0].text(.05,.5,'Reach dry-run not enabled / not available in this trial',transform=ax[1,0].transAxes)
    ax[1,0].set_ylabel('Estimated Z margin [mm]')
    p=vector('follower_tcp_world_evaluation',3);p-=p[0]
    leader=vector('leader_tcp_world_evaluation',3);leader-=leader[0]
    for i,axis in enumerate('XY'):ax[1,1].plot(t,(p-leader)[:,i]*1000,label='Follower - leader delta '+axis)
    ax[1,1].set_ylabel('World hand displacement difference [mm]')
    ax[2,0].plot(t,column('follower_base_cmd_0')*1000,label='Follower raw base command X')
    ax[2,0].plot(t,column('follower_odom_twist_0')*1000,label='Follower measured raw odom X')
    ax[2,0].set_ylabel('Body base velocity [mm/s]')
    for robot in ['leader','follower']:
        for side in ['left','right']:
            ax[2,1].plot(t,column(robot+'_native_'+side+'_force_N'),label=robot.title()+' '+side)
    ax[2,1].set_ylabel('Finger normal-force magnitude |Fx| [N]')
    for panel in ax.flat:
        panel.set_xlabel('Observer simulation time from motion start [s]');panel.grid(alpha=.2)
        if panel.lines:panel.legend(fontsize=8)
    down_first=result['z_experiment'].get('motion_order')=='down_up'
    lower=[i for i,r in enumerate(rows) if r['phase']==('leader_translation' if down_first else 'z_lowering')]
    if lower:
        for panel in ax.flat:panel.axvspan(t[lower[0]],t[lower[-1]],color='skyblue',alpha=.12)
        ax[0,1].text(.02,.97,'Blue shading: lowering',va='top',transform=ax[0,1].transAxes,fontsize=9)
    profile_note=' [EARLY-RESERVE INTEGRATION TEST]' if result['z_experiment'].get('early_assist_validation') else ''
    fig.suptitle('Measured Z transport: '+('PASS' if result['passed'] else 'FAILED / INTERRUPTED')+profile_note)
    for ext in ['png','pdf']:fig.savefig(case/('z_measured.'+ext),dpi=140)
    plt.close(fig)
    fig,ax=plt.subplots(3,1,figsize=(13,10),constrained_layout=True)
    separation=np.linalg.norm(vector('leader_gt_position',3)[:,:2]-vector('follower_gt_position',3)[:,:2],axis=1)
    ax[0].plot(t,separation,label='Measured base separation (GT: evaluation only)');ax[0].set_ylabel('Base separation [m]')
    residual=np.linalg.norm(vector('adm_residual_xyz_m_s',3),axis=1)
    ax[1].plot(t,residual*1000,label='XYZ IK velocity residual');ax[1].set_ylabel('IK velocity residual [mm/s]')
    state=np.array([2. if r.get('adm_state')=='SAFE_STOP' else 1. if r.get('adm_predicted_state')=='BASE_ASSIST' else 0. for r in rows])
    ax[2].step(t,state,where='post',label='Predicted assistance state (dry-run if disabled)')
    ax[2].set_yticks([0,1,2],['ARM_ONLY','BASE_ASSIST','SAFE_STOP']);ax[2].set_ylim(-.1,2.1)
    for panel in ax:panel.set_xlabel('Observer simulation time from motion start [s]');panel.legend(fontsize=8);panel.grid(alpha=.2)
    fig.savefig(case/'z_diagnostics.png',dpi=140);plt.close(fig)
    paths={name:vector(prefix,3) for name,prefix in [('leader','leader_tcp_world_evaluation'),
        ('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
    delta={name:p-p[0] for name,p in paths.items()}
    fig,axes=plt.subplots(3,1,figsize=(13,10),constrained_layout=True)
    axes[0].plot(t,column('adm_delta_Fz_N'),label='Measured Fz - frozen Fz reference')
    drive=column('adm_z_admittance_drive_Fz_N')
    if np.any(np.isfinite(drive)):
        axes[0].plot(t,drive,ls='--',label='Admittance drive force (optional slew)')
    axes[0].set_ylabel('Local interaction force [N]')
    axes[1].plot(t,column('adm_v_z_adm_m_s')*1000,label='Local admittance velocity')
    axes[1].set_ylabel('Admittance velocity Z [mm/s]')
    damping=column('adm_z_active_damping_ns_m')
    damping_label='Local active damping'
    if not np.any(np.isfinite(damping)):
        configured=result['z_experiment'].get('controller_parameters',{}).get('z_damping_ns_m')
        if configured is not None:damping=np.full(len(t),configured);damping_label='Configured constant Z damping'
    if np.any(np.isfinite(damping)):
        right=axes[1].twinx();right.step(t,damping,color='tab:orange',alpha=.7,label=damping_label,where='post')
        right.set_ylabel('Z damping [Ns/m]');right.legend(loc='lower right',fontsize=8)
    difference=delta['follower']-delta['leader']
    axes[2].plot(t,difference[:,2]*1000,label='Follower - leader Z displacement')
    axes[2].plot(t,np.linalg.norm(difference,axis=1)*1000,ls='--',label='Measured 3D displacement difference')
    axes[2].axhline(result.get('follower_tracking_tolerance_m',.01)*1000,color='gray',ls=':',label='Following budget')
    axes[2].set_ylabel('Measured displacement difference [mm]')
    down=[i for i,r in enumerate(rows) if r['phase'] in (['leader_translation','HOLD'] if down_first else ['z_lowering','z_lower_settle','z_lower_hold'])]
    for panel in axes:
        panel.set_xlabel('Observer simulation time from motion start [s]');panel.grid(alpha=.2);panel.legend(fontsize=8)
        if down:panel.axvspan(t[down[0]],t[down[-1]],color='skyblue',alpha=.12)
    for ext in ['png','pdf']:fig.savefig(case/('z_direction_response.'+ext),dpi=140)
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(15,9),constrained_layout=True)
    for col,robot in enumerate(['leader','follower']):
        for joint in range(5):
            q=column(robot+'_q_actual_'+str(joint))
            axes[0,col].plot(t,q-q[0],label='Joint_'+str(joint+1))
            axes[1,col].plot(t,column(robot+'_qdot_actual_'+str(joint)),label='Joint_'+str(joint+1))
        axes[0,col].set_title(robot.title()+' measured joints')
        axes[0,col].set_ylabel('Measured joint displacement [rad]')
        axes[1,col].set_ylabel('Measured joint velocity [rad/s]')
    for panel in axes.flat:
        panel.set_xlabel('Observer simulation time from motion start [s]');panel.grid(alpha=.2);panel.legend(fontsize=8)
        if down:panel.axvspan(t[down[0]],t[down[-1]],color='skyblue',alpha=.12)
    for ext in ['png','pdf']:fig.savefig(case/('z_joint_states.'+ext),dpi=140)
    plt.close(fig)
    summary={'passed':result['passed'],'runtime_error':result.get('error'),
        'motion_order':result['z_experiment'].get('motion_order','up_down'),
        'assist_validation_profile':'early_reserve' if result['z_experiment'].get('early_assist_validation') else 'normal',
        'normal_15mm_assist_policy_qualified':result.get('z_motion_evidence',{}).get('normal_15mm_assist_policy_qualified'),
        'return_to_start':result['z_experiment'].get('return_to_start',False),
        'end_displacement_m':{name:p[-1].tolist() for name,p in delta.items()},
        'measured_Z_range_m':{name:[float(np.min(p[:,2])),float(np.max(p[:,2]))] for name,p in delta.items()},
        'following_difference_peak_m':float(np.nanmax(np.linalg.norm(delta['follower']-delta['leader'],axis=1))),
        'Fz_increment_range_N':[float(np.nanmin(column('adm_delta_Fz_N'))),float(np.nanmax(column('adm_delta_Fz_N')))],
        'z_reference_change_m':float(reference[-1]-reference[0]),
        'safe_stop_verified':result.get('safe_stop_verified'),'grasp_held_after_stop':result.get('grasp_held_after_stop'),
        'gripper_hold_verified':result.get('gripper_hold_verified'),
        'follower_base_command_peak_m_s':float(np.nanmax(abs(column('follower_base_cmd_0')))),
        'follower_raw_odom_speed_peak_m_s':float(np.nanmax(abs(column('follower_odom_twist_0')))),
        'scope':'actual saved run; base-assisted success requires observed margin-triggered movement, not only a dry-run prediction'}
    active=[r for r in rows if r.get('adm_enabled')=='True' and not r.get('adm_reason') and not r.get('stop_reason')]
    review={'active_observation_present':bool(active),
        'measured_3D_following_inside_budget':bool(np.all(np.isfinite(difference)) and
            np.max(np.linalg.norm(difference,axis=1))<=result.get('follower_tracking_tolerance_m',.01))}
    if result.get('z_ascent_review_mode')=='incremental_measured_rows':
        review['incremental_ascent_matches_complete_historical_review']=result.get('z_ascent_incremental_matches_offline') is True
    if active:
        alignment=result.get('z_observer_alignment')
        if alignment is not None:
            summary['observer_alignment']=alignment
            review['coherent_observer_rows_all_accounted_for']=alignment.get('valid_samples')==len(active)
            review['coherent_observer_gap_bounded']=round(alignment.get('max_valid_gap_sim_s',1.)*1e9)<=50_000_000
            review['coherent_observer_wait_deadlines']=(alignment.get('max_wait_wall_s',1.)<.15
                and alignment.get('max_wait_sim_s',1.)<.05)
            deferred=case/'z_observer_unaligned.jsonl'
            preserved=[]
            if deferred.exists():
                with deferred.open() as f:preserved=[json.loads(line) for line in f if line.strip()]
            review['all_deferred_raw_inputs_preserved']=(deferred.exists()
                and len(preserved)==alignment.get('deferred_raw_snapshots')
                and all('raw_inputs' in row.get('value',{}) for row in preserved))
            summary['deferred_raw_snapshot_count']=len(preserved)
            summary['deferred_raw_inputs_sha256']=hashlib.sha256(deferred.read_bytes()).hexdigest() if deferred.exists() else None
        number=lambda r,k:float(r[k]) if r.get(k) else float('nan')
        for robot in ['leader','follower']:
            for suffix,bound in [('joint_stamp_s',.05),('wrench_stamp_s',.05),('gt_receipt_sim_time',.1)]:
                ages=np.array([float(r['sim_time'])-number(r,robot+'_'+suffix) for r in active])
                review[robot+'_'+suffix+'_fresh']=bool(np.all(np.isfinite(ages)) and np.min(ages)>=-.02 and np.max(ages)<=bound)
            tree=ET.parse(case/'generated'/(robot+'.urdf'))
            limits=[tree.find(f"joint[@name='Joint_{i}']/limit") for i in range(1,6)]
            q=np.array([[number(r,robot+'_q_actual_'+str(i)) for i in range(5)] for r in active])
            qd=np.array([[number(r,robot+'_qdot_actual_'+str(i)) for i in range(5)] for r in active])
            lo=np.array([float(e.get('lower')) for e in limits]);hi=np.array([float(e.get('upper')) for e in limits])
            speed=np.array([float(e.get('velocity')) for e in limits])
            review[robot+'_measured_joint_margin']=bool(np.all(q>lo+.01) and np.all(q<hi-.01))
            review[robot+'_measured_URDF_velocity']=bool(np.all(np.isfinite(qd)) and np.all(abs(qd)<=speed+1e-9))
        refs=np.array([number(r,'adm_Fz_ref_N') for r in active])
        review['static_Fz_reference_not_updated']=bool(np.all(np.isfinite(refs)) and np.ptp(refs)==0.)
        homes=np.array([[number(r,'adm_p_home_m_'+str(i)) for i in range(3)] for r in active])
        review['follower_arm_home_not_relatched']=bool(np.all(np.isfinite(homes)) and np.all(np.ptp(homes,axis=0)==0.))
        basecmd=np.array([[number(r,'follower_base_cmd_'+str(i)) for i in range(3)] for r in active])
        review['base_Y_yaw_commands_zero']=bool(np.all(basecmd[:,1:]==0.))
        if not result['z_experiment'].get('base_assist'):
            review['ARM_ONLY_base_command_zero']=bool(np.all(basecmd==0.))
            velocity=np.array([[number(r,'follower_odom_twist_'+str(i)) for i in range(3)] for r in active])
            review['ARM_ONLY_actual_odom_stopped']=bool(np.all(np.isfinite(velocity)) and np.max(abs(velocity))<.001)
        moving=[r for r in active if abs(number(r,'follower_base_cmd_0'))>1e-6]
        summary['base_assist_observed']=bool(moving)
        if result['z_experiment'].get('base_assist') and not moving:
            velocity=np.array([[number(r,'follower_odom_twist_'+str(i)) for i in range(3)] for r in active])
            review['no_assist_needed_base_command_zero']=bool(np.all(basecmd==0.))
            review['no_assist_needed_actual_odom_stopped']=bool(
                np.all(np.isfinite(velocity)) and np.max(abs(velocity))<.001)
            if not result['z_experiment'].get('require_base_assist_observed',True):
                first_leg=[r for r in active if r['phase'] in ('leader_translation','HOLD')]
                upward=np.array([number(r,'adm_h_down_m' if down_first else 'adm_h_up_m') for r in first_leg])
                onset=np.array([number(r,'adm_h_on_m') for r in first_leg])
                review['unused_assist_downward_margin_above_on' if down_first else 'unused_assist_upward_margin_above_on']=bool(
                    np.all(np.isfinite(upward)) and np.all(np.isfinite(onset))
                    and np.all(onset>0.) and np.all(upward>onset))
        if moving:
            odom_speed=np.array([np.hypot(number(r,'follower_odom_twist_0'),number(r,'follower_odom_twist_1')) for r in moving])
            base_positions=np.array([[number(r,'follower_gt_position_'+str(i)) for i in range(2)] for r in moving])
            base_distance=float(np.linalg.norm(base_positions[-1]-base_positions[0]))
            summary['assist_measured_raw_odom_speed_peak_m_s']=float(np.nanmax(odom_speed))
            summary['assist_evaluation_world_XY_displacement_m']=base_distance
            # Existing stopped-state bounds: .1mm/s odom and 1mm GT span.
            # These are evidence checks only; no controller limit is changed.
            review['base_movement_measured_in_own_odometry']=bool(
                np.all(np.isfinite(odom_speed)) and np.max(odom_speed)>.0001)
            review['base_movement_observed_in_Gazebo_evaluation']=bool(
                np.all(np.isfinite(base_positions)) and base_distance>.001)
            qdot=np.array([[number(r,'follower_qdot_actual_'+str(i)) for i in range(5)] for r in moving])
            review['arm_measured_motion_continues_during_base_assist']=bool(
                np.all(np.isfinite(qdot)) and np.min(np.linalg.norm(qdot,axis=1))>1e-6)
            from z_assist_observation import valid_recovery_braking
            improvement=[];braking=[];previous_command=float('nan')
            for r in active:
                command=number(r,'follower_base_cmd_0');previous=previous_command;previous_command=command
                if not abs(command)>1e-6:continue
                choices=json.loads(r.get('adm_reach_candidates_json') or '[]')
                selected=json.loads(r.get('adm_selected_candidate_json') or 'null')
                zero=next((c for c in choices if c.get('valid') and c['dx_body_m']==0.),None)
                if selected is None and valid_recovery_braking(r,previous) and zero:
                    braking.append(True)
                    continue
                # The follower can still be rising just after the leader
                # reverses. Review its recorded directional margin, not the
                # leader's phase. Ambiguous equal margins use both (conservative).
                keys=[key for key in ['h_up_m','h_down_m'] if zero and abs(zero[key]-number(r,'adm_h_dir_m'))<1e-10]
                improvement.append(min(selected[key]-zero[key] for key in keys)
                    if selected and selected.get('valid') and zero and keys else float('nan'))
            review['chosen_base_candidates_improve_directional_margin']=bool(
                improvement and np.all(np.isfinite(improvement)) and min(improvement)>=.001-1e-12)
            summary['predicted_margin_gain_min_m']=float(np.nanmin(improvement)) if improvement else None
            summary['recovered_margin_braking_without_new_candidate_samples']=len(braking)
            summary['base_assist_observed_sim_interval_s']=[float(moving[0]['sim_time']),float(moving[-1]['sim_time'])]
            summary['measured_base_travel_peak_m']=max(number(r,'adm_base_travel_m') for r in active)
            if result['z_experiment']['displacement_xyz_m'][:2]==[0.,0.]:
                xy=np.array([[number(r,'follower_tcp_world_evaluation_'+str(i)) for i in range(2)] for r in moving])
                drift=float(np.max(np.linalg.norm(xy-paths['follower'][0,:2],axis=1)))
                summary['follower_world_XY_hold_peak_during_assist_m']=drift
                review['world_XY_grasp_point_held_during_base_assist']=bool(
                    drift<=result.get('follower_tracking_tolerance_m',.01))
    hashes=json.loads((case/'source_hashes.json').read_text())
    archived={name:hashlib.sha256((case/'source_snapshot'/name).read_bytes()).hexdigest()==value
              for name,value in hashes.items()}
    review['recorded_source_snapshot_integrity']=bool(archived) and all(archived.values())
    summary.update(analysis_checks=review,analysis_passed=all(review.values()),
        analysis_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        z_phase=result['z_experiment'].get('phase'))
    summary['overall_passed']=bool(result['passed'] and summary['analysis_passed'])
    summary['assist_observation_required']=bool(result['z_experiment'].get('reach_limited_upward_reference')
        and result['z_experiment'].get('require_base_assist_observed',True))
    summary['ascent_profile']=('quintic velocity ramps and cruise' if result['z_experiment'].get('ascent_ramp_enabled')
        else 'segmented quintic position' if result['z_experiment'].get('ascent_step_m') else 'quintic position')
    summary['recorded_observer_stop_event']=None
    events=case/'events.jsonl'
    if events.exists():
        with events.open() as source:
            for line in source:
                event=json.loads(line)
                if event.get('kind')=='z_following_budget_stop':
                    summary['recorded_observer_stop_event']=event
                    break
    evidence=case/'z_motion_evidence.json'
    if evidence.exists():summary['measured_motion_evidence']=json.loads(evidence.read_text())
    (case/'z_plot_summary.json').write_text(json.dumps(summary,indent=2))
    keys=['sim_time','phase']+[key for key in rows[0] if
        (key.startswith('adm_') and any(word in key for word in ['Fz','z_','h_up','h_down','reach','candidate','q_actual','qdot','base','state','track','p_actual','p_ref','p_home','delta_p','e_arm','residual']))
        or any(key.startswith(robot+prefix) for robot in ['leader','follower'] for prefix in ['_q_actual_','_qdot_actual_','_tcp_world_evaluation_','_odom_twist_','_base_cmd_','_native_'])
        or key.startswith('payload_model_gt_position_')]
    with (case/'z_selected_timeseries.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=keys,extrasaction='ignore');writer.writeheader();writer.writerows(rows)
    (case/'z_index.html').write_text('<!doctype html><html lang="ja"><meta charset="utf-8"><title>AMIR Z実測結果</title>'
        '<style>body{font:16px sans-serif;max-width:1400px;margin:25px auto;padding:12px}img{width:100%}pre{white-space:pre-wrap}</style>'
        '<h1>Z方向：保存ログによる実測結果</h1><p><strong>総合判定：'+('PASS' if summary['overall_passed'] else 'FAILED')+'</strong></p>'
        '<p>実行結果：'+str(result['passed'])+' / 記録・安全確認：'+str(summary['analysis_passed'])+'。'+html.escape(str(result.get('error','')))+'。</p>'
        +('<p>検証用の早期補助プロファイルです。通常15 mm始動条件の合格判定とは区別します。</p>' if result['z_experiment'].get('early_assist_validation') else '')+
        ('<p>補助不要なら台車停止のまま搬送を完了する指定です。未発生の台車補助を合格として数えません。補助が発生した場合は通常の始動・回復・停止判定を全て適用します。</p>'
            if not result['z_experiment'].get('require_base_assist_observed',True) else '')+
        '<p>動作順序：'+('初期位置から下降 → 上昇して初期位置へ復帰' if down_first else '上昇 → 下降して初期位置へ復帰')+'。</p>'
        '<p>第1区間の軌道：'+html.escape(summary['ascent_profile'])+'。観測側の停止記録：'+html.escape(str(summary['recorded_observer_stop_event']))+'</p>'
        '<p><a href="z_selected_timeseries.csv">Z時系列CSV</a> / <a href="z_plot_summary.json">集計JSON</a> / <a href="result.json">元の結果</a></p>'
        '<p>物体GTと台車間距離は評価専用で、フォロワー制御の入力ではありません。可動余裕未取得は空欄とし、推測で補っていません。</p>'
        '<img src="z_measured.png"><img src="z_direction_response.png"><img src="z_joint_states.png"><img src="z_diagnostics.png"><pre>'+html.escape(json.dumps(summary,ensure_ascii=False,indent=2))+'</pre></html>')
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--case',type=Path,required=True)
    print(json.dumps(generate(p.parse_args().case),indent=2))
