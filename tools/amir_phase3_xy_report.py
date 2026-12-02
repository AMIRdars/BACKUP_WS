"""Phase 3 measured motion, arm-priority/base-assist and grasp evidence."""
import argparse,csv,json,hashlib
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from phase3_xy_evidence import motion_evidence
from amir_compliance_control.xy_base_split import validate_xy_calibration
from amir_compliance_control.wrench import LocalModel
from compact_history import CompactHistory


def generate(case):
    case=Path(case).resolve();result_name='held_result.json' if (case/'held_result.json').exists() else 'result.json'
    result=json.loads((case/result_name).read_text());rows=CompactHistory()
    with (case/'timeseries.csv').open() as source:
        for row in csv.DictReader(source):rows.append(row)
    if not result.get('xy_phase3'):raise ValueError('explicit Phase 3 run required')
    from amir_compliance_control.tracking_tolerance import position_tolerance,position_error_within
    tolerance=position_tolerance(result.get('follower_tracking_tolerance_m',.002))
    frozen=json.loads((case/'xy_motion_evidence.json').read_text());end=frozen['end_sim_s']
    confirmation=None
    if frozen.get('confirmed_grip_evidence') is not None:
        from extended_grip_evidence import evaluate
        hashes=json.loads((case/'source_hashes.json').read_text())
        confirmation=evaluate([json.loads(l) for l in (case/'events.jsonl').open() if '"kind": "native_grasp_monitor_sample"' in l],frozen['t0_sim_s'],end,
            hashes['src/humbleble_ws/amir_compliance_control/amir_compliance_control/native_grasp.py'])
    motion=motion_evidence([r for r in rows if float(r['sim_time'])<=end],result['requested_world_xy_m'],result['leader_base_world_xy_m'],result['follower_tracking_tolerance_m'],extended_travel=result.get('phase3_extended_travel',False),grasp_evidence=confirmation)
    checks=motion['checks'];graph=json.loads((case/'graph.json').read_text())
    checks.update(runtime_passed=result['passed'],safe_stop_verified=result['safe_stop_verified'],grasp_held_after_stop=result['grasp_held_after_stop'],gripper_hold_verified=result['gripper_hold_verified'])
    checks['unloaded_own_follower_XY_calibration_passed']=json.loads((case/'phase3_follower_unloaded.json').read_text())['passed']
    validate_xy_calibration(json.loads((case/'follower_xy_odometry_calibration.json').read_text()),case/'generated',robot='follower')
    for robot in ['leader','follower']:
        for suffix in ['base_cmd','rover_twist','mecanum_drive_controller/reference_unstamped','arm_controller/joint_trajectory']:
            checks[robot+'_single_writer_'+suffix]=len(graph['/'+robot+'/'+suffix])==1
        for name in ['safety_gate','actuator_interlock']:
            checks[robot+'_'+name+'_mobile_permission_explicit']=graph['phase2_live_parameters'][f'/{robot}/{name}']['base_zero_only'] is False
    for name in ['follower_arm_only','wrench_preprocessor']:
        checks[name+'_own_local_inputs_only']=not any(t.startswith(('/leader/','/world/','/experiment/')) or 'goal' in t for t,_ in graph['/follower/'+name+'/subscriptions'])
    selected=[r for r in rows if r.get('phase') in ['leader_translation','HOLD'] and r.get('admittance_enabled')=='True' and r.get('adm_base_delta_initial_m_0') and float(r['sim_time'])<=end and not r.get('stop_reason') and not r.get('follower_reason')]
    a=lambda prefix,n:np.array([[float(r[prefix+'_'+str(i)]) for i in range(n)] for r in selected])
    t=np.array([float(r['sim_time']) for r in selected]);t-=t[0]
    actual=a('adm_p_actual_m',3);home=a('adm_p_home_m',3)
    checks['height_and_orientation_inside_existing_guards']=position_error_within(np.max(abs(actual[:,2]-home[:,2])),tolerance) and np.max(np.linalg.norm(a('adm_orientation_error_rad',3),axis=1))<.01
    checks['source_dt_inside_existing_guard']=all(0<float(r['adm_dt_control_s'])<=.05 for r in selected)
    paths={name:a(prefix,3) for name,prefix in [('leader','leader_tcp_world_evaluation'),
        ('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]}
    tracking=a('adm_e_track_xy_m',2);base_command=a('follower_base_cmd',3)
    odom=a('follower_odom_twist',3);residual_velocity=a('adm_arm_residual_velocity_body_m_s',2)
    fig,ax=plt.subplots(5,2,figsize=(15,17),constrained_layout=True)
    for j,axis in enumerate('XY'):
        for name,prefix in [('leader','leader_tcp_world_evaluation'),('follower','follower_tcp_world_evaluation'),('object','payload_model_gt_position')]:
            p=paths[name];ax[0,j].plot(t,(p[:,j]-p[0,j])*1000,label=name)
        ax[0,j].set_ylabel('World '+axis+' displacement [mm]')
        ax[1,j].plot(t,(actual-home)[:,j]*1000,label='measured e_arm')
        ax[1,j].plot(t,tracking[:,j]*1000,label='arm tracking error')
        ax[1,j].set_ylabel(axis+' local arm deviation [mm]')
        ax[2,j].plot(t,base_command[:,j]*1000,label='base command')
        ax[2,j].plot(t,odom[:,j]*1000,label='measured raw odom')
        ax[2,j].plot(t,residual_velocity[:,j]*1000,label='arm residual velocity')
        ax[2,j].set_ylabel(axis+' velocity [mm/s]')
        robot=['leader','follower'][j]
        for side in ['left','right']:ax[3,j].plot(t,[float(r[robot+'_native_'+side+'_force_N']) for r in selected],label=robot+' '+side)
        ax[3,j].set_ylabel('Finger force [N]')
    thresholds=motion['hysteresis'];primary=motion.get('lateral_base_primary',False)
    pure_y=abs(result['requested_world_xy_m'][0])<1e-9 and not primary
    deviation=abs((actual-home)[:,1]) if pure_y else np.linalg.norm((actual-home)[:,:2],axis=1)
    on=thresholds['lateral_on_m' if pure_y else 'on_m']*1000
    off=thresholds['lateral_off_m' if pure_y else 'off_m']*1000
    ax[4,0].plot(t,deviation*1000,label='measured lateral deviation' if pure_y else 'measured arm deviation norm')
    ax[4,0].axhline(on,color='#c2410c',linestyle='--',label=f'activation: {on:g}mm')
    ax[4,0].axhline(off,color='#15803d',linestyle=':',label=f'deactivation: {off:g}mm')
    ax[4,0].set_ylabel('Arm deviation [mm]')
    for sign in [-1,1]:
        if primary:
            ax[1,1].axhline(sign*.2,color='#c2410c',linestyle='--',alpha=.4,label='Y arm reserve test: 0.2 mm' if sign==1 else None)
        else:
            ax[1,1].axhline(sign*thresholds['lateral_on_m']*1000,color='#c2410c',linestyle='--',alpha=.4,label='lateral activation' if sign==1 else None)
            ax[1,1].axhline(sign*thresholds['lateral_off_m']*1000,color='#15803d',linestyle=':',alpha=.4,label='lateral deactivation' if sign==1 else None)
    ax[4,1].step(t,[1. if r['adm_assist_state']=='BASE_ASSIST' else 0. for r in selected],where='post',label='measured controller mode')
    ax[4,1].set_yticks([0,1],['X_ARM_PRIORITY','X_BASE_ASSIST'] if primary else ['ARM_PRIORITY','BASE_ASSIST']);ax[4,1].set_ylim(-.15,1.15)
    ax[4,1].set_ylabel('Follower assistance state')
    for row in ax.flat:row.grid(alpha=.2);row.legend(fontsize=8);row.set_xlabel('Observer simulation time from motion start [s]')
    for event in motion['assist_events']:
        for row in ax.flat:row.axvline(event['sim_time_s']-float(selected[0]['sim_time']),color='#64748b',linestyle=':',alpha=.5)
    fig.suptitle('Phase 3: X arm first / Y base primary; own force and measured-base compensation' if primary else 'Phase 3: own-force arm first; measured-base compensation; yaw command zero')
    for ext in ['png','pdf']:fig.savefig(case/('phase3_measured.'+ext),dpi=130)
    plt.close(fig)
    wf,wa=plt.subplots(2,2,figsize=(14,8),constrained_layout=True)
    for j,robot in enumerate(['leader','follower']):
        wrench=a(robot+'_wrench_raw',6)
        for i,axis in enumerate('XYZ'):wa[0,j].plot(t,wrench[:,i],label='sensor F'+axis)
        wa[0,j].set_title(robot+' measured wrist F/T (sensor frame)');wa[0,j].set_ylabel('Force [N]')
    wrench_increment=a('adm_wrench_increment',6);reference_velocity=a('adm_ee_reference_velocity_initial_m_s',2)
    for i,axis in enumerate('XY'):
        wa[1,0].plot(t,wrench_increment[:,i],label='tared body F'+axis)
        wa[1,1].plot(t,reference_velocity[:,i]*1000,label='own admittance v'+axis)
    wa[1,0].set_title('Follower own tared wrench');wa[1,0].set_ylabel('Force increment [N]')
    wa[1,1].set_title('Follower local-force reference');wa[1,1].set_ylabel('EE reference velocity [mm/s]')
    for panel in wa.flat:panel.grid(alpha=.2);panel.legend(fontsize=8);panel.set_xlabel('Observer simulation time from motion start [s]')
    for ext in ['png','pdf']:wf.savefig(case/('phase3_wrench.'+ext),dpi=130)
    plt.close(wf)
    joint_sample_counts={name:0 for name in ['leader','follower']}
    t0=float(selected[0]['sim_time'])
    for line in (case/'jtc_state_samples.jsonl').open():
        row=json.loads(line)
        if row['phase'] in ['leader_translation','HOLD'] and t0<=row['stamp_s']<=end:
            joint_sample_counts[row['robot']]+=1
    jf,ja=plt.subplots(2,2,figsize=(14,9),constrained_layout=True)
    for column,robot in enumerate(['leader','follower']):
        checks[robot+'_JTC_state_diagnostics_present']=joint_sample_counts[robot]>1
        # Use joint_states for physical measurements, independently of the
        # unchanged JTC open_loop_control setting. Keep JTC logs as API evidence.
        q=a(robot+'_q_actual',5);v=a(robot+'_qdot_actual',5)
        jt=np.array([float(r[robot+'_joint_stamp_s']) for r in selected])-t0
        checks[robot+'_actual_joint_states_present']=len(np.unique(jt))>1 and bool(np.all(np.isfinite(q)))
        model=LocalModel((case/'generated'/(robot+'.urdf')).read_text())
        checks[robot+'_actual_joint_velocity_within_unchanged_URDF']=bool(np.all(np.isfinite(v)) and np.all(abs(v)<=model.velocity+1e-9))
        checks[robot+'_actual_joint_margin_above_0_01rad']=bool(np.all(q>model.lower+.01) and np.all(q<model.upper-.01))
        for j,name in enumerate(model.names):
            ja[0,column].plot(jt,np.rad2deg(q[:,j]-q[0,j]),label=name)
            ja[1,column].plot(jt,np.rad2deg(v[:,j]),label=name)
        ja[0,column].set_title(robot+' measured arm joints')
        ja[0,column].set_ylabel('Joint displacement from start [deg]');ja[1,column].set_ylabel('Actual joint velocity [deg/s]')
    for panel in ja.flat:panel.grid(alpha=.2);panel.legend(fontsize=8);panel.set_xlabel('Joint state source simulation time from motion start [s]')
    for ext in ['png','pdf']:jf.savefig(case/('phase3_joints.'+ext),dpi=130)
    plt.close(jf)
    root=Path(__file__).resolve().parents[1]
    hashes=json.loads((case/'source_hashes.json').read_text())
    control_sources={name:hashlib.sha256((root/name).read_bytes()).hexdigest()==value
        for name,value in hashes.items() if name.startswith('src/humbleble_ws/amir_compliance_control/amir_compliance_control/')}
    # Qualification belongs to the archived run, even after a later workspace
    # revision. Keep the current-workspace comparison as explicit provenance.
    archived_sources={name:hashlib.sha256((case/'source_snapshot'/name).read_bytes()).hexdigest()==hashes[name]
        for name in control_sources}
    checks['frozen_control_sources_match_recorded_hashes']=bool(archived_sources) and all(archived_sources.values())
    motion.update(passed=all(checks.values()),checks={k:bool(v) for k,v in checks.items()},case=str(case),result_source=result_name,
        position_tracking_tolerance_m=tolerance,
        current_control_matches_snapshot=control_sources,
        archived_control_integrity=archived_sources,
        analysis_source_sha256={str(path.relative_to(root)):hashlib.sha256(path.read_bytes()).hexdigest() for path in
            [Path(__file__).resolve(),root/'tools/phase3_xy_evidence.py',root/'tools/phase2_xy_evidence.py',root/'tools/compact_history.py']})
    (case/'phase3_evidence.json').write_text(json.dumps(motion,indent=2))
    title='Phase 3: Xアーム先行・Y台車主軸' if primary else 'Phase 3: アーム先行・台車補助'
    grip_note=''
    if motion.get('confirmed_grip_evidence') is not None:
        grip_note='<h2>Grip qualification and raw instantaneous force</h2><p>Qualification uses the unchanged native monitor: 8 N minimum with 0.3 s confirmation, immediate 26 N maximum; continuous contacts required. Raw short force dips are retained below. Instantaneous all-sample band and confirmed grip are separate results.</p><pre>'+json.dumps({'instantaneous_CSV_band':motion['instantaneous_force_band_checks'],'received_monitor_force_evidence':motion['confirmed_grip_evidence']},ensure_ascii=False,indent=2)+'</pre>'
    (case/'phase3_index.html').write_text('<!doctype html><html lang="ja"><meta charset="utf-8"><title>AMIR Phase 3</title><style>body{font:16px sans-serif;max-width:1300px;margin:25px auto}img{width:100%}pre{white-space:pre-wrap}</style><h1>'+title+'</h1><p>実測判定: '+str(motion['passed'])+' / 検査 '+str(sum(checks.values()))+'/'+str(len(checks))+'</p>'+grip_note+'<p><a href="phase3_evidence.json">判定JSON</a> / <a href="timeseries.csv">時系列CSV</a> / <a href="phase3_measured.pdf">PDF</a></p><img src="phase3_measured.png"><h2>Actual wrist force / local admittance</h2><img src="phase3_wrench.png"><h2>Actual arm joints</h2><img src="phase3_joints.png"><h2>X台車補助の遷移（Y主軸とは独立）</h2><pre>'+json.dumps(motion['assist_events'],ensure_ascii=False,indent=2)+'</pre><p>GTは評価のみ。フォロワーの入力は自身のF/T・関節・odom。停止後のGUI一時停止表示は把持耐久試験ではない。</p></html>')
    return motion


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',required=True,type=Path);r=generate(p.parse_args().case)
    print(json.dumps({'passed':r['passed'],'checks':len(r['checks']),'failed':[k for k,v in r['checks'].items() if not v]},indent=2));raise SystemExit(0 if r['passed'] else 1)
