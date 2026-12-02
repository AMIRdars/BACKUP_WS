from pathlib import Path
import xml.etree.ElementTree as ET
import time
import numpy as np
import pytest
from amir_compliance_control.vertical_admittance import VerticalAdmittance
from amir_compliance_control.vertical_base_assist import VerticalBaseAssist
from amir_compliance_control.xyz_kinematics import xyz_velocity_dls,compensated_arm_velocity,reach_candidates,orientation_deviation,vertical_margin
from amir_compliance_control.wrench import LocalModel,rotation
from amir_native_arm_support import SCENE

ROOT=Path(__file__).resolve().parents[1]


def model():
    p=ROOT/SCENE/'follower.urdf';m=LocalModel(p.read_text());tree=ET.parse(p)
    q=np.array([float(tree.find(f"ros2_control/joint[@name='{n}']/state_interface[@name='position']/param").text) for n in m.names])
    m.enable_cache(True)
    return m,q


@pytest.mark.parametrize('sign',[-1,1])
def test_signed_pulse_then_new_height_hold_without_spring(sign):
    c=VerticalAdmittance(deadband=.1)
    for _ in range(100):c.step(sign*.6,.01)
    released=c.x
    for _ in range(400):c.step(0.,.01)
    held=c.x
    assert held*sign>released*sign>0 and abs(c.v)<1e-10
    for _ in range(200):c.step(0.,.01)
    assert c.x==pytest.approx(held,abs=1e-10)


def test_static_equilibrium_increment_is_zero_and_does_not_drift():
    c=VerticalAdmittance()
    for _ in range(1000):c.step(0.,.01)
    assert c.x==c.v==0


@pytest.mark.parametrize('force,dt',[(np.nan,.01),(np.inf,.01),(1.,0),(1.,-.01),(1.,.051)])
def test_force_and_time_faults_do_not_advance_integrator(force,dt):
    c=VerticalAdmittance();c.step(1.,.01);old=c.x,c.v
    with pytest.raises(ValueError):c.step(force,dt)
    assert (c.x,c.v)==old


def test_velocity_acceleration_and_workspace_antiwindup():
    c=VerticalAdmittance(speed=.002,acceleration=.01,offset_limit=.001);history=[]
    for _ in range(150):history.append((c.step(100.,.01),c.v))
    x,v=np.array(history).T
    assert max(abs(x))<=.001 and max(abs(v))<=.002
    assert c.saturated and c.v==0
    assert max(np.diff(v))<=.0001+1e-12


@pytest.mark.parametrize('v',[[.001,0,0],[0,0,.001],[0,0,-.001],[.001,0,.001]])
def test_xyz_dls_finite_three_task_and_unchanged_joint_limits(v):
    m,q=model();qd,info=xyz_velocity_dls(m,q,v,damping=.0001)
    np.testing.assert_allclose(m.jacobian(q)[:3]@qd,v,atol=1e-8)
    assert info['sigma_xyz_m']>.001 and np.max(abs(qd))<.03


@pytest.mark.parametrize('yaw',[0.,np.pi/2,np.pi])
def test_actual_base_velocity_and_yaw_are_subtracted_in_xyz(yaw):
    r=rotation([0,0,1],yaw);p=np.array([.5,.02,.65]);desired=np.array([.001,0,.002]);base=np.array([.003,.001,.002])
    residual=compensated_arm_velocity(r,desired,base,p)
    np.testing.assert_allclose(r@(residual+[base[0]-base[2]*p[1],base[1]+base[2]*p[0],0]),desired,atol=1e-15)


def candidates(h=.01,best=.04):
    return [{'dx_body_m':d,'valid':True,'h_up_m':value,'h_down_m':.05-value}
            for d,value in [(0.,h),(-.005,best),(.005,.005)]]


def test_reach_dry_run_always_zero_command_but_predicts_hysteresis():
    c=VerticalBaseAssist()
    for _ in range(40):r=c.step(candidates(),1,.01)
    assert r['state']=='BASE_ASSIST' and r['command_m_s']==0 and r['proposal_m_s']<0


def test_margin_recovery_hysteresis_ramps_and_preserves_vertical_direction():
    c=VerticalBaseAssist();v=[]
    for _ in range(80):v.append(c.step(candidates(),1,.01,enabled=True,collision_permit=True)['command_m_s'])
    assert c.state=='BASE_ASSIST' and min(v)<0
    for _ in range(80):v.append(c.step(candidates(.04,.05),0,.01,enabled=True,collision_permit=True)['command_m_s'])
    assert c.state=='ARM_ONLY' and v[-1]==0
    assert max(abs(np.diff(v)))<=c.acceleration*.01+1e-12


@pytest.mark.parametrize('collision',[True,False])
def test_no_improving_candidate_or_collision_permission_means_no_base_and_stop(collision):
    c=VerticalBaseAssist()
    for _ in range(40):r=c.step(candidates(best=.01 if collision else .04),1,.01,enabled=True,collision_permit=collision)
    assert r['command_m_s']==0 and r['stop_reason']


def test_up_down_scores_can_choose_opposite_horizontal_directions():
    a=VerticalBaseAssist();b=VerticalBaseAssist()
    choices=[{'dx_body_m':d,'valid':True,'h_up_m':up,'h_down_m':down}
             for d,up,down in [(0.,.01,.01),(-.005,.04,.005),(.005,.005,.04)]]
    for _ in range(40):
        up=a.step(choices,1,.01,enabled=True,collision_permit=True)
        down=b.step(choices,-1,.01,enabled=True,collision_permit=True)
    assert up['command_m_s']<0 and down['command_m_s']>0


def test_active_Z_assist_latches_its_direction_through_small_force_reversal():
    c=VerticalBaseAssist(off=.020)
    choices=[{'dx_body_m':d,'valid':True,'h_up_m':up,'h_down_m':.055}
        for d,up in [(0.,.014),(-.005,.010),(.005,.018)]]
    for _ in range(30):r=c.step(choices,1,.02,enabled=True,collision_permit=True)
    assert r['state']=='BASE_ASSIST' and r['command_m_s']>0
    for _ in range(10):
        r=c.step(choices,-1,.02,enabled=True,collision_permit=True)
        assert not r['stop_reason'] and r['assist_direction']==1 and r['requested_direction']==-1
        assert r['h_dir_m']==pytest.approx(.014) and r['command_m_s']>0
    recovered=[{**v,'h_up_m':v['h_up_m']+.010} for v in choices]
    for _ in range(30):r=c.step(recovered,-1,.02,enabled=True,collision_permit=True)
    assert r['state']=='ARM_ONLY' and r['command_m_s']==0 and not r['stop_reason']
    assert r['direction_at_activation']==r['direction_at_recovery']==1
    assert r['assist_direction']==-1  # New direction is accepted after recovery.


def test_adequate_margin_probe_plateau_brakes_during_recovery_dwell():
    c=VerticalBaseAssist(off=.020)
    for _ in range(30):c.step(candidates(),1,.02,enabled=True,collision_permit=True)
    plateau=[{'dx_body_m':d,'valid':True,'h_up_m':.055,'h_down_m':.055} for d in [0.,-.005,.005]]
    velocities=[]
    for _ in range(20):
        r=c.step(plateau,1,.02,enabled=True,collision_permit=True);velocities.append(r['command_m_s'])
        assert not r['stop_reason']
    assert velocities[0]!=0 and velocities[-1]==0 and r['state']=='ARM_ONLY'
    assert np.max(abs(np.diff(velocities)))<=c.acceleration*.02+1e-12


def test_recovery_dwell_never_bypasses_collision_permission():
    c=VerticalBaseAssist(off=.020)
    for _ in range(30):c.step(candidates(),1,.02,enabled=True,collision_permit=True)
    r=c.step(candidates(.04,.04),1,.02,enabled=True,collision_permit=False)
    assert r['command_m_s']==0 and r['stop_reason']=='external collision monitor not available'


def test_numeric_candidates_keep_the_same_grasp_position_and_orientation():
    m,q=model();p,frame=m.frames(q)
    values=reach_candidates(m,q,p,frame[:3,:3],max_height=.015)
    assert len(values)==3 and all(c['valid'] for c in values)
    for c in values:
        target=m.frames(c['q_at_target'])[0]+[c['dx_body_m'],0,0]
        np.testing.assert_allclose(target,p,atol=1e-6)


def test_boundary_refinement_detects_improvement_hidden_by_equal_coarse_bins():
    m,home=model();orientation=m.frames(home)[1][:3,:3]
    # Own measured pose from the first long Z trial's conservative safe stop.
    q=np.array([-5.2138291095e-8,1.19597401565,-.51534175474,-.68063226230,1.570795999998])
    p=m.frames(q)[0];targets=[p,p-[.005,0.,0.]]
    coarse=[vertical_margin(m,q,t,orientation,refinement=.005) for t in targets]
    fine=[vertical_margin(m,q,t,orientation) for t in targets]
    assert coarse[0]['h_up_m']==pytest.approx(coarse[1]['h_up_m'])
    assert fine[1]['h_up_m']-fine[0]['h_up_m']>=.002
    assert all(c['reach_reserve_m']==.005 and c['reach_resolution_m']==.001 for c in fine)
    for t,c in zip(targets,fine):
        # Reported margin still leaves the original 5mm reserve, even after
        # resolving the endpoint on a finer grid.
        from amir_compliance_control.stroke_kinematics import solve_stroke_pose
        solve_stroke_pose(m,np.array(c['q_at_target']),t+[0,0,c['h_up_m']+.005],orientation)


def test_failed_candidate_comparison_is_logged_with_zero_base_command():
    import json
    from types import SimpleNamespace
    from amir_compliance_control.xyz_follower import XYZFollower
    target=np.array([.45,0.,.90]);choices=candidates(best=.01)
    assist=VerticalBaseAssist();assist.state='BASE_ASSIST'
    node=SimpleNamespace(reach_executor=object(),reach_pending=None,reach_started=10.,
        sim=10.,reach=(10.,choices,target.copy()),assist=assist,base_assist_capable=True,
        permit=True,odom_scale=np.ones(2),fault_debug={},base_value=np.ones(3),
        base_home=np.zeros(3),base_pose=lambda:np.zeros(3),
        encoder=SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=0.,y=0.)))),
        p=lambda key:{'z_shared_collision_monitor':True,'z_base_travel_m':.020}[key])
    with pytest.raises(ValueError,match='no candidate improves'):
        XYZFollower.update_reach(node,np.zeros(5),target,np.eye(3),.02,1)
    assert node.base_value.tolist()==node.fault_debug['base_cmd']==[0.,0.,0.]
    assert json.loads(node.fault_debug['reach_candidates_json'])==choices
    assert node.fault_debug['selected_candidate_json']=='null'
    assert node.fault_debug['stop_reason']=='no candidate improves vertical reach'


def test_existing_sources_match_baseline_and_exact_reviewed_native_ns_fix():
    import hashlib,json
    hashes=json.loads((ROOT/'audits/z_admittance_20261121/protected_sources.json').read_text())
    fix=json.loads((ROOT/'audits/z_grip_hold_calibration_20261123/intentional_native_source_change.json').read_text())
    assert fix['path']=='src/humbleble_ws/amir_compliance_control/amir_compliance_control/native_grasp.py'
    assert hashes[fix['path']]==fix['before_sha256']
    timing=json.loads((ROOT/'audits/z_gui_source_coherence_20261130/intentional_source_changes.json').read_text())
    prefix='src/humbleble_ws/amir_compliance_control/amir_compliance_control/'
    assert set(timing)=={prefix+n for n in ('sensor_coherence.py','interlock.py','transport.py','safety.py')}
    for name,value in hashes.items():
        expected=fix['after_sha256'] if name==fix['path'] else value
        if name in timing:
            assert timing[name]['before_sha256']==expected,name
            expected=timing[name]['after_sha256']
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,name


def test_xyz_position_and_orientation_closed_loop_rejects_deviation():
    m,q=model();home,frame=m.frames(q);reference=frame[:3,:3].copy()
    q[3]+=.003;q[4]-=.003
    initial=np.linalg.norm(orientation_deviation(m.frames(q)[1][:3,:3],reference))
    for _ in range(300):
        actual,sensor=m.frames(q);error=orientation_deviation(sensor[:3,:3],reference)
        qd,_=xyz_velocity_dls(m,q,4*(home-actual),angular_velocity=-4*error)
        q=q+qd*.01
    actual,sensor=m.frames(q)
    assert np.linalg.norm(orientation_deviation(sensor[:3,:3],reference))<initial*.01
    np.testing.assert_allclose(actual,home,atol=1e-6)


@pytest.mark.parametrize('dz',[-.005,.005])
def test_unloaded_numeric_xyz_up_down_keeps_xy_and_grasp_orientation(dz):
    m,q=model();home,frame=m.frames(q);reference=frame[:3,:3].copy();target=home+[0,0,dz]
    for _ in range(400):
        actual,sensor=m.frames(q)
        qd,_=xyz_velocity_dls(m,q,np.clip(4*(target-actual),-.002,.002),
            angular_velocity=-4*orientation_deviation(sensor[:3,:3],reference))
        q=q+qd*.01
    actual,sensor=m.frames(q)
    np.testing.assert_allclose(actual,target,atol=1e-6)
    assert np.linalg.norm(orientation_deviation(sensor[:3,:3],reference))<1e-5


@pytest.mark.parametrize('params',[{'z_mass_kg':float('nan')},{'z_speed_m_s':.1},
    {'force_increment_stop_N':1000.},{'z_stiffness_n_m':1.},
    {'z_margin_off_m':.015},{'z_margin_on_m':float('nan')}])
def test_config_rejects_invalid_or_unrelated_policy_before_starting_scene(tmp_path,params):
    import json
    from z_admittance_trial import load
    p=tmp_path/'z.json';p.write_text(json.dumps({'displacement_xyz_m':[0.,0.,.005],
        'speed_m_s':.001,'controller_parameters':params}))
    with pytest.raises(ValueError):load(p)


@pytest.mark.parametrize('phase,mobile',[('1C',False),('2A',False),('2B',True)])
def test_new_launch_uses_isolated_native_partition_and_one_runner(tmp_path,phase,mobile):
    from launch import LaunchContext
    from launch.actions import ExecuteProcess
    from z_admittance_runtime import setup
    import json
    c=LaunchContext();c.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase=phase,enable_base_assist=str(mobile).lower(),x_distance_m='0',z_distance_m='.005',
        speed_m_s='.001',z_mass_kg='2',z_damping_ns_m='10',z_force_deadband_n='.005',
        z_max_speed_m_s='.002',output_directory=str(tmp_path/'run'),headless='true',
        keep_gui_open='true',gui_nvidia_offload='false',ros_domain_id='212')
    actions=setup(c);process=[a for a in actions if isinstance(a,ExecuteProcess)]
    assert len(process)==1
    # ExecuteProcess exposes the substitutions without executing ROS/Gazebo.
    saved=json.loads((tmp_path/'run/z_config.json').read_text())
    assert saved['base_assist']==mobile
    assert saved['x_admittance_profile']=={'mass_kg':2.,'damping_ns_m':2.,'stiffness_n_m':0.}


def test_reachable_bound_update_preserves_integrated_height_without_rehome():
    c=VerticalAdmittance();c.x=.02;c.v=.001
    c.set_reachable_bounds(-.03,.07)
    assert c.x==.02 and c.v==.001
    for _ in range(100):c.step(0.,.01)
    assert .02<c.x<.021
    before=c.x
    with pytest.raises(ValueError):c.set_reachable_bounds(-.03,.01)
    assert c.x==before


def test_expanded_goal_requires_explicit_positive_reach_guarded_mobile_phase(tmp_path):
    import json
    from z_admittance_trial import load
    file=tmp_path/'config.json'
    c={'phase':'2C','base_assist':True,'reach_limited_upward_reference':True,
       'displacement_xyz_m':[0.,0.,.245],'speed_m_s':.001}
    file.write_text(json.dumps(c));assert load(file)['displacement_xyz_m'][2]==.245
    for updates in [{'phase':'1C'},{'base_assist':False},{'reach_limited_upward_reference':False},
                    {'displacement_xyz_m':[0.,0.,-.245]}]:
        file.write_text(json.dumps({**c,**updates}))
        with pytest.raises(ValueError):load(file)


def test_expanded_launch_uses_recovery_margin_inside_recorded_travel_budget(tmp_path):
    from launch import LaunchContext
    from z_admittance_runtime import setup
    import json
    c=LaunchContext();c.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase='2C',enable_base_assist='true',reach_limited_upward_reference='true',
        x_distance_m='0',z_distance_m='.245',speed_m_s='.002',
        z_mass_kg='2',z_damping_ns_m='50',z_force_deadband_n='.003',z_max_speed_m_s='.002',
        output_directory=str(tmp_path/'run'),headless='true',keep_gui_open='false',
        gui_nvidia_offload='false',ros_domain_id='212',z_margin_off_m='auto')
    setup(c)
    value=json.loads((tmp_path/'run/z_config.json').read_text())
    assert value['controller_parameters']['z_margin_off_m']==.020
    assert value['controller_parameters']['z_margin_off_m']>.015
    assert 'z_base_travel_m' not in value['controller_parameters']  # original 20mm guard retained


def round_trip_samples():
    rows=[]
    for phase,offsets in [('leader_translation',np.linspace(0,.005,6)),('HOLD',[.005,.005]),
                           ('z_lowering',np.linspace(.005,0,6)),('z_lower_hold',[0.,0.])]:
        for z in offsets:
            r={'phase':phase,'sim_time':len(rows)*.1,'adm_enabled':True,
               'adm_wrench_source_mode':'sensor','adm_Fz_ref_N':-4.6,'adm_z_meas_m':.65+z,
               'adm_delta_Fz_N':-.02 if phase=='z_lowering' else .02}
            for prefix,x in [('leader_tcp_world_evaluation',-.5),('follower_tcp_world_evaluation',.5),('payload_model_gt_position',0.)]:
                r.update({prefix+'_0':x,prefix+'_1':0.,prefix+'_2':.65+z})
            rows.append(r)
    return rows


def test_round_trip_requires_measured_descent_and_preserves_force_reference():
    from z_admittance_trial import motion_evidence
    import copy
    c={'return_to_start':True,'displacement_xyz_m':[0.,0.,.005],
       'controller_parameters':{'z_force_deadband_n':.003}}
    rows=round_trip_samples();assert motion_evidence(rows,c,.01)['passed']
    bad=copy.deepcopy(rows)
    for r in bad:
        if r['phase'].startswith('z_lower'):r['follower_tcp_world_evaluation_2']=.655
    assert not motion_evidence(bad,c,.01)['checks']['follower_actual_lowering']
    bad=copy.deepcopy(rows);bad[-1]['adm_Fz_ref_N']=-4.5
    assert not motion_evidence(bad,c,.01)['checks']['same_Fz_reference_through_reversal']
    bad=copy.deepcopy(rows);bad[10]['follower_tcp_world_evaluation_2']+=.011
    assert not motion_evidence(bad,c,.01)['checks']['following_3D_inside_budget_entire_round_trip']


@pytest.mark.parametrize('goal',[[0,0,-.005],[.001,0,.005]])
def test_return_rejects_initial_downward_or_combined_axis_goal(tmp_path,goal):
    import json
    from z_admittance_trial import load
    p=tmp_path/'c.json';p.write_text(json.dumps({'displacement_xyz_m':goal,'speed_m_s':.001,'return_to_start':True}))
    with pytest.raises(ValueError,match='pure upward'):load(p)


@pytest.mark.parametrize('distance',[.005,.245])
def test_unchanged_URDF_return_preflight_reaches_original_pose(distance):
    from z_admittance_trial import plan
    c={'displacement_xyz_m':[0.,0.,distance],'speed_m_s':.002,'return_to_start':True}
    result=plan(ROOT,c)
    for arm in result['arms'].values():
        assert arm['return']['end_position_error_m']<1e-6
        assert arm['return']['peak_joint_speed_rad_s']<.03


def test_xml_worker_checks_return_while_live_cache_is_independent():
    from amir_compliance_control.xyz_leader import verify_xyz_branch_from_xml
    from amir_compliance_control.stroke_kinematics import solve_stroke_pose
    m,q=model();home,frame=m.frames(q);high=solve_stroke_pose(m,q,home+[0,0,.005],frame[:3,:3])
    verify_xyz_branch_from_xml((ROOT/SCENE/'follower.urdf').read_text(),high,home+[0,0,.005],frame[:3,:3],np.array([0,0,-.005]))


@pytest.mark.parametrize('valid_ascent',[True,False])
def test_lowering_only_follows_accepted_ascent_without_resetting_follower(tmp_path,valid_ascent):
    from types import SimpleNamespace
    from z_admittance_trial import run_lowering
    import copy
    rows=round_trip_samples()[:8]
    if not valid_ascent:
        for r in rows:r['follower_tcp_world_evaluation_2']=.65
    follower={'Fz_ref_N':-4.6,'p_home_m':[.45,0,.65],'z_ref_m':.655,'e_arm_m':[0,0,.005],
              'v_z_adm_m_s':0.,'z_error_m':0.}
    before=copy.deepcopy(follower);state={'leader':{'accepted_goals':1,'completed_goals':1}};sent=[]
    def publish(msg):
        sent.append(msg);state['leader'].update(accepted_goals=2,completed_goals=2)
    sim=[10.];report={'completed_waypoints':[]}
    def wait(predicate,*args):
        for _ in range(10):
            if predicate():return
            time.sleep(.001)  # Let the read-only review worker run.
            sim[0]+=.1
        assert False,'predicate did not complete'
    args=dict(rows=rows,c={'return_to_start':True,'displacement_xyz_m':[0.,0.,.005],
        'speed_m_s':.001,'controller_parameters':{'z_force_deadband_n':.003}},tolerance=.01,
        out=tmp_path,report=report,phase=['HOLD'],sim=sim,state=state,goal=SimpleNamespace(publish=publish),
        wait=wait,simwait=lambda seconds:sim.__setitem__(0,sim[0]+seconds),adm=follower,base={},latest={})
    if valid_ascent:
        run_lowering(**args)
        assert len(sent)==1 and sent[0].vector.z==-.005 and sent[0].header.frame_id=='leader/base_footprint'
        assert report['leader_lower_completed']
    else:
        with pytest.raises(RuntimeError,match='ascent acceptance'):run_lowering(**args)
        assert not sent
    assert follower==before


@pytest.mark.parametrize('clock_running',[True,False])
def test_lowering_refreshes_clock_after_slow_ascent_review_before_goal(tmp_path,monkeypatch,clock_running):
    from types import SimpleNamespace
    import z_admittance_trial as z
    sim=[10.];producer=[10.];sent=[];state={'leader':{'accepted_goals':1,'completed_goals':1}}
    original_review=z.motion_evidence
    def delayed_review(*args):
        result=original_review(*args)
        producer[0]=10.4  # Physics continued while the recorder reviewed paths.
        return result
    monkeypatch.setattr(z,'motion_evidence',delayed_review)
    # Isolate the clock-wait regression; worker pumping has its own test below.
    monkeypatch.setattr(z,'review_ascent_while_receiving',
        lambda rows,c,tolerance,wait:delayed_review(rows,{**c,'return_to_start':False},tolerance))
    def wait(predicate,*args):
        for _ in range(12):
            if predicate():return
            if not clock_running:raise TimeoutError('clock callbacks stopped')
            sim[0]=producer[0];producer[0]+=.1
        raise TimeoutError('predicate did not complete')
    def publish(msg):
        timestamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        assert -.02<=producer[0]-timestamp<=.15
        assert timestamp>10.  # The stale pre-review clock was not reused.
        sent.append(msg);state['leader'].update(accepted_goals=2,completed_goals=2)
    def run():
        z.run_lowering(rows=round_trip_samples()[:8],c={'return_to_start':True,
            'displacement_xyz_m':[0.,0.,.005],'speed_m_s':.001,
            'controller_parameters':{'z_force_deadband_n':.003}},tolerance=.01,
            out=tmp_path,report={'completed_waypoints':[]},phase=['HOLD'],sim=sim,state=state,
            goal=SimpleNamespace(publish=publish),wait=wait,
            simwait=lambda seconds:sim.__setitem__(0,sim[0]+seconds),
            adm={'v_z_adm_m_s':0.,'z_error_m':0.},base={},latest={})
    if clock_running:
        run();assert len(sent)==1
    else:
        with pytest.raises(TimeoutError,match='clock callbacks stopped'):run()
        assert sent==[]


@pytest.mark.parametrize('distance',[.005,.010,.245])
def test_lowering_velocity_ramps_preserve_existing_speed_acceleration_and_endpoint(distance):
    from amir_compliance_control.xyz_leader import xyz_ramped_reference
    d=np.array([0.,0.,-distance]);speed=.002;acceleration=.0012
    total=xyz_ramped_reference(0.,d,speed,acceleration)[2]
    times=np.linspace(0,total,4001)
    samples=[xyz_ramped_reference(t,d,speed,acceleration) for t in times]
    p=np.array([s[0] for s in samples]);v=np.array([s[1] for s in samples])
    assert np.max(np.linalg.norm(v,axis=1))<=speed+1e-12
    assert np.max(np.linalg.norm(np.diff(v,axis=0),axis=1)/(times[1]-times[0]))<=acceleration+1e-7
    assert np.all(np.diff(p[:,2])<=1e-12)
    np.testing.assert_allclose(p[-1],d,atol=1e-12)
    np.testing.assert_allclose(v[[0,-1]],0,atol=1e-12)


def test_long_return_generates_early_physical_motion_without_increasing_limits():
    from amir_compliance_control.xyz_leader import xyz_reference,xyz_ramped_reference
    d=np.array([0.,0.,-.245])
    slow=xyz_reference(3.,d,.002,.0012)[0][2]
    ramp=xyz_ramped_reference(3.,d,.002,.0012)[0][2]
    assert abs(slow)<.00001 and abs(ramp)>.002


def test_lowering_settles_from_local_admittance_not_leader_or_object_goal():
    from z_admittance_trial import lowering_local_settled
    assert lowering_local_settled({'v_z_adm_m_s':0.,'z_error_m':0.})
    assert not lowering_local_settled({'v_z_adm_m_s':-.0006,'z_error_m':0.})
    assert not lowering_local_settled({'v_z_adm_m_s':0.,'z_error_m':.001})
    assert not lowering_local_settled({})


def test_return_speed_cannot_exceed_qualified_outward_speed(tmp_path):
    import json
    from z_admittance_trial import load,plan
    c={'displacement_xyz_m':[0.,0.,.005],'speed_m_s':.002,'return_to_start':True}
    result=plan(ROOT,c)
    assert result['speed_policy']['return_speed_m_s']==.001
    for value in [0.,-.001,.003,float('nan')]:
        p=tmp_path/'c.json';p.write_text(json.dumps({**c,'return_speed_m_s':value}))
        with pytest.raises(ValueError,match='return speed'):load(p)


@pytest.mark.parametrize('returning,direction',[(False,1),(False,-1),(True,1),(True,-1)])
def test_leader_return_profile_preserves_one_way_and_upward_reference(returning,direction):
    from types import SimpleNamespace
    from amir_compliance_control.xyz_leader import XYZLeader,xyz_reference,xyz_ramped_reference
    values={'z_return_ramp_enabled':returning,'z_ascent_ramp_enabled':False,
            'z_first_leg_downward':False,
            'z_return_speed_m_s':.001,'arm_acceleration_m_s2':.0012}
    leader=SimpleNamespace(motion_speed=.002,p=values.__getitem__)
    displacement=np.array([0.,0.,direction*.245])
    actual=XYZLeader.path_reference(leader,3.,displacement)
    expected=(xyz_ramped_reference(3.,displacement,.001,.0012) if returning and direction<0
              else xyz_reference(3.,displacement,.002,.0012))
    for got,want in zip(actual,expected):np.testing.assert_allclose(got,want,rtol=0,atol=1e-12)


@pytest.mark.parametrize('enabled',[False,True])
@pytest.mark.parametrize('displacement',[[0.,0.,.245],[.003,0.,.003],[0.,0.,-.005]])
def test_ascent_ramp_is_explicit_and_does_not_change_XZ_or_one_way_descent(enabled,displacement):
    from types import SimpleNamespace
    from amir_compliance_control.xyz_leader import XYZLeader,xyz_reference,xyz_ramped_reference
    values={'z_return_ramp_enabled':False,'z_ascent_ramp_enabled':enabled,
            'z_first_leg_downward':False,
            'z_return_speed_m_s':.001,'arm_acceleration_m_s2':.0012}
    leader=SimpleNamespace(motion_speed=.002,p=values.__getitem__)
    d=np.array(displacement)
    profile=xyz_ramped_reference if enabled and d[0]==0 and d[2]>0 else xyz_reference
    for got,want in zip(XYZLeader.path_reference(leader,3.,d),profile(3.,d,.002,.0012)):
        np.testing.assert_allclose(got,want,rtol=0,atol=1e-12)


@pytest.mark.parametrize('overrides',[
    {'ascent_ramp_enabled':'true'}, {'return_to_start':False}, {'ascent_step_m':.005},
    {'displacement_xyz_m':[.001,0.,.005]}, {'displacement_xyz_m':[0.,0.,-.005]}])
def test_invalid_ascent_ramp_configuration_rejected_before_start(tmp_path,overrides):
    import json
    from z_admittance_trial import load
    config={'displacement_xyz_m':[0.,0.,.005],'speed_m_s':.001,
            'return_to_start':True,'ascent_ramp_enabled':True,**overrides}
    path=tmp_path/'c.json';path.write_text(json.dumps(config))
    with pytest.raises(ValueError):load(path)


def test_ascent_ramp_preflight_verifies_both_arms_and_records_actual_profile():
    from z_admittance_trial import plan
    from amir_compliance_control.xyz_leader import xyz_ramped_reference
    config={'displacement_xyz_m':[0.,0.,.010],'speed_m_s':.001,
            'return_to_start':True,'ascent_ramp_enabled':True}
    result=plan(ROOT,config)
    assert result['duration_s']==pytest.approx(xyz_ramped_reference(0.,np.array([0.,0.,.01]),.001,.0012)[2])
    assert result['ascent_profile']=='quintic velocity ramps and cruise'
    for arm in result['arms'].values():
        assert arm['peak_joint_speed_rad_s']<.03*.95
        assert arm['peak_joint_acceleration_rad_s2']<.15*.95
        assert arm['return']['end_position_error_m']<1e-6


@pytest.mark.parametrize('speed,accepted',[(.001,True),(.002,False),(.003,False)])
def test_long_cruise_needs_follower_speed_headroom_for_disturbance_recovery(tmp_path,speed,accepted):
    import json
    from z_admittance_trial import load
    config={'phase':'2C','base_assist':True,'reach_limited_upward_reference':True,
        'return_to_start':True,'ascent_ramp_enabled':True,'displacement_xyz_m':[0.,0.,.245],
        'speed_m_s':speed,'controller_parameters':{'z_speed_m_s':.002}}
    path=tmp_path/'c.json';path.write_text(json.dumps(config))
    if accepted:assert load(path)==config
    else:
        with pytest.raises(ValueError,match='recovery speed'):load(path)


def test_launch_rejects_long_cruise_without_headroom_before_creating_run(tmp_path):
    from launch import LaunchContext
    from z_admittance_runtime import setup
    context=LaunchContext();context.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase='2C',enable_base_assist='true',reach_limited_upward_reference='true',
        z_return_to_start='true',z_ascent_ramp_enabled='true',z_distance_m='.245',
        x_distance_m='0',speed_m_s='.002',z_max_speed_m_s='.002',output_directory=str(tmp_path/'run'))
    with pytest.raises(ValueError,match='recovery speed'):setup(context)
    assert not (tmp_path/'run').exists()


def test_Z_following_guard_keeps_same_baseline_through_lowering_and_detects_10mm():
    from z_admittance_trial import ZFollowingGuard
    import copy
    guard=ZFollowingGuard();rows=round_trip_samples()
    for row in rows:assert guard.observe(row)<1e-12
    bad=copy.deepcopy(rows[-1]);bad['follower_tcp_world_evaluation_2']+=.0101
    assert guard.observe(bad)>.01
    bad['follower_tcp_world_evaluation_2']=float('nan')
    with pytest.raises(ValueError,match='nonfinite'):guard.observe(bad)


@pytest.mark.parametrize('distance',[.001,.005,.009,.010,.245])
def test_return_segments_cover_full_distance_without_reference_resets(distance):
    from z_admittance_trial import return_segments
    legs=return_segments(distance,{})
    assert all(0<x<=.005+1e-12 for x in legs)
    assert abs(sum(legs)-distance)<1e-12
    if distance==.245:assert len(legs)==49


def test_segmented_lowering_sends_only_small_leader_goals_after_local_settling(tmp_path):
    from types import SimpleNamespace
    from z_admittance_trial import run_lowering
    rows=round_trip_samples()[:8]
    for row in rows:
        for key in list(row):
            if key.endswith('_world_evaluation_2') or key=='payload_model_gt_position_2':row[key]=.65+(row[key]-.65)*2
    follower={'v_z_adm_m_s':0.,'z_error_m':0.,'Fz_ref_N':-4.6,'p_home_m':[.45,0,.65]}
    before=dict(follower);state={'leader':{'accepted_goals':1,'completed_goals':1}};sent=[];sim=[10.]
    def publish(msg):
        sent.append(msg);state['leader']['accepted_goals']+=1;state['leader']['completed_goals']+=1
    def wait(predicate,*args):
        for _ in range(10):
            if predicate():return
            time.sleep(.001)
            sim[0]+=.1
        assert False
    report={'completed_waypoints':[]}
    run_lowering(rows=rows,c={'return_to_start':True,'displacement_xyz_m':[0,0,.01],'speed_m_s':.001,
        'controller_parameters':{'z_force_deadband_n':.003}},tolerance=.01,out=tmp_path,report=report,
        phase=['HOLD'],sim=sim,state=state,goal=SimpleNamespace(publish=publish),wait=wait,
        simwait=lambda seconds:sim.__setitem__(0,sim[0]+seconds),adm=follower,base={},latest={})
    assert [msg.vector.z for msg in sent]==[-.005,-.005]
    assert report['completed_waypoints'][-1]['leader_cumulative_Z_return_m']==-.01
    assert report['leader_lower_completed'] and follower==before


@pytest.mark.parametrize('compact',[False,True])
def test_ascent_review_pumps_feedback_and_reads_an_immutable_window(monkeypatch,compact):
    from threading import Event,get_ident
    from compact_history import CompactHistory
    import z_admittance_trial as z
    rows=CompactHistory() if compact else []
    rows.append({'sequence':1});release=Event();main=get_ident();pumps=[]
    def review(snapshot,c,tolerance):
        assert get_ident()!=main
        assert release.wait(1.)
        assert [r['sequence'] for r in snapshot]==[1]
        assert c['return_to_start'] is False
        return {'passed':True}
    def wait(predicate,timeout,healthy):
        assert healthy is True
        rows.append({'sequence':2});pumps.append(True);release.set()
        deadline=time.monotonic()+timeout
        while not predicate():
            assert time.monotonic()<deadline
            time.sleep(.001)
    monkeypatch.setattr(z,'motion_evidence',review)
    assert z.review_ascent_while_receiving(rows,{'return_to_start':True},.01,wait)=={'passed':True}
    assert pumps and [r['sequence'] for r in rows]==[1,2]


@pytest.mark.parametrize('actual_stop',[True,False])
def test_completed_Z_motion_stops_before_any_historical_review(actual_stop):
    from z_admittance_trial import stop_z_before_historical_review
    report={};phase=['z_lower_hold'];sim=[10.];order=[]
    state={r:{'state':'TRANSPORT'} for r in ['leader','follower']}
    output={r:[.001,0.,0.] for r in state}
    def call(name):
        assert name=='/transport/safety/stop' and phase[0]=='z_post_motion_stop'
        order.append('request')
    def wait(predicate,timeout,healthy):
        assert not predicate() and healthy is False
        if not actual_stop:raise TimeoutError('actual endpoint stop not received')
        for r in state:state[r]['state']='SAFE_STOP';output[r]=[0.,0.,0.]
        sim[0]=10.1;assert predicate();order.append('actual stop')
    if actual_stop:
        stop_z_before_historical_review(report=report,phase=phase,sim=sim,state=state,output=output,call=call,wait=wait)
        assert order==['request','actual stop'] and report['z_stop_before_historical_review']['both_endpoints_safe_stop']
    else:
        with pytest.raises(TimeoutError):
            stop_z_before_historical_review(report=report,phase=phase,sim=sim,state=state,output=output,call=call,wait=wait)
        assert 'z_stop_before_historical_review' not in report
    assert report['z_motion_window_end_sim_s']==10.


@pytest.mark.parametrize('name',['vertical_admittance.py','xyz_follower.py'])
def test_existing_Z_follower_and_mechanics_match_reviewed_optional_force_shaping(name):
    import hashlib,json
    path=Path('src/humbleble_ws/amir_compliance_control/amir_compliance_control')/name
    before=ROOT/'audits/z_round_trip_20261121/before'/path
    reviewed=json.loads((ROOT/'audits/z_force_response_20261128/intentional_z_force_shaping.json').read_text())[str(path)]
    assert hashlib.sha256(before.read_bytes()).hexdigest()==reviewed['before_sha256']
    if name=='xyz_follower.py':
        # New downward permission is opt-in; retain the provenance chain to
        # the previously qualified follower rather than rewriting old proof.
        change=json.loads((ROOT/'audits/z_down_return_20261202/intentional_changes.json').read_text())[str(path)]
        saved=ROOT/'audits/z_down_return_20261202/before'/path
        assert hashlib.sha256(saved.read_bytes()).hexdigest()==reviewed['after_sha256']==change['before_sha256']
        reviewed={'after_sha256':change['after_sha256']}
    assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==reviewed['after_sha256']
    # Disabled-mode numerical equivalence and real-force retention are covered
    # by test_z_force_reference; the existing X source guard remains unchanged.


@pytest.mark.parametrize('override',[
    {'grip_position_hold_validation':'true'},
    {'grip_position_hold_validation':1},
    {'return_to_start':False},
    {'displacement_xyz_m':[.001,0.,.005]},
    {'displacement_xyz_m':[0.,0.,-.005]},
])
def test_grip_position_hold_is_explicit_pure_Z_round_trip_only(tmp_path,override):
    import json
    from z_admittance_trial import load
    c={'displacement_xyz_m':[0.,0.,.005],'speed_m_s':.001,
       'return_to_start':True,'grip_position_hold_validation':True}
    path=tmp_path/'config.json';path.write_text(json.dumps(c))
    assert load(path)['grip_position_hold_validation'] is True
    path.write_text(json.dumps({**c,**override}))
    with pytest.raises(ValueError):load(path)


def test_grip_hold_launch_is_opt_in_and_rejects_one_way_before_output(tmp_path):
    import json
    from launch import LaunchContext
    from z_admittance_runtime import setup
    c=LaunchContext();c.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase='2C',enable_base_assist='true',z_return_to_start='true',
        z_grip_position_hold_validation='true',z_distance_m='.010',x_distance_m='0',speed_m_s='.001',
        z_mass_kg='2',z_damping_ns_m='10',z_force_deadband_n='.003',z_max_speed_m_s='.002',
        output_directory=str(tmp_path/'hold'),headless='true',keep_gui_open='false',
        gui_nvidia_offload='false',ros_domain_id='216')
    setup(c)
    assert json.loads((tmp_path/'hold/z_config.json').read_text())['grip_position_hold_validation'] is True
    c.launch_configurations.update(z_grip_position_hold_validation='false',output_directory=str(tmp_path/'default'))
    setup(c)
    assert json.loads((tmp_path/'default/z_config.json').read_text())['grip_position_hold_validation'] is False
    c.launch_configurations.update(z_return_to_start='false',z_grip_position_hold_validation='true',
        output_directory=str(tmp_path/'invalid'))
    with pytest.raises(ValueError,match='position-hold grip validation'):setup(c)
    assert not (tmp_path/'invalid').exists()


@pytest.mark.parametrize('bad',[None,'mode','missing','sent','accepted','position','state','nonfinite'])
def test_position_hold_policy_checked_before_arming(bad):
    from z_admittance_trial import verify_grip_position_hold_ready
    c={r:{'state':'READY','enabled':True,'position_hold_only':True,'sent_goals':0,
        'accepted_goals':0,'last_command_rad':-.65,'initial_held_position_rad':-.65}
        for r in ['leader','follower']}
    if bad=='mode':c['follower']['position_hold_only']=False
    if bad=='missing':del c['leader']
    if bad=='sent':c['leader']['sent_goals']=1
    if bad=='accepted':c['follower']['accepted_goals']=1
    if bad=='position':c['leader']['last_command_rad']=-.64
    if bad=='state':c['leader']['state']='ACTIVE'
    if bad=='nonfinite':c['leader']['initial_held_position_rad']=float('nan')
    if bad is None:verify_grip_position_hold_ready(c)
    else:
        with pytest.raises(ValueError,match='before motion'):verify_grip_position_hold_ready(c)


@pytest.mark.parametrize('position_hold',[False,True])
def test_native_monitor_launch_replaces_keeper_instead_of_adding_a_second_writer(tmp_path,position_hold):
    import importlib.util
    from launch import LaunchContext
    file=ROOT/'src/humbleble_ws/amir_compliance_control/launch/native_grasp_monitor.launch.py'
    spec=importlib.util.spec_from_file_location('test_native_monitor_launch',file)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    context=LaunchContext();context.launch_configurations.update(run_directory=str(tmp_path),
        grip_maintenance='true',hold_safe_force_imbalance='true',simulation_source_watchdog='true',
        position_hold_only=str(position_hold).lower())
    nodes=module.setup(context)
    executables=[n.node_executable for n in nodes]
    assert executables.count('native_grasp_monitor')==2
    assert executables.count('z_grip_position_hold')==(2 if position_hold else 0)
    assert executables.count('local_grip_maintenance')==(0 if position_hold else 2)
    assert len(nodes)==4


@pytest.mark.parametrize('override',[
    {'require_base_assist_observed':'false'},
    {'require_base_assist_observed':0},
    {'return_to_start':False},
    {'base_assist':False},
    {'reach_limited_upward_reference':False},
    {'phase':'2B'},
    {'early_assist_validation':True},
])
def test_optional_assist_evidence_is_only_explicit_normal_mobile_round_trip(tmp_path,override):
    import json
    from z_admittance_trial import load
    c={'phase':'2C','base_assist':True,'reach_limited_upward_reference':True,'return_to_start':True,
        'require_base_assist_observed':False,'displacement_xyz_m':[0.,0.,.01],'speed_m_s':.001}
    p=tmp_path/'c.json';p.write_text(json.dumps(c));assert load(p)['require_base_assist_observed'] is False
    p.write_text(json.dumps({**c,**override}))
    with pytest.raises(ValueError):load(p)


def test_optional_assist_launch_saves_evaluation_flag_and_keeps_controller_permission(tmp_path):
    import json
    from launch import LaunchContext
    from z_admittance_runtime import setup
    c=LaunchContext();c.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase='2C',enable_base_assist='true',reach_limited_upward_reference='true',
        z_return_to_start='true',z_require_base_assist_observed='false',z_distance_m='.01',x_distance_m='0',speed_m_s='.001',
        z_mass_kg='2',z_damping_ns_m='10',z_force_deadband_n='.003',z_max_speed_m_s='.002',
        output_directory=str(tmp_path/'run'),headless='true',keep_gui_open='false',gui_nvidia_offload='false',ros_domain_id='218')
    setup(c);saved=json.loads((tmp_path/'run/z_config.json').read_text())
    assert saved['base_assist'] is True and saved['require_base_assist_observed'] is False
    assert 'require_base_assist_observed' not in saved['controller_parameters']
    c.launch_configurations.update(enable_base_assist='false',z_phase='1C',reach_limited_upward_reference='false',
        output_directory=str(tmp_path/'bad'))
    with pytest.raises(ValueError,match='optional assist observation'):setup(c)
    assert not (tmp_path/'bad').exists()


@pytest.mark.parametrize('good_return',[False,True])
def test_round_trip_never_inherits_ascent_policy_qualification_after_failed_return(monkeypatch,good_return):
    import z_admittance_trial as z
    old=z.motion_evidence
    def qualified_ascent(rows,c,tolerance):
        up=old(rows,c,tolerance);up['normal_15mm_assist_policy_qualified']=True;return up
    monkeypatch.setattr(z,'motion_evidence',qualified_ascent)
    rows=round_trip_samples()
    if not good_return:rows[-1]['follower_tcp_world_evaluation_2']+=.015
    result=z.round_trip_evidence(rows,{'return_to_start':True,'displacement_xyz_m':[0,0,.005],
        'controller_parameters':{'z_force_deadband_n':.003}},.01)
    assert result['ascent']['normal_15mm_assist_policy_qualified'] is True
    assert result['normal_15mm_assist_policy_qualified'] is good_return


@pytest.mark.parametrize('step',[0.,.001,.005])
def test_segmented_ascent_preflight_covers_both_unchanged_arms(step):
    from z_admittance_trial import plan,ascent_segments
    c={'displacement_xyz_m':[0.,0.,.01],'speed_m_s':.001,'return_to_start':True,'ascent_step_m':step}
    legs=ascent_segments(c)
    assert sum(legs)==pytest.approx(.01)
    assert step==0 or max(legs)<=step+1e-12
    proof=plan(ROOT,c)
    for value in proof['arms'].values():
        assert value['peak_joint_speed_rad_s']<.03
        assert value['return']['end_position_error_m']<1e-6
        if step:assert value['ascent_segments']==len(legs)


@pytest.mark.parametrize('step',[-.001,.0005,.006,float('nan')])
def test_invalid_ascent_segment_is_rejected_before_motion(tmp_path,step):
    import json
    from z_admittance_trial import load
    p=tmp_path/'config.json';p.write_text(json.dumps({'displacement_xyz_m':[0.,0.,.01],
        'speed_m_s':.001,'return_to_start':True,'ascent_step_m':step}))
    with pytest.raises(ValueError,match='ascent segment'):load(p)


def test_segmented_ascent_does_not_enable_itself_on_one_way_goal(tmp_path):
    import json
    from z_admittance_trial import load
    p=tmp_path/'config.json';p.write_text(json.dumps({'displacement_xyz_m':[0.,0.,.01],
        'speed_m_s':.001,'ascent_step_m':.005}))
    with pytest.raises(ValueError,match='explicit round trip'):load(p)


def test_local_settle_has_bounded_failure_when_force_keeps_the_arm_moving():
    from z_admittance_trial import wait_local_settle
    sim=[0.]
    def wait(predicate,*args):
        while not predicate():sim[0]+=.1
    with pytest.raises(RuntimeError,match='30 simulation seconds'):
        wait_local_settle(wait,sim,{'v_z_adm_m_s':.001,'z_error_m':0.},label='Z ascent')
    assert 30.<sim[0]<30.2


def test_ascent_sequencing_waits_for_local_motion_without_resetting_follower(tmp_path):
    from z_admittance_trial import run_segmented_ascent
    from types import SimpleNamespace
    follower={'v_z_adm_m_s':.001,'z_error_m':0.,'Fz_ref_N':-4.6,'p_home_m':[.45,0,.65]}
    state={'leader':{'accepted_goals':0,'completed_goals':0}};sent=[];sim=[10.];phase=['baseline']
    def publish(msg):
        sent.append((msg,sim[0]));state['leader']['accepted_goals']+=1;state['leader']['completed_goals']+=1
        follower['v_z_adm_m_s']=.001
    def wait(predicate,*args):
        for _ in range(100):
            if predicate():return
            sim[0]+=.1
            if sent and sim[0]-sent[-1][1]>1.:follower['v_z_adm_m_s']=0.
        raise AssertionError('local settle did not complete')
    report={'completed_waypoints':[]}
    run_segmented_ascent(c={'displacement_xyz_m':[0.,0.,.01],'speed_m_s':.001,
        'return_to_start':True,'ascent_step_m':.005},out=tmp_path,report=report,phase=phase,
        sim=sim,state=state,goal=SimpleNamespace(publish=publish),wait=wait,adm=follower,
        checkpoint=lambda d:{'grasp_held':True})
    assert len(sent)==2 and [msg.vector.z for msg,t in sent]==[.005,.005]
    assert all(msg.header.frame_id=='leader/base_footprint' for msg,t in sent)
    assert sent[1][1]-sent[0][1]>1.4 and report['z_ascent_settling_sim_s']>2.8
    assert follower['Fz_ref_N']==-4.6 and follower['p_home_m']==[.45,0,.65]
    assert phase[0]=='leader_translation'
    assert report['completed_waypoints'][-1]['leader_cumulative_Z_ascent_m']==pytest.approx(.01)


def test_early_assist_profile_requires_explicit_small_mobile_round_trip(tmp_path):
    import json
    from z_admittance_trial import load
    base={'phase':'2C','base_assist':True,'reach_limited_upward_reference':True,
        'return_to_start':True,'early_assist_validation':True,'displacement_xyz_m':[0.,0.,.02],
        'speed_m_s':.001,'controller_parameters':{'z_margin_on_m':.233,'z_margin_off_m':.238,
        'z_reach_probe_step_m':.01,'z_reach_probe_max_m':.28}}
    path=tmp_path/'early.json';path.write_text(json.dumps(base));assert load(path)['early_assist_validation']
    for change in [{'early_assist_validation':False},{'displacement_xyz_m':[0.,0.,.245]},
            {'return_to_start':False},{'base_assist':False},{'phase':'2B'}]:
        path.write_text(json.dumps({**base,**change}))
        with pytest.raises(ValueError):load(path)


@pytest.mark.parametrize('parameter,value',[('z_margin_on_m',.01),('z_margin_off_m',.40),
    ('z_reach_probe_step_m',.03),('z_reach_probe_max_m',.5)])
def test_early_assist_cannot_weaken_original_reserve_or_grow_probe_unbounded(tmp_path,parameter,value):
    import json
    from z_admittance_trial import load
    parameters={'z_margin_on_m':.233,'z_margin_off_m':.238,'z_reach_probe_step_m':.01,'z_reach_probe_max_m':.28}
    parameters[parameter]=value
    c={'phase':'2C','base_assist':True,'reach_limited_upward_reference':True,
        'return_to_start':True,'early_assist_validation':True,'displacement_xyz_m':[0.,0.,.02],
        'speed_m_s':.001,'controller_parameters':parameters}
    path=tmp_path/'early.json';path.write_text(json.dumps(c))
    with pytest.raises(ValueError,match='bounded conservative'):load(path)


def test_early_assist_report_never_claims_the_normal_15mm_policy_passed():
    from z_admittance_trial import motion_evidence
    c={'early_assist_validation':True,'return_to_start':True,'displacement_xyz_m':[0.,0.,.005],
        'controller_parameters':{'z_force_deadband_n':.003}}
    result=motion_evidence(round_trip_samples(),c,.01)
    assert result['passed'] and result['assist_validation_profile']=='early_reserve'
    assert result['normal_15mm_assist_policy_qualified'] is False


def test_early_profile_launch_keeps_normal_policy_defaults_outside_explicit_test(tmp_path):
    import json
    from launch import LaunchContext
    from z_admittance_runtime import setup
    c=LaunchContext();c.launch_configurations.update(workspace_directory=str(ROOT),
        z_phase='2C',enable_base_assist='true',reach_limited_upward_reference='true',
        z_return_to_start='true',z_ascent_step_m='.005',z_distance_m='.020',x_distance_m='0',speed_m_s='.001',
        z_mass_kg='2',z_damping_ns_m='10',z_force_deadband_n='.003',z_max_speed_m_s='.002',
        z_early_assist_validation='true',z_margin_on_m='.228',z_margin_off_m='.233',
        z_reach_probe_step_m='.020',z_reach_probe_max_m='.280',
        output_directory=str(tmp_path/'early'),headless='true',keep_gui_open='false',
        gui_nvidia_offload='false',ros_domain_id='216')
    setup(c);saved=json.loads((tmp_path/'early/z_config.json').read_text())
    assert saved['early_assist_validation'] and saved['controller_parameters']['z_margin_on_m']==.228
    c.launch_configurations.update(z_early_assist_validation='false',output_directory=str(tmp_path/'normal'))
    with pytest.raises(ValueError,match='nondefault reach reserve'):setup(c)
    assert not (tmp_path/'normal').exists()


def test_early_validation_can_recover_reach_within_original_20mm_base_budget():
    from amir_compliance_control.stroke_kinematics import solve_stroke_pose
    m,q=model();home,frame=m.frames(q);rotation_home=frame[:3,:3]
    initial=vertical_margin(m,q,home,rotation_home,step=.02,max_height=.28)
    assert initial['h_up_m']==pytest.approx(.243)
    on=initial['h_up_m']-.015;off=on+.005
    high=home+[0,0,.020];q=solve_stroke_pose(m,q,high,rotation_home)
    before=vertical_margin(m,q,high,rotation_home,step=.02,max_height=.28)
    assert before['h_up_m']<on
    compensated=high-[.018,0,0];q=solve_stroke_pose(m,q,compensated,rotation_home)
    after=vertical_margin(m,q,compensated,rotation_home,step=.02,max_height=.28)
    np.testing.assert_allclose(m.frames(q)[0]+[.018,0,0],high,atol=1e-6)
    assert after['h_up_m']>off and after['reach_reserve_m']==.020
