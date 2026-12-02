"""Rebuild the Japanese control-method PDF from audited local code and logs.

No simulator, ROS node, external network or controller mutation is used.
"""
from pathlib import Path
import csv
import hashlib
import html
import io
import json
import os
import subprocess
import tempfile

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.mathtext import math_to_image
import numpy as np

OUT = Path(__file__).resolve().parent
ROOT = OUT.parent.parent
AUDIT = ROOT/'audits/z_force_response_20261128'
CASE = AUDIT/'full250_15_restore/trial'
SRC = ROOT/'src/humbleble_ws/amir_compliance_control/amir_compliance_control'
TITLE = 'AMIR740 上下追従と台車補助の制御方法'
PDF_NAME = 'AMIR740_上下追従と台車補助_制御方法_計算式付き.pdf'
DATE = '2026-11-30'
pages, equation_count, formula_sources = [], 0, []
inputs = []


def read_json(path):
    inputs.append(path)
    return json.loads(path.read_text())


def p(text):
    return '<p>'+text+'</p>'


def note(text):
    return '<div class="note">'+text+'</div>'


def eq(expression):
    global equation_count
    equation_count += 1
    formula_sources.append(expression)
    buffer = io.BytesIO()
    math_to_image('$'+expression+'$', buffer, format='svg',
                  prop=FontProperties(size=12))
    svg = buffer.getvalue().decode()
    svg = svg[svg.index('<svg'):]
    return '<div class="equation"><span class="formula">'+svg+'</span><span class="eqno">('+str(equation_count)+')</span></div>'


def table(headers, rows, small=False):
    return '<table'+(' class="small"' if small else '')+'><thead><tr>'+''.join('<th>'+x+'</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table>'


def page(chapter, title, content):
    pages.append((chapter, title, content))


def plots():
    path=CASE/'z_selected_timeseries.csv'
    inputs.append(path)
    keys=['sim_time','adm_delta_Fz_N','adm_z_admittance_drive_Fz_N',
          'adm_h_up_m','adm_h_down_m','adm_base_cmd_0','adm_base_odom_twist_0',
          'adm_base_travel_m','adm_v_z_adm_m_s']
    keys += [r+'_tcp_world_evaluation_'+str(i) for r in ['leader','follower'] for i in range(3)]
    keys += ['payload_model_gt_position_2']+[f'adm_e_track_xyz_m_{i}' for i in range(3)]
    rows=[]
    with path.open() as stream:
        for row in csv.DictReader(stream):
            if row['phase'] not in ['leader_translation','HOLD','z_lowering','z_lower_settle','z_lower_hold']:
                continue
            try: values=[float(row.get(k) or 'nan') for k in keys]
            except ValueError: continue
            if np.isfinite(values[0]): rows.append(values)
    data=np.array(rows); ix={k:i for i,k in enumerate(keys)}
    get=lambda k:data[:,ix[k]]
    t=get('sim_time')-get('sim_time')[0]
    selected=np.unique(np.r_[np.arange(0,len(t),8),len(t)-1])
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False})
    fig, ax=plt.subplots(3,1,figsize=(7.0,4.7),layout='constrained')
    delta={}
    for role,color in [('leader','#164b88'),('follower','#d97213')]:
        pos=np.column_stack([get(f'{role}_tcp_world_evaluation_{i}') for i in range(3)])
        delta[role]=pos-pos[0]
        ax[0].plot(t[selected],delta[role][selected,2]*1000,label=role.title()+' TCP',color=color)
    obj=get('payload_model_gt_position_2');ax[0].plot(t[selected],(obj[selected]-obj[0])*1000,':',label='Object center (evaluation)',color='#00826b')
    ax[0].set_ylabel('World Z displacement [mm]')
    gap=np.linalg.norm(delta['follower']-delta['leader'],axis=1)*1000
    local=np.linalg.norm(np.column_stack([get(f'adm_e_track_xyz_m_{i}') for i in range(3)]),axis=1)*1000
    ax[1].plot(t,gap,label='Actual TCP displacement difference',color='#164b88')
    ax[1].plot(t,local,label='Local reference tracking error',color='#d97213')
    ax[1].axhline(10,color='#b94343',ls=':',label='Existing 10 mm budget')
    ax[1].set_ylabel('Position difference [mm]')
    ax[2].plot(t,get('adm_delta_Fz_N'),label='Measured local Fz increment',color='#164b88')
    ax[2].plot(t,get('adm_z_admittance_drive_Fz_N'),label='Admittance drive force',color='#d97213')
    ax[2].set_ylabel('Force increment [N]')
    for a in ax:
        a.grid(alpha=.22);a.legend(fontsize=7.2,loc='best');a.set_xlabel('Simulation time since transport start [s]')
    fig.savefig(OUT/'tracking.png',dpi=220);fig.savefig(OUT/'tracking.pdf');plt.close(fig)
    active=get('adm_base_travel_m')>.0001
    transition=np.flatnonzero(active)
    left=max(0.,t[transition[0]]-6.)
    # Display the assistance and the beginning of lowering in the same window.
    right=min(t[-1],left+46.)
    fig,ax=plt.subplots(4,1,figsize=(7.,5.0),layout='constrained',sharex=True)
    ax[0].plot(t,get('adm_h_up_m')*1000,label='Conservative upward reserve')
    ax[0].axhline(15,color='#bb5555',ls=':',label='Start: 15 mm')
    ax[0].axhline(20,color='#188569',ls='--',label='Recovery: 20 mm')
    ax[0].set_ylabel('Reserve [mm]')
    scale=read_json(CASE/'follower_xy_odometry_calibration.json')['metres_per_raw_odom_metre_xy'][0]
    ax[1].plot(t,get('adm_base_cmd_0')*scale*1000,label='Base command (calibrated)')
    ax[1].plot(t,get('adm_base_odom_twist_0')*scale*1000,ls='--',label='Measured own odometry')
    ax[1].set_ylabel('Base speed\n[mm/s]')
    ax[2].plot(t,get('adm_base_travel_m')*1000,label='Measured base travel')
    ax[2].axhline(20,color='#bb5555',ls=':',label='Unchanged 20 mm guard')
    ax[2].set_ylabel('Travel [mm]')
    ax[3].plot(t,get('adm_v_z_adm_m_s')*1000,label='Arm Z admittance reference')
    ax[3].set_ylabel('Z speed [mm/s]');ax[3].set_xlabel('Simulation time since transport start [s]')
    for a in ax:
        a.set_xlim(left,right);a.grid(alpha=.22);a.legend(fontsize=7.1,loc='best')
    fig.savefig(OUT/'base_assist.png',dpi=220);fig.savefig(OUT/'base_assist.pdf');plt.close(fig)


def main():
    qualification=read_json(AUDIT/'qualified_result.json')
    summary=read_json(AUDIT/'summary.json')
    current=next(v for v in summary if v['case'].endswith('full250_15_restore/trial'))
    baseline=next(v for v in summary if v['case'].endswith('full250_1p2mm_M2_V2_continuous_gui/trial'))
    config=read_json(CASE.parent/'z_config.json')
    policy=read_json(CASE/'experiment_policy.json')
    servo=read_json(CASE/'follower_servo_response.json')
    graph=read_json(AUDIT/'readonly_graph.json')
    code_names=['wrench.py','wrench_preprocessor.py','vertical_admittance.py','xyz_follower.py',
                'xyz_kinematics.py','vertical_base_assist.py','arm_trajectory_bounds.py',
                'xyz_leader.py','stroke_kinematics.py','strict_arm_only.py','z_transport_launch.py']
    inputs.extend(SRC/n for n in code_names)
    inputs.extend([ROOT/'tools/z_admittance_runtime.py',ROOT/'tools/z_admittance_trial.py',
        ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_z_round_trip.launch.py',
        ROOT/'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_z_admittance.launch.py'])
    archived=read_json(CASE/'source_hashes.json')
    for name in ['vertical_admittance.py','xyz_follower.py','vertical_base_assist.py']:
        key=str((SRC/name).relative_to(ROOT))
        assert hashlib.sha256((SRC/name).read_bytes()).hexdigest()==archived[key]
    plots()

    page('01 / 全体像','アームが先に追従し、台車は可動余裕を回復する',
        p('ROS 2 Humble＋既存Gazebo FortressのAMIR740 2台協調搬送について、現在のコードと保存ログに基づいて制御方法を整理する。対象は直前に提示した<b>1.5 mm/s・250 mm上下往復</b>の設定。作成日：'+DATE+'。')+
        '<div class="flow"><div><b>リーダーのみへ目標</b><br>250 mm上昇 → 保持 → 下降<br>関節軌道でアームを動かす</div><span>↓ 共通搬送物を介した力</span><div><b>フォロワー自身のF/T</b><br>座標変換・静止基準・低域通過フィルタ</div><span>↓</span><div><b>Zアドミッタンス → 高さ参照 → FK誤差補正</b><br>台車速度補償 → 3×5 DLS → 5関節位置指令</div><span>↓ 可動余裕が不足した場合だけ</span><div><b>局所IKで水平移動候補を比較</b><br>改善する方向へ低速台車補助 ＋ アーム追従を継続</div></div>'+
        table(['項目','現在の意味'],[
            ['アームの役割','局所相互作用力に応答し、手先位置を追従する'],
            ['台車の役割','フォロワーのベースX方向の微小移動で上下可動余裕を回復する'],
            ['通信境界','フォロワーへリーダー目標・状態・物体GTを入力しない'],
            ['準備と搬送','接近・把持準備では台車移動を使う。引継ぎ後は単一指令経路で制御する']])+ 
        note('現在のZ試験ではフォロワーのX力覚追従は無効（z_x_follow_enabled=false）。X/Yは把持点保持の位置タスクに含む。過去のXY搬送モード全体を、このZ台車補助方式と同一視しない。'))

    page('02 / 座標・状態量','何を測り、どの誤差を補正するか',
        p('B：フォロワーbase_footprint、O：自身のodom、W：評価用world、S：F/Tセンサ、G：把持点/TCP。qはJoint_1〜Joint_5の実測関節角。RはO←Bの回転行列、oは自身のodomから得る原点。')+
        eq(r'{}^B T_G(q)=\prod_j \left(T_{\mathrm{origin},j}\,T_{\mathrm{joint},j}(q_j)\right)')+
        p('URDFの固定変換と回転軸を連鎖積し、TCP位置pᴮとセンサ姿勢を求める。寸法・軸・関節限界は実URDFから読む。')+
        eq(r'p^O_{\mathrm{actual}}=o+R\,p^B(q)')+
        table(['記号','計算と意味'],[
            ['δz_adm','力から積分して作る高さ参照の変位。実測変位ではない'],
            ['p_homeᴼ','静止把持後、制御開始時に一度だけラッチしたFK＋odom位置'],
            ['e_trackᴼ','p_refᴼ − p_actualᴼ。アーム位置追従ループの誤差'],
            ['e_armᴮ','pᴮ(q) − p_homeᴮ。台車に対する実測アーム変位'],
            ['h_up / h_down','現在の姿勢・目標からIKで調べる上下可動余裕']])+ 
        eq(r'e_{\mathrm{track}}^O=p_{\mathrm{ref}}^O-p_{\mathrm{actual}}^O,\qquad e_{\mathrm{arm}}^B=p^B(q)-p_{\mathrm{home}}^B')+
        note('台車始動の15 mmはh_up / h_downの閾値であり、e_arm=15 mmという判定ではない。また、制御座標Oと評価座標Wは区別する。')+
        p('水平odomには無負荷試験の校正倍率を適用する。今回の記録値はsₓ=0.999926818、sᵧ=0.999973449。Zには水平倍率を適用しない。校正時GTは証明用で、搬送中のフォロワー目標には使わない。'))

    page('03 / 力覚処理','座標変換 → 静止基準 → Z力増分',
        p('センサ時刻に関節角を補間してFKを計算する。σ=±1は実測校正済みのセンサ符号。力をセンサ座標からBへ回し、モーメントは把持点Gへ移す。')+
        eq(r'f_G^B=\sigma R_{BS}f_S,\qquad \tau_G^B=\sigma R_{BS}\tau_S+(r_S^B-r_G^B)\times f_G^B')+
        p('w=[f;τ]について静止サンプル100点で初期バイアスb₀を得る。rawは保存したまま、8 Hzの一次ローパス処理を行う。')+
        eq(r'\alpha_k=1-e^{-2\pi f_c\Delta t_k},\quad \bar w_k=\bar w_{k-1}+\alpha_k(w_k-\bar w_{k-1}),\quad w_{\mathrm{out},k}=\bar w_k-b_0')+
        p('さらにXYZFollowerのenable時に、直近100点のフィルタ出力の力成分を平均してb_Zを一度ラッチする。実際の制御入力は、瞬間のraw Fzから表示用Fz_refを単純に引いた値ではない。')+
        eq(r'b_Z=\frac{1}{100}\sum_{i=1}^{100} f_{\mathrm{out},i}^{B},\qquad \Delta F_{z,k}=e_z^T R_k\left(f_{\mathrm{out},k}^{B}-b_Z\right)')+
        p('表示用Fz_refはenable時rawのZ成分であり、CSVのFz_filteredはFz_ref＋ΔFzとして記録される。制御に使うΔFzの式と表示名を区別する。F/Tは監査済み100 Hz、関節補間の最大時刻差20 ms、入力鮮度上限50 ms。')+
        note('静的重力荷重は初期の基準に含まれる。センサ下流質量0.225931 kgに相当する約2.216 Nを、搬送中に追加で引き直す処理はない。荷重分担・接触・傾きの変化がΔFzへ混ざる可能性は残り、重力単独の因果関係は未分離。基準を搬送中に再設定しない。'))

    page('04 / Zアドミッタンス','Kz=0：力から速度を作り、高さへ積分する',
        p('基本式は速度型の仮想質量・粘性系。ばね項Kzδzは使わない。F_effは次頁の力整形とデッドバンドを通した入力。')+
        eq(r'M_z\dot v_z+D_zv_z=F_{\mathrm{eff}},\qquad K_z=0,\qquad \dot{\delta z}=v_z')+
        p('現在の設定はM_z=2 kg、D_z=5 N·s/m、v_max=0.002 m/s、候補加速度上限a_max=0.05 m/s²。F/T間隔Δtを5 ms以下の内部ステップhへ分ける。後退EulerでM_z(v*−v_n)/h＋D_zv*=F_effと置き、v*について整理する。')+
        eq(r'N=\left\lceil\frac{\Delta t}{0.005}\right\rceil,\quad h=\frac{\Delta t}{N},\quad v^*=\frac{M_zv_n+hF_{\mathrm{eff}}}{M_z+hD_z}')+
        eq(r'l_n=\max(-v_{\max},v_n-a_{\max}h),\qquad u_n=\min(v_{\max},v_n+a_{\max}h)')+
        eq(r'\tilde v_{n+1}=\mathrm{clip}(v^*,l_n,u_n),\qquad \delta z_{n+1}=\mathrm{clip}(\delta z_n+h v_{n+1},z_{\min},z_{\max})')+
        p('v_{n+1}は、上の候補速度に次頁の方向ゲートを適用した値。高さ包絡を超えた場合は速度を0とし、飽和として両機停止へ進む。上昇拡張時も積分値やホームを再ラッチしない。')+
        '<div class="worked"><b>数値代入の例（整形後の力が既に定常値になった状態）</b>'+ 
        p('Fdrive=0.0105 N、デッドバンド0.003 NならF_eff=0.0075 N。定常速度は0.0075/5=0.0015 m/s=1.5 mm/s。v_n=0、h=0.005 sの最初の内部ステップでは、')+
        eq(r'v^*=\frac{2\cdot0+0.005\cdot0.0075}{2+0.005\cdot5}=1.85185\times10^{-5}\ \mathrm{m/s}')+
        p('その1ステップの高さ増分はh v*=9.2593×10⁻⁸ m。入力ゼロでは速度が減衰し、高さは原点へ引き戻されず到達値へ収束する。ただし停止するまでの減衰移動は残る。')+'</div>')

    page('05 / 任意の応答整形','力の変化率・反転確認・元方向への即時復帰',
        p('今回の高速試験ではR_F=0.01 N/s、方向確認=trueを指定。標準値はR_F=0、方向確認=falseで、無効時は従来の計算を保つ。測定F/Tとその停止監視を整形値で置き換えない。')+
        eq(r'F_{\mathrm{cap}}=F_{\mathrm{db}}+D_zv_{\max}=0.003+5\cdot0.002=0.013\ \mathrm{N}')+
        eq(r'F^*_k=\mathrm{clip}(\Delta F_{z,k},-F_{\mathrm{cap}},F_{\mathrm{cap}})')+
        eq(r'F_{\mathrm{drive},k}=\mathrm{clip}(F^*_k,F_{\mathrm{drive},k-1}-R_F\Delta t,F_{\mathrm{drive},k-1}+R_F\Delta t)')+
        p('ただし、確認中の参照方向と同方向へ戻る測定力、または|ΔFz|≤Fdbでは、上式の待ちを入れずFdrive=F*とする。これは速度包絡由来の駆動力制限で、センサの安全定格ではない。')+
        eq(r'F_{\mathrm{eff}}=\mathrm{sgn}(F_{\mathrm{drive}})\max(0,|F_{\mathrm{drive}}|-F_{\mathrm{db}}),\quad T_{\mathrm{confirm}}=\frac{5M_z}{D_z}=2\ \mathrm{s}')+
        p('方向d∈{−1,0,+1}は参照速度の履歴。測定力と駆動力がともにdの逆向きでデッドバンドを超えた時間を計数し、2秒持続で逆転を許す。持続しなければ計数は0へ戻す。')+
        eq(r'v_{n+1}=0\ \mathrm{if}\ d\tilde v_{n+1}<0,\qquad L_c=v_{\max}T_{\mathrm{confirm}}=0.004\ \mathrm{m}')+
        p('逆転後の参照移動量がL_c=4 mmに達するまで新方向は暫定扱い。その間に元の確立方向の力が戻れば、追加の2秒待ちなしに復帰する。4 mmは実測変位でも安全許容値でもない。')+
        note('方向ゲートによる速度0への投影は加速度クリップの後に行われる。したがって加速度上限は直前の候補計算に適用され、最終参照速度の全分岐について厳密な加速度保証を意味しない。後段には関節加速度・速度・位置制限がある。真の反転にも遅延が生じるため、実測の全往復で評価する。'))

    page('06 / 手先目標・DLS','XYZ位置タスクを5関節の速度へ変換する',
        p('今回の純Z試験ではXアドミッタンスを無効にし、O座標でX/Yを保持する。Xも有効な場合の一般形を先に示す。R₀は開始時のB→O回転。')+
        eq(r'p_{\mathrm{ref}}^O=p_{\mathrm{home}}^O+R_0(\delta x,0,0)^T+e_z\delta z')+
        eq(r'v_d^O=R_0(\dot{\delta x},0,0)^T+K_p e_{\mathrm{track}}^O,\qquad v_{d,z}=\frac{\delta z_k-\delta z_{k-1}}{\Delta t_c}+k_z e_{\mathrm{track},z}')+
        p('Kp=4 s⁻¹、Z成分の位置ゲインkz=1 s⁻¹。成分別速度上限を適用後、台車速度を差し引いてB座標のアーム速度v_armᴮを作る（10頁）。')+
        eq(r'J=\left[J_{p,i};J_{\omega,i}\right]_{i=1}^{5},\quad J_{p,i}=a_i\times(p_G-o_i),\quad J_{\omega,i}=a_i')+
        eq(r'\dot q_0=J_p^T(J_pJ_p^T+\lambda^2I_3)^{-1}v_{\mathrm{arm}}^B,\qquad J_p\in\mathbb{R}^{3\times5}')+
        p('上式は‖Jp q̇−v_arm‖²＋λ²‖q̇‖²を最小化する解。SVDの最小特異値σmin≤0.001 m、または関節余裕≤0.01 radなら停止。λ=0.001·max(1,4×0.001/σmin)。残り2自由度を姿勢補助に使う。V₀はJpの零空間基底（5×2）、e_Rは開始姿勢からのSO(3)誤差。')+
        eq(r'A=J_\omega V_0,\quad \omega_d=-4e_R,\quad \dot q=\dot q_0+V_0(A^TA+\lambda^2I_2)^{-1}A^T(\omega_d-J_\omega\dot q_0)')+
        p('全関節を共通倍率で縮小してURDF上限と0.03 rad/sを守る。DLS残差‖Jp q̇−v_arm‖>0.001 m/sなら停止。残差検査後にも次頁の指令制限が入り、FKフィードバックで追従する。')+
        note('5DoFなので任意の位置3自由度＋姿勢3自由度を完全に同時指定できない。位置を優先し、姿勢は零空間で改善しつつ別途0.01 radの姿勢監視を行う。'))

    page('07 / 関節指令・周期','DLS出力から既存位置軌道APIへ送るまで',
        p('DLS後に関節速度要求を1周期あたり0.15Δt_c rad/sまで変化させる。T_h=0.08 s先の軌道点を生成し、無把持試験で確認したサーボ遅れτ=0.04 sを補償する。')+
        eq(r'\dot q_s=\mathrm{clip}(\dot q,\dot q_{s,\mathrm{prev}}-0.15\Delta t_c,\dot q_{s,\mathrm{prev}}+0.15\Delta t_c)')+
        eq(r'q_{\mathrm{proposed}}=q_{\mathrm{nominal}}+\dot q_s\Delta t_c+\dot q_s(T_h+\tau)')+
        p('Vᵢ=min(URDF速度上限,0.03 rad/s)。前回要求からの変化幅と、実測qからの先読み幅を同時に守る。以下は終点の許容箱（各関節成分で計算）。始点にも同じ考え方で箱を作る。')+
        eq(r'L_i=\max(q_{\mathrm{prev},i}-V_i\Delta t_c,q_i-V_iT_h),\quad U_i=\min(q_{\mathrm{prev},i}+V_i\Delta t_c,q_i+V_iT_h)')+
        p('2点間の差o=q_end−q_startを、両方の位置箱と|oᵢ|≤VᵢT_hの共通範囲へ投影する。共通範囲が空なら停止。採択後はq_nominal=q_end−q̇_s(T_h+τ)として指令積分の飽和蓄積を防ぐ。')+
        table(['処理','今回の周期・上限'],[
            ['F/T受信とアドミッタンス更新','監査済み100 Hz、実際のセンサ時刻差Δtを使用'],
            ['アームDLS・軌道更新','50 Hz（Δt_c≈0.02 s）'],
            ['内部アドミッタンス積分','h≤0.005 s。独立した200 Hz ROSタイマーではない'],
            ['ros2_control/JTC更新','250 Hz（記録したサーボ応答証明による）'],
            ['台車用の到達余裕計算','0.5 sごとに別プロセスへ依頼。結果の鮮度上限1 s']])+ 
        note('指令はJointTrajectoryの位置2点を既存arm_controllerへ渡す。速度制御用の新しいcontrollerへ変更していない。50 Hzはシミュレーション時刻に基づき、GUIの実時間倍率とは別の値。'))

    page('08 / 上下可動余裕','IKで「あと何mm上下できるか」を調べる',
        p('現在の実測関節と把持点目標を使い、姿勢を保ったまま±Z方向へIKを試す。最大探索60 mm、粗探索5 mm、最初の失敗区間を1 mmで細分化する。')+
        eq(r'p_{\mathrm{target}}^B=R^T(p_{\mathrm{ref}}^O-o),\qquad R_{\mathrm{target}}^B=R^T R_0 R_{\mathrm{home}}^B')+
        eq(r'p_{\mathrm{probe}}^B=p_{\mathrm{target}}^B\pm h\,e_z,\qquad h=5,10,\ldots,60\ \mathrm{mm}')+
        p('IKは位置1 μm未満、姿勢10 μrad未満の残差、関節限界から0.01 rad、DLS特異点判定を満たすかを確認する。これらの数値精度は安全の10 mm許容とは別。')+
        eq(r'h_{\mathrm{up/down}}=\max(0,h_{\mathrm{last\ valid}}-5\ \mathrm{mm})')+
        p('最大60 mmまで到達しても、5 mmの余裕を引くため最大報告値は55 mm。関節可動域全体を厳密に証明する探索ではなく、局所IK分枝に基づく保守的な推定である。')+
        eq(r'\varepsilon=\Vert p_{\mathrm{target,now}}^B-p_{\mathrm{target,snapshot}}^B\Vert,\qquad h_{\mathrm{usable}}=\max(0,h_{\mathrm{stored}}-\varepsilon)')+
        p('結果待ちの間も目標変化量εを毎周期差し引く。推定結果が1秒を超えて古くなれば台車補助を停止する。')+
        eq(r'z_{\min}=-0.030\ \mathrm{m},\qquad z_{\max}=\delta z+\max(0,h_{\mathrm{up,usable}}-0.005\ \mathrm{m})')+
        p('上昇拡張モードは新鮮な局所余裕の範囲だけ参照上限を更新する。これにより初期±30 mmの設定から250 mmへ進めるが、積分値・開始高さをリセットしているわけではない。')+
        table(['候補水平移動','同じ把持点を保つための候補目標'],[
            ['Δx_B=0','停止したまま現在の可動余裕を確認'],
            ['Δx_B=−5 mm','p_targetᴮ − (−0.005,0,0)ᵀでIK'],
            ['Δx_B=＋5 mm','p_targetᴮ − (＋0.005,0,0)ᵀでIK']])+ 
        note('±5 mmは候補評価用の仮想移動であり、台車へ5 mmずつ位置指令を出す方式ではない。実際の台車には次頁の速度指令を出す。候補計算中もアームの力覚追従は継続する。'))

    page('09 / 台車補助','ヒステリシス、候補選択、減速・停止',
        p('参照Z速度が±1 μm/sを超えた方向を要求方向とする。補助開始後は、その不足を回復する方向を保持し、保持中の小さな力反転で上下判定を入れ替えない。')+
        table(['状態遷移','現在の判定'],[
            ['ARM_ONLY → BASE_ASSIST','要求方向の可動余裕h_dir&lt;15 mmが0.3秒継続'],
            ['BASE_ASSIST → ARM_ONLY','同じ方向のh_dir&gt;20 mmが0.3秒継続'],
            ['回復中の減速','h_dir&gt;20 mmとなった時点で減速を開始。0.3秒待ちまで定速移動しない']])+ 
        eq(r'\mathcal{C}=\{c:\ c\ \mathrm{valid},\ \Delta x_c\neq0,\ h_c\geq h_0+1\ \mathrm{mm}\},\quad c^*=\arg\max_{c\in\mathcal{C}}(h_c,-|\Delta x_c|)')+
        p('改善する候補だけを採用し、提案速度はsign(Δx*)×1 mm/s。候補がない／衝突許可がない場合は停止。回復中、移動予算による制動中、ARM_ONLYでは提案速度を0にする。')+
        eq(r'v_{b,k}=\mathrm{clip}(v_{\mathrm{proposal}},v_{b,k-1}-a_b\Delta t_c,v_{b,k-1}+a_b\Delta t_c),\quad a_b=0.005\ \mathrm{m/s^2}')+
        p('自身の実測平面移動量ℓを20 mm上限から引き、指令と実測の大きい方の速度uで停止距離と応答待ち距離を確保する。')+
        eq(r'\ell=\Vert S(p_{b,xy}-p_{b,xy,0})\Vert,\quad r=0.020-\ell,\quad u=\max(|v_{b,k-1}|,\Vert S v_{\mathrm{odom},xy}\Vert)')+
        eq(r'd_{\mathrm{reserve}}=\frac{u^2}{2a_b}+u(0.05+2\Delta t_c)')+
        p('r≤d_reserveなら減速をラッチし、その補助中は再加速で上限へ近づかない。u=0.001 m/s、Δt_c=0.02 sならd_reserve=0.10＋0.09=0.19 mm。')+
        note('予算制動は20 mmの実測停止監視を置き換えない。数値試験は合格しているが、今回の完走試行では余裕回復で先に停止したため、予算制動分岐の物理動作は未確認。'))

    page('10 / 台車とアームの同時制御','台車が動く速度成分をアーム目標から差し引く',
        p('台車補助の目的は姿勢・可動余裕の改善であり、把持点を台車と一緒に流すことではない。自身のodom実速度を使って、把持点へ生じる台車由来速度を差し引く。')+
        eq(r'\dot p^O=R\left(J_p\dot q+v_b^B+\omega_b^B\times p^B\right)')+
        eq(r'v_{\mathrm{arm}}^B=R^Tv_d^O-v_b^B-\omega_b^B\times p^B')+
        p('平面台車の場合は、B座標の差引き量が(vx−wz·pᵧ, vy＋wz·pₓ, 0)ᵀとなる。現在のZ補助の指令は(vx,0,0)であり、Y移動やヨー旋回は使わない。')+
        '<div class="worked"><b>数値例：世界に対して手先を真上へ動かす</b>'+p('R=I、目標手先速度v_d=(0,0,1.5) mm/s、台車実速度v_b=(1,0,0) mm/s、wz=0なら、')+
        eq(r'v_{\mathrm{arm}}^B=(-1,0,1.5)^T\ \mathrm{mm/s}')+
        p('アームは台車に対してXへ−1 mm/s動きつつZへ＋1.5 mm/s動く。結果として、手先の世界X速度は1−1=0となり、上昇追従を継続する。')+'</div>'+
        p('水平校正S=diag(sₓ,sᵧ)を使い、速度差引きには校正した実測odom速度を入れる。台車の送信値は校正倍率で割り戻す。')+
        eq(r'v_{x,\mathrm{cmd\ topic}}=\frac{v_{b,k}}{s_x},\qquad v_{y,\mathrm{cmd}}=0,\qquad w_{z,\mathrm{cmd}}=0')+
        table(['段階','単一writerを保つ既存トピック'],[
            ['フォロワー要求','/follower/base_cmd、/follower/arm_joint_cmd'],
            ['最終アーム出力','/follower/arm_controller/joint_trajectory ← actuator_interlock'],
            ['最終台車出力','/follower/mecanum_drive_controller/reference_unstamped ← rover_twist_relay_ign']],True)+
        p('実行中のROSグラフで各経路1 writerを確認。WHOLE_BODYやrotation_trackingの追加writerを併用しない。'))

    page('11 / リーダーの上下動','五次の速度ランプ＋定速区間',
        p('位置全体を単一の五次曲線で動かす方式ではなく、上昇・下降とも速度の加減速部分に五次関数を使い、その間を定速にする。リーダー台車は搬送中ゼロ指令。')+
        eq(r's(u)=10u^3-15u^4+6u^5,\qquad I(u)=\int_0^u s(a)\,da=2.5u^4-3u^5+u^6')+
        p('s′(u)=30u²(1−u)²の最大値が1.875（u=0.5）なので、以下のT_rで加速度上限を守る。Lは片道距離、T_cは定速区間時間。')+
        eq(r'v_c=\min(v_{\mathrm{set}},\sqrt{La_L/1.875}),\quad T_r=\frac{1.875v_c}{a_L},\quad T_c=\max(0,L/v_c-T_r)')+
        p('加速区間（0≤t&lt;T_r）：u=t/T_r。定速区間の位置は0.5v_cT_r＋v_c(t−T_r)。')+
        eq(r'z(t)=v_cT_r I(u),\qquad \dot z(t)=v_c s(u)')+
        p('減速区間：u=(t−T_r−T_c)/T_r。上下の符号は移動ベクトルの方向で付ける。')+
        eq(r'z(t)=0.5v_cT_r+v_cT_c+v_cT_r[u-I(u)],\qquad \dot z(t)=v_c[1-s(u)]')+
        p('L=0.25 m、v_set=0.0015 m/s、リーダーa_L=0.0012 m/s²ならT_r=2.34375 s、T_c=164.32292 s、片道は<b>2T_r＋T_c=169.01042秒</b>。上下2回に上端保持・フォロワー整定等を加え、実測搬送区間は355.58秒。')+
        note('リーダーのa_L=0.0012 m/s²と、フォロワー内部の候補加速度上限0.05 m/s²は別パラメータ。下降目標もリーダーだけへ与え、フォロワーへ下降量やタイミングを通知しない。')+
        p('流れ：接近・把持 → 静止力基準／ホームをラッチ → リーダー上昇 → 台車補助回復と把持保持を確認 → リーダー下降 → 局所整定 → 両機停止・把持保持・保存。GUIは停止・保存後30実秒で終了する。'))

    page('12 / 実測結果','1.5 mm/sの250 mm上下往復：追従と力',
        '<img class="plot" src="tracking.png">'+
        p('上：同じworld座標で開始位置からのZ変位を比較。中：3Dの両手先変位差と局所参照追従誤差を区別。下：測定Fz増分と駆動力。GTは評価・共通停止の監視に使い、フォロワーの目標生成・DLS・台車候補には使わない。')+
        eq(r'\Delta p_i^W(t)=p_i^W(t)-p_i^W(t_0),\qquad e_{\mathrm{follow}}(t)=\Vert\Delta p_F^W(t)-\Delta p_L^W(t)\Vert_2')+
        table(['項目','従来1.2 mm/s','今回1.5 mm/s'],[
            ['搬送区間のsimulation時間','439.416 s','355.580 s（約19.1%短縮）'],
            ['同区間の実時間','992.8 s','675.3 s（計算負荷にも依存）'],
            ['最大実測3D変位差','9.599 mm','9.722 mm'],
            ['今回の局所参照追従ノルム最大','—','0.369 mm']])+ 
        note('最大差の10 mm上限までの余裕は0.278 mm。今回の合格は1試行で、精度が改善したという結果ではない。標準速度1.2 mm/sと応答整形無効を維持し、1.5 mm/sは明示指定で使う。'))

    page('13 / 実測結果','台車補助中もアーム追従を継続する',
        '<img class="plot baseplot" src="base_assist.png">'+
        p('今回のフォロワー台車移動最大は11.380 mm。15 mm未満の可動余裕不足から補助が入り、余裕回復後に速度を0へ戻した。指令ゼロと実測odomの停止を別に確認し、アームの上下追従も継続した。')+
        table(['停止後・接触の記録','今回の結果'],[
            ['全有効搬送行の4指接触','すべて接触あり'],
            ['4指の法線力の全体範囲','10.447〜21.496 N（継承した8〜26 N帯内）'],
            ['上昇終端のZ変位','leader +249.995 mm / follower +244.945 mm'],
            ['往復後のZ残差','leader 約0 / follower −5.536 mm / object −2.813 mm'],
            ['終了時3D変位差','6.144 mm。完全一致へ戻ったという意味ではない']])+ 
        p('摩擦接触把持で完了し、停止後の把持維持も確認した。準備段階で安定把持を満たさず中止した別試行もある。その場合は支持台を残して搬送を開始していない。'))

    page('14 / 安全・再現','停止監視、実行方法、参照コード',
        table(['監視','現在の動作／基準'],[
            ['追従・姿勢','局所e_trackノルム10 mm、評価側の両手先変位差10 mm。姿勢誤差0.01 rad'],
            ['関節・DLS','関節余裕0.01 rad、位置タスク最小特異値0.001 m、DLS残差1 mm/s'],
            ['台車','実測平面移動20 mm、ヨー偏差0.002 rad、角速度0.002 rad/s、平面速度6 mm/s'],
            ['入力・接触','F/T欠測、時刻逆行・dt異常、把持不成立、接触破綻、衝突許可、IK候補不成立'],
            ['力・トルク','継承したsimulation用設定を使用。例：増分50 N / 15 N·m、絶対Z力100 N。実機定格ではない'],
            ['異常時','共通停止を要求し、台車0指令・アドミッタンス凍結・アームと把持保持'] ],True)+
        '<pre>cd ~/ros2_humble_ws\nsource /opt/ros/humble/setup.bash\nsource install/setup.bash\nexport PYTHONNOUSERSITE=1\nexport OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1\nros2 launch cooperative_transport_bringup compliance_z_round_trip.launch.py \\\n  z_distance_m:=0.250 speed_m_s:=0.0015 z_return_speed_m_s:=0.0015 \\\n  z_mass_kg:=2 z_damping_ns_m:=5 z_max_speed_m_s:=0.002 \\\n  z_acceleration_m_s2:=0.05 z_force_rate_limit_n_s:=0.01 \\\n  z_force_direction_confirmation:=true \\\n  headless:=false gui_nvidia_offload:=true keep_gui_open:=true</pre>'+
        p('<b>コード：</b>amir_compliance_control/ 配下のwrench.py、wrench_preprocessor.py、vertical_admittance.py、xyz_follower.py、xyz_kinematics.py、vertical_base_assist.py、arm_trajectory_bounds.py、xyz_leader.py、stroke_kinematics.py。起動プリセットはcooperative_transport_bringup/launch/compliance_z_round_trip.launch.py。詳細関数・行番号・SHA-256は同梱source_manifest.json。')+
        p('<b>証拠：</b>audits/z_force_response_20261128/ 内のqualified_result.json、summary.json、readonly_graph.json、final_tests.log、およびfull250_15_restore/trial/ のresult.json・experiment_policy.json・z_plot_summary.json・CSV・ソース保存。過去に実行した回帰テスト343件合格（今回のPDF作成のための再試験は行っていない）。')+
        note('残課題：1.5 mm/sの反復再現性、上昇中の傾きと最終残差、荷重分担・接触・重力の因果分離、移動予算制動分岐の物理確認。今回のX Gazebo再試験・実機検証は未実施。新しい安全閾値やURDF変更をこの資料作成で追加していない。'))

    stylesheet='''
    @page {size:A4;margin:18mm 16mm 18mm;}
    *{box-sizing:border-box}body{width:178mm;margin:0;color:#203144;font:10.2pt/1.52 'Noto Sans CJK JP',sans-serif;}
    .page{height:259mm;position:relative;break-after:page;padding-bottom:10mm;}
    .page:last-child{break-after:auto}.eyebrow{font-size:8pt;letter-spacing:.07em;color:#4e7289;border-top:3px solid #205e7d;padding-top:3mm;}
    h1{font-size:20pt;line-height:1.4;margin:4mm 0 5mm;color:#153b54;}p{margin:2.4mm 0;}
    .note{background:#f0f5f8;border-left:3px solid #247e96;padding:2.7mm 3.5mm;margin:3.2mm 0;font-size:9.3pt;}
    table{border-collapse:collapse;width:100%;font-size:9.25pt;margin:3mm 0;}td,th{border-bottom:1px solid #d7e1e9;padding:2mm 2.3mm;text-align:left;vertical-align:top;}th{background:#e8f0f5;color:#153b54;}td:first-child{width:32%;}table.small{font-size:8.7pt;}
    .equation{display:flex;align-items:center;gap:2mm;background:#f5f8fc;padding:2mm 3mm;margin:2.7mm 0;break-inside:avoid;}
    .formula{display:block;flex:1;min-width:0}.formula svg{display:block;max-width:100%;height:auto;}.eqno{font-size:8pt;color:#557083;white-space:nowrap;}
    .worked{border:1px solid #bdd5e2;padding:3mm;margin:4mm 0;font-size:9.7pt;}
    .footer{position:absolute;bottom:0;left:0;right:0;border-top:1px solid #cddde7;padding-top:2mm;display:flex;justify-content:space-between;font-size:7.5pt;color:#58738a;}
    .flow{text-align:center;margin:4mm 0}.flow div{border:1px solid #b7cfdf;border-radius:2mm;padding:2.5mm;background:#f7fafc;}.flow span{display:block;color:#568098;font-size:9pt;margin:1mm 0;}
    pre{white-space:pre-wrap;font:7.8pt/1.5 'DejaVu Sans Mono',monospace;background:#eef3f7;padding:3mm;border-radius:1mm;margin:3mm 0;}
    .plot{width:100%;max-height:124mm;object-fit:contain;display:block;margin:1mm auto 2mm;}.baseplot{max-height:130mm;}
    '''
    body=''.join('<section class="page"><div class="eyebrow">AMIR740 · CONTROL METHOD / '+chapter+'</div><h1>'+title+'</h1>'+content+'<div class="footer"><span>'+TITLE+' · '+DATE+'</span><span>'+str(i)+' / '+str(len(pages))+'</span></div></section>' for i,(chapter,title,content) in enumerate(pages,1))
    target=OUT/'control_method.html'
    layout_check='''<script>window.addEventListener('load',()=>{document.querySelectorAll('.page').forEach((page)=>{const footer=page.querySelector('.footer').getBoundingClientRect();const bottom=Math.max(...Array.from(page.children).filter(x=>!x.classList.contains('footer')).map(x=>x.getBoundingClientRect().bottom));page.setAttribute('data-overlap-px',Math.max(0,bottom-footer.top).toFixed(2));});});</script>'''
    target.write_text('<!doctype html><html lang="ja"><head><meta charset="utf-8"><title>'+TITLE+'</title><style>'+stylesheet+'</style></head><body>'+body+layout_check+'</body></html>')
    manifest=[]
    for path in sorted(set(inputs)):
        entry={'path':str(path.relative_to(ROOT)),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
        if path.suffix=='.py':
            entry['definitions']=[{'line':i,'definition':line.strip()} for i,line in enumerate(path.read_text().splitlines(),1) if line.lstrip().startswith(('def ','class '))]
        manifest.append(entry)
    (OUT/'source_manifest.json').write_text(json.dumps({'report_date':DATE,'formula_count':equation_count,'page_count':len(pages),'generator_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'sources':manifest},ensure_ascii=False,indent=2)+'\n')
    (OUT/'equations.tex').write_text('% Formula sources for the report; same order as PDF equation numbers.\n'+'\n\n'.join('% ('+str(i)+')\n\\[\n'+expression+'\n\\]' for i,expression in enumerate(formula_sources,1))+'\n')
    with tempfile.TemporaryDirectory(prefix='amir_control_pdf_') as profile:
        cmd=['google-chrome','--headless=new','--no-sandbox','--disable-gpu','--disable-dev-shm-usage',
             '--no-pdf-header-footer','--user-data-dir='+profile,'--print-to-pdf='+str(OUT/PDF_NAME),target.as_uri()]
        completed=subprocess.run(cmd,capture_output=True,text=True,timeout=60)
        (OUT/'render.log').write_text(completed.stdout+completed.stderr)
        if completed.returncode:raise RuntimeError('Chrome PDF render failed; inspect render.log')
        check=subprocess.run(cmd[:7]+['--dump-dom','--virtual-time-budget=1000',target.as_uri()],capture_output=True,text=True,timeout=30)
        import re
        overlaps=[float(v) for v in re.findall(r'data-overlap-px="([0-9.]+)"',check.stdout)]
        (OUT/'layout_check.json').write_text(json.dumps({'page_content_footer_overlap_px':overlaps},indent=2)+'\n')
        if len(overlaps)!=len(pages) or max(overlaps)>0.5:raise RuntimeError('Page content overlaps footer; inspect layout_check.json')
    assert (OUT/PDF_NAME).stat().st_size>10000
    print(json.dumps({'pdf':str(OUT/PDF_NAME),'pages_planned':len(pages),'equations':equation_count},ensure_ascii=False))


if __name__=='__main__':main()
