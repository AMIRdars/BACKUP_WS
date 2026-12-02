"""Generate vector block diagrams from the audited current implementation."""
import hashlib
import html
import json
from pathlib import Path
import subprocess

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
BASE = ROOT / 'src/humbleble_ws/amir_compliance_control/amir_compliance_control'
COMMON = '''
  graph [rankdir=TB, bgcolor="white", fontname="Noto Sans CJK JP", fontsize=19,
         labelloc=t, pad=.3, nodesep=.35, ranksep=.4, splines=polyline];
  node [shape=box, style="rounded,filled", fillcolor="#eaf2ff", color="#42638b",
        fontname="Noto Sans CJK JP", fontsize=12, margin=".14,.10"];
  edge [fontname="Noto Sans CJK JP", fontsize=10, color="#42638b", arrowsize=.7];
'''

diagrams = {
'01_system': r'''digraph system {
  graph [label="AMIR740：アーム先行・台車補助の全体構成\n現在の上下用launchを基準（追従指令はリーダーだけ）", size="16.5,11.7"];
  goal [label="操作者の搬送指令\n直前の設定：Z +250 mm → 開始高さへ下降"];
  lead [label="リーダー目標生成・アーム制御\n自分の関節・FK・odomを使用\n搬送中のリーダー台車指令はゼロ"];
  payload [label="共通搬送物・摩擦接触把持\nリーダーの運動が物体を介して相互作用力を発生", fillcolor="#fff0d7"];
  ft [label="フォロワ自身のF/T\nセンサ変換・静止基準・LPF\n有効な軸の相互作用力を取り出す"];
  adm [label="局所アドミッタンス\n力 → 速度 → 変位目標\n現在のZモード：Kz = 0、X/Yは位置保持"];
  track [label="手先位置フィードバック\np_ref − p_actual = e_track\n目標手先速度を生成"];
  alloc [label="アーム優先の運動配分\n実測台車速度成分を引く\nDLS → 5関節の位置軌道"];
  arm [label="安全ゲート → 最終単一writer\n既存arm_controller\nフォロワのアームが連続追従"];
  base_policy [label="姿勢・可動域の余裕から台車補助を判定\nZ：上下IK余裕と水平移動候補を比較\nX/Y搬送の配分は別モード（図3）", fillcolor="#e7f6ec"];
  base [label="同じ安全構成 → 最終単一writer\n既存mecanum_drive_controller\nZモード：必要時だけ低速X移動", fillcolor="#e7f6ec"];
  local [label="フォロワの実測関節角・速度＋自身のodom\nFK・座標変換 → p_actual、台車実速度"];
  monitor [label="共通の安全停止監視\n接触・F/T・関節・特異点・時刻・台車移動\n評価用GTの変位差監視はここだけ", fillcolor="#fdecec", color="#ad4b4b"];
  stop [label="異常時：両機停止・把持保持", fillcolor="#fdecec", color="#ad4b4b"];
  note [shape=note, label="情報境界\nリーダーの位置・速度・目標をフォロワへ送らない。\n物体GTは追従目標を生成せず、記録・評価・共通停止に限定。", fillcolor="#f4f4f4"];
  goal -> lead -> payload -> ft -> adm -> track -> alloc -> arm;
  arm -> payload [constraint=false, label="実運動・接触", color="#b17b22"];
  track -> base_policy [label="目標把持点"];
  local -> base_policy [label="自分の姿勢・可動域"];
  base_policy -> base -> payload [constraint=false];
  local -> track [constraint=false, label="実測位置の負帰還"];
  local -> alloc [constraint=false, label="実測台車速度"];
  arm -> local [style=dashed, constraint=false];
  base -> local [style=dashed, constraint=false];
  payload -> monitor [style=dashed, label="接触・反力・評価記録"];
  monitor -> stop [color="#ad4b4b"];
  stop -> lead [style=dashed, color="#ad4b4b", constraint=false];
  stop -> arm [style=dashed, color="#ad4b4b", constraint=false];
  stop -> base [style=dashed, color="#ad4b4b", constraint=false];
  {rank=same; arm; base; note;}
}''',
'02_current_z': r'''digraph vertical {
  graph [label="現在の上下追従：Fzアドミッタンス＋XYZ位置DLS＋水平台車補助\nO = follower/odom、B = follower/base_footprint（自機の座標系）", size="11.7,16.5"];
  ft [label="自分の手首F/T ＋ 関節角でのセンサ変換\n静止時の基準取得・8 Hz LPF\nF/T／軽量アドミッタンス更新：計測周期（約100 Hz）"];
  force [label="凍結した静止Fz基準との差\nΔFz = Fz_filtered − Fz_ref\n力変化率制限・反転確認・不感帯"];
  adm [label="Zアドミッタンス（Kz = 0）\nMz・v_dot + Dz・v = Fz_drive\n速度・加速度制限 → 積分 Δz\n力が消えると速度が減衰し、到達高さを保持"];
  home [label="静止把持後に一度だけラッチ\np_home^O、初期姿勢、Fz_ref\n移動中に再ラッチ・再tareしない", fillcolor="#f4f4f4"];
  reference [label="手先位置目標（現在の純Z設定）\np_ref^O = p_home^O + [0, 0, Δz]^T\nX/Yは開始時の把持位置を保持"];
  error [label="位置誤差の負帰還\ne_track = p_ref^O − p_actual^O"];
  velocity [label="50 Hzで手先速度を生成\nv_ff^O = (δp_adm[k] − δp_adm[k−1]) / Δt\nv_des^O = v_ff^O + Kp・e_track\nXY/Zごとの速度上限を適用"];
  compensation [label="実測台車運動を補償\nv_arm^B = R_OB^T・v_des^O − v_base_at_TCP^B\nv_base_at_TCP^B = [vx − wz・py, vy + wz・px, 0]^T"];
  dls [label="3×5位置ヤコビアンのDLS\nq_dot_primary = J^T (J J^T + λ² I)^−1 v_arm^B\n残り2自由度で姿勢残差を低減\n5DoFのため任意の6DoF姿勢追従は保証しない"];
  stream [label="関節速度・加速度・位置範囲を制限\n実測サーボ応答を用いた位置軌道ストリーミング\n既存JointTrajectory APIへ（新規指令先を追加しない）"];
  gate [label="安全ゲート → actuator_interlock\n各アーム／台車の最終指令先は単一writer\n異常時は両機停止・現在の把持を保持", fillcolor="#fdecec"];
  jtc [label="arm_controller（既存の位置API）\nros2_control：250 Hz"];
  arm [label="フォロワ実アーム・把持点\n共通搬送物から局所相互作用力を受ける", fillcolor="#fff0d7"];
  feedback [label="実測 q_actual ＋ 自分の台車odom\nURDFのFK：p_actual^B = FK(q_actual)\np_actual^O = t_OB + R_OB・p_actual^B"];
  reach [label="別ワーカでIK余裕を推定（約0.5秒ごと）\n現在位置／水平X候補 ±5 mmを比較\n同じ把持点・姿勢を保持して h_up、h_down を推定\n結果の陳腐化・候補無効も監視", fillcolor="#e7f6ec"];
  assist [label="水平台車補助（Zモード）\n必要方向の h < 15 mmが0.3秒継続で始動\nh > 20 mmで制動・回復後に停止\n余裕が改善する候補だけ採択\n最大1 mm/s、加速度5 mm/s²、移動上限20 mm", fillcolor="#e7f6ec"];
  drive [label="mecanum_drive_controller\nZモードの要求値：(vx, 0, 0)\n動作中もアーム追従を継続", fillcolor="#e7f6ec"];
  axis_note [shape=note, label="直前のlaunchの軸選択\nz_x_follow_enabled = false\nFyのアドミッタンス入力もゼロ\nXYZを位置タスクとして制御するが、\nFx/Fy/Fzすべてを力覚追従する設定ではない。", fillcolor="#f4f4f4"];
  ft -> force -> adm -> reference -> error -> velocity -> compensation -> dls -> stream -> gate -> jtc -> arm;
  home -> force [label="Fz_ref", constraint=false];
  home -> reference [label="p_home^O"];
  arm -> feedback [label="計測値"];
  arm -> ft [constraint=false, label="力覚フィードバック", color="#b17b22"];
  feedback -> error [constraint=false];
  feedback -> compensation [constraint=false, label="実測odom速度"];
  feedback -> reach [constraint=false];
  reference -> reach [label="把持点目標"];
  reach -> assist [label="IK候補・可動余裕", color="#43845a"];
  assist -> gate [label="base_cmd", color="#43845a"];
  gate -> drive -> feedback [constraint=false, color="#43845a"];
  {rank=same; home; force; axis_note;}
  {rank=same; dls; assist;}
  {rank=same; jtc; drive;}
}''',
'03_xy_mode': r'''digraph planar {
  graph [label="既存XY搬送モード：Xはアーム先行、Yは台車を主軸に配分\n上下用launchとは別モード。X/Y/Zの同時力覚追従を示す図ではない。", size="11.7,16.5"];
  ft [label="フォロワ自身のF/T\nセンサ座標変換・静止基準・LPF・有効軸選択"];
  adm [label="XYアドミッタンス\nMxy・Δp_ddot + Dxy・Δp_dot + Kxy・Δp = Fxy\n不感帯・速度／加速度／変位制限\n実行時のパラメータを使用"];
  reference [label="開始時基準 ＋ アドミッタンス変位\n自分のodomで現在ベース座標へ変換\n実測台車移動量を補正した手先目標"];
  track [label="実測FKとの差を負帰還\ne_track = p_ref − p_actual\n手先速度 = 目標変位の変化率 + Kp・e_track"];
  compensate [label="実測台車の並進・yaw速度を減算\nアームが受け持つ手先速度を算出\n台車の指令値を実速度の代用にしない"];
  dls [label="2×5のJ_xyでDLS → 5関節速度\n零空間で高さ・姿勢の残差を低減\n関節・高さ・姿勢・特異点を監視"];
  stream [label="関節制限・位置軌道ストリーミング\n既存JointTrajectory API"];
  gate [label="安全ゲート → 最終単一writer\nアームと台車の安全監視・共通停止", fillcolor="#fdecec"];
  arm [label="arm_controller → アーム実運動", fillcolor="#fff0d7"];
  base_policy [label="自分のFKによる e_arm = p_actual^B − p_home^B\nX：実測アーム偏差のヒステリシスで再中心化\nY：局所の目標手先速度＋偏差補正を台車へ優先配分\nARM_ONLYでは補助を無効化し、台車指令ゼロ", fillcolor="#e7f6ec"];
  drive [label="mecanum_drive_controller → 台車実運動\nXY速度の飽和・加速度ランプ\nアーム追従は停止しない", fillcolor="#e7f6ec"];
  fk [label="実測関節＋自分のodom\nFK・ベース座標変換・実測速度"];
  payload [label="リーダーと把持する共通搬送物\n物体を介した力がフォロワへ伝わる", fillcolor="#fff0d7"];
  note [shape=note, label="3種類の量は区別する\nΔp_adm：力から生成する変位目標\ne_track：目標と実測手先の差\ne_arm：基準アーム姿勢からの実測偏差\nZモードの台車始動はe_armでなくIK余裕 h を使用", fillcolor="#f4f4f4"];
  ft -> adm -> reference -> track -> compensate -> dls -> stream -> gate -> arm -> fk;
  fk -> reference [constraint=false, label="自分のodom"];
  fk -> track [constraint=false, label="実測位置の負帰還"];
  fk -> compensate [constraint=false, label="実測台車速度"];
  track -> base_policy [label="局所Y速度"];
  fk -> base_policy [constraint=false, label="実測e_arm"];
  base_policy -> gate [label="base_cmd", color="#43845a"];
  gate -> drive -> fk [constraint=false, color="#43845a"];
  arm -> payload [constraint=false];drive -> payload [constraint=false];
  payload -> ft [constraint=false, label="局所相互作用力", color="#b17b22"];
  {rank=same; dls; base_policy; note;}
  {rank=same; arm; drive;}
}'''
}

for name, body in diagrams.items():
    dot = body.replace('{', '{\n' + COMMON, 1)
    source = OUT / (name + '.dot')
    source.write_text(dot)
    for fmt in ('svg', 'pdf', 'png'):
        subprocess.run(['dot', '-T' + fmt, '-Gdpi=110', str(source), '-o', str(OUT / (name + '.' + fmt))], check=True)

pdf = OUT / 'AMIR740_追従制御_ブロック線図.pdf'
subprocess.run(['pdfunite', *(str(OUT / (name + '.pdf')) for name in diagrams), str(pdf)], check=True)
source_files = [BASE / n for n in ['xyz_follower.py', 'xyz_kinematics.py', 'vertical_admittance.py',
    'vertical_base_assist.py', 'strict_arm_only.py', 'arm_first_follower.py', 'arm_first_base.py',
    'wrench_preprocessor.py', 'safety.py', 'interlock.py']]
source_files += [ROOT / 'tools/z_admittance_trial.py', ROOT / 'tools/z_admittance_runtime.py',
    ROOT / 'src/humbleble_ws/cooperative_transport_bringup/launch/compliance_z_round_trip.launch.py']
manifest = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
(OUT / 'source_manifest.json').write_text(json.dumps(manifest, indent=2))

overview = '''flowchart TB
  L[リーダーへの搬送指令] --> LC[リーダーアーム制御]
  LC --> O[共通搬送物・把持接触]
  O --> F[フォロワ自身のF/T]
  F --> A[座標変換・基準差分・アドミッタンス]
  A --> P[手先位置目標 p_ref]
  P --> V[実測FKとの差から目標手先速度]
  V --> C[実測台車速度を減算]
  C --> J[DLS・5関節位置軌道]
  J --> S[安全ゲート・単一writer]
  S --> ARM[フォロワアーム]
  ARM --> O
  M[自分の関節・odom・FK] --> V
  M --> C
  M --> H[可動余裕・運動配分]
  P --> H
  H --> S
  S --> B[フォロワ台車の低速補助]
  B --> O
  ARM -. 計測 .-> M
  B -. 計測 .-> M
'''
(OUT / 'overview.mmd').write_text(overview)
sections = [
 ('01_system', '全体構成', 'リーダーの運動は共通搬送物を介してフォロワに伝わります。フォロワにはリーダー目標・位置・速度を送信しません。'),
 ('02_current_z', '現在の上下用コマンド', 'FzでZアドミッタンスを駆動し、X/Yは開始位置の保持と台車運動の補償に使います。Zの可動余裕に応じて台車が水平X方向に補助します。'),
 ('03_xy_mode', '既存のXY搬送モード', 'Xはアーム先行、Yは台車を主軸に配分する別の制御経路です。この図と上下用の図を、同時に有効な1個のXYZ力覚制御として扱わないでください。'),
]
body = ''.join(f'<h2>{html.escape(title)}</h2><p>{html.escape(note)}</p><p><a href="{name}.svg">SVGを開く</a> ／ <a href="{name}.pdf">PDF</a> ／ <a href="{name}.dot">編集用DOT</a></p><object type="image/svg+xml" data="{name}.svg"><img src="{name}.png"></object>' for name, title, note in sections)
page = '''<!doctype html><html lang="ja"><meta charset="utf-8"><title>AMIR740 制御ブロック線図</title>
<style>body{font:16px/1.75 sans-serif;color:#172a3d;max-width:1400px;margin:32px auto;padding:0 24px}object{width:100%;height:auto;min-height:1100px;border:1px solid #ddd}img{max-width:100%}pre{padding:16px;background:#eef3f8;white-space:pre-wrap}table{border-collapse:collapse}td,th{padding:10px;border:1px solid #ccc;text-align:left}</style>
<h1>AMIR740 追従制御のブロック線図</h1><p>2026-12-01 JST：現在の実コードを読んで作成。制御ソフトや設定の変更・シミュレーションの再実行は行っていません。</p>
<p><a href="AMIR740_追従制御_ブロック線図.pdf">3ページのPDFを開く</a> ／ <a href="overview.mmd">全体構成のMermaidソース</a> ／ <a href="source_manifest.json">参照コードとハッシュ</a></p>
<p>直前の <code>compliance_z_round_trip.launch.py</code> はXYZ位置タスクを制御しますが、力覚入力で自由移動する軸はZです。
<code>z_x_follow_enabled=false</code>、Y方向アドミッタンス入力もゼロです。既存XY搬送と現在のZ搬送を区別して示しています。</p>
<table><tr><th>量</th><th>意味</th></tr><tr><td>Δp_adm</td><td>局所相互作用力から生成する目標変位。実測変位ではありません。</td></tr>
<tr><td>e_track = p_ref − p_actual</td><td>同じ座標系にそろえた目標手先と実測手先の差。</td></tr>
<tr><td>e_arm = FK(q_actual) − p_home^B</td><td>自機ベース座標での、基準アーム位置からの実測偏差。XYモードのX再中心化で使用。</td></tr>
<tr><td>h_up、h_down</td><td>現在の把持点・姿勢を保って推定する上下方向のIK可動余裕。Zモードの台車始動判定で使用。</td></tr></table>
<p>追従用のFKと目標は自機のodom座標へそろえます。world物体GTは記録・評価・共通停止監視に限定し、フォロワの追従目標の生成には使いません。
5DoFアームのため、3位置＋任意3姿勢の完全な独立制御を保証する図ではありません。</p>
''' + body + '''<h2>数式と実装の対応（現在の純Z設定）</h2>
<pre>ΔFz = Fz_filtered − Fz_ref
Mz・v_dot + Dz・v = Fz_drive,  Kz = 0
Δz = ∫v dt（実装は離散積分・飽和・速度/加速度制限付き）
p_ref^O = p_home^O + [0, 0, Δz]^T
p_actual^O = t_OB + R_OB FK(q_actual)
e_track^O = p_ref^O − p_actual^O
v_des^O = (p_adm[k] − p_adm[k−1]) / Δt + Kp e_track^O（軸別飽和）
v_arm^B = R_OB^T v_des^O − [vx − wz py, vy + wz px, 0]^T
q_dot_primary = J_xyz^T (J_xyz J_xyz^T + λ² I)^−1 v_arm^B
→ 零空間で姿勢残差を低減 → 関節制限 → 位置軌道 → 安全ゲート → 既存controller</pre>
<p>v_desの送り項には、50 Hz周期中に実際に積分されたアドミッタンス変位の変化率を使います。
Fz_driveは不感帯と、指定時に有効となる力変化率制限・反転確認の影響を受けます。
そのため、Mz・v_dot + Dz・v の線形方程式だけで実装全体を表すものではありません。</p></html>'''
(OUT / 'index.html').write_text(page)
print(pdf)
