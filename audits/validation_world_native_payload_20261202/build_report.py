"""Report exact payload-parameter comparison and actual three-world checks."""
import hashlib
import html
import json
from pathlib import Path
import xml.etree.ElementTree as E

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
PKG=ROOT/'src/humbleble_ws/amir_transport_world'


def parameters(model):
    result={}
    for tag in ('static','self_collide','allow_auto_disable'):
        result[tag]=model.findtext(tag)
    for tag in ('visual','collision'):
        result[tag+'_size']=[float(v) for v in model.findtext(f'link/{tag}/geometry/box/size').split()]
    for name in ('ambient','diffuse'):
        result[name]=[float(v) for v in model.findtext('link/visual/material/'+name).split()]
    for tag in ('mass',*[f'inertia/{k}' for k in ('ixx','iyy','izz','ixy','ixz','iyz')]):
        result[tag]=float(model.findtext('link/inertial/'+tag))
    for tag in ('friction/ode/mu','friction/ode/mu2',*[f'contact/ode/{k}' for k in ('kp','kd','max_vel','min_depth')]):
        result[tag]=float(model.findtext('link/collision/surface/'+tag))
    return result


def main():
    native=parameters(E.parse(OUT/'reference_payload.sdf').getroot())
    comparison={};rows=[];gallery=[];summary={}
    for mode in ('avoid','over','regrasp'):
        model=E.parse(PKG/'worlds'/(mode+'.sdf')).find("world/model[@name='cooperative_payload']")
        actual=parameters(model)
        comparison[mode]={'all_parameters_equal':actual==native,'reference':native,'generated':actual,
            'pose':[float(v) for v in model.findtext('pose').split()]}
        assert actual==native
        case='robots_'+mode+'_native';r=json.loads((OUT/(case+'_result.json')).read_text());v=r['latest_status']['latest']
        assert r['passed'] and not r['remaining_owned_pids']
        summary[mode]={'passed':r['passed'],'payload_center_z_m':v['payload_z_m'],
            'payload_lowest_z_m':v['payload_lowest_z_m'],'remaining_owned_pids':r['remaining_owned_pids']}
        rows.append(f'<tr><td>{mode}</td><td>{v["payload_z_m"]:.9f}</td><td>{v["payload_lowest_z_m"]:.9f}</td><td>{r["passed"]}</td><td><a href="{case}_result.json">判定JSON</a> / <a href="{case}/scene_timeseries.csv">CSV</a></td></tr>')
        gallery.append(f'<h3>{mode}</h3><img src="{case}/gui.png" alt="Actual Gazebo {mode} window">')
    (OUT/'parameter_comparison.json').write_text(json.dumps(comparison,indent=2))
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2))
    prior=json.loads((ROOT/'audits/z_down_return_20261202/full376/trial/source_hashes.json').read_text())
    integrity={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest for name,digest in prior.items()}
    assert all(integrity.values())
    (OUT/'z_control_integrity.json').write_text(json.dumps(integrity,indent=2))
    changed=[]
    for before in sorted((OUT/'before').rglob('*')):
        if before.is_file() and before.read_bytes()!=(PKG/before.relative_to(OUT/'before')).read_bytes():
            changed.append(str((PKG/before.relative_to(OUT/'before')).relative_to(ROOT)))
    changed.append('src/humbleble_ws/amir_transport_world/test/fixtures/native_payload.sdf')
    command='''ros2 launch amir_transport_world validation_world.launch.py \\
  scenario:=avoid headless:=false gui_nvidia_offload:=true'''
    text=f'''<!doctype html><html lang="ja"><meta charset="utf-8"><title>検証ワールド・従来物体パラメータ統一</title>
<style>body{{font:16px/1.7 sans-serif;max-width:1100px;margin:30px auto;padding:16px;color:#203146}}table{{width:100%;border-collapse:collapse}}th,td{{padding:9px;border:1px solid #ccd}}pre{{background:#eef3f8;padding:18px;white-space:pre-wrap}}img{{max-width:100%}}a{{color:#17669a}}</style>
<h1>3検証ワールドを従来上下試験の物体へ統一</h1>
<p>avoid / over / regraspの全てで、従来の上下試験<code>compliance_z_lower_return.launch.py</code>の実行済みSDFにある物体パラメータへ合わせました。元の1 kg条件から、今回のユーザー指定による0.5 kg物体へ変更しています。</p>
<table><tr><th>項目</th><th>今回の設定（従来上下試験と一致）</th></tr><tr><td>可視・衝突のローカル寸法 [m]</td><td>1.20 × 0.03 × 0.08</td></tr><tr><td>姿勢</td><td>roll=π/2。overのみ試験の長手Yを維持するyaw=π/2を追加</td></tr><tr><td>worldでの寸法 [m]</td><td>avoid/regrasp: 1.20 × 0.08 × 0.03、over: 0.08 × 1.20 × 0.03</td></tr><tr><td>質量</td><td>0.5 kg</td></tr><tr><td>慣性 [kg m²]</td><td>Ixx=0.000304、Iyy=0.060267、Izz=0.060038、非対角0（元SDFの値を維持）</td></tr><tr><td>物体の摩擦</td><td>μ=μ2=10</td></tr><tr><td>物体の接触設定</td><td>kp=100000、kd=50、max_vel=0.01、min_depth=0.0001</td></tr><tr><td>初期中心Z / 全支持台上面Z</td><td>0.650 m / 0.635 m</td></tr></table>
<p>横倒しでworld鉛直厚さが0.03 mになるため、支持台上面=0.650−0.03/2=0.635 mとしています。開始・終了・持ち替え支持台を全てそろえ、初期浮上隙間は0です。物体XY、ロボットの待機配置、障害物、床・壁、ROS/URDF/controllerは変更していません。固定拘束・補助把持力は追加していません。</p>
<p><a href="reference_source.json">参照した実行済みSDFとSHA256</a> / <a href="reference_payload.sdf">参照物体モデル</a> / <a href="parameter_comparison.json">3ワールドのパラメータ一致確認</a>。モデルのlink名は既存ワールドのものを継続しています。</p>
<h2>検証結果</h2><p>pytest 12件合格、colcon集計13件でエラー/失敗0（起動ラッパー集計を含む）。fixtureとの比較で、質量・全慣性成分・可視/衝突寸法・摩擦・接触設定の一致と、姿勢を考慮した高さを確認しました。<a href="test.log">単体試験ログ</a>。</p>
<table><tr><th>world</th><th>実測中心Z [m]</th><th>実測下面Z [m]</th><th>GUI起動</th><th>記録</th></tr>{''.join(rows)}</table>
<p>支持台接触、物体XY保持、両機のjoint_states/F/T・各4 controller active、未要求のarm/base command writerなし、各base relay 1個、終了後の所有プロセス残存0を確認。<a href="runtime_checks.log">実行結果</a> / <a href="model/model_audit.json">実衝突形状・FK/IK監査</a>。初期AABB判定は連続経路や全自己衝突の証明ではありません。</p>
<p>既存上下試験の記録済み117ソースは全てハッシュ一致しています。<a href="z_control_integrity.json">確認結果</a>。従来の上下搬送そのものは今回再実行していません。</p>
<h2>実行</h2><p>既存GUIをCtrl+Cで終了し、従来どおり環境をsourceして再起動してください。</p><pre>{html.escape(command)}</pre><p>他の環境は<code>scenario:=over</code>または<code>scenario:=regrasp</code>です。</p>
<h2>変更ファイル</h2><ul>{''.join('<li>'+html.escape(f)+'</li>' for f in changed)}</ul>
<p>YAMLの物体パラメータ、回転を考慮した支持高さ、正確な元慣性値の出力、物体表面の接触設定をgeneratorへ反映し、3 SDFを再生成しました。監査もroll/pitch/yawを反映し、world GTの最下点記録は実測姿勢を継続して使います。</p>
<h2>未検証範囲</h2><p>このlaunchはワールド・静止2台配置の確認用です。物体パラメータの一致だけで、各ワールドでの接近・把持・搬送・持ち替え成功を認定していません。ワールドの物理刻み1 ms、ソルバ・床・支持台の設定は検証環境のままであり、従来Zワールド全体との物理条件の完全一致ではありません。overの障害物0.23 mに対して物体下面0.635 mは既に高く、持ち上げ必須課題にはなっていません。</p>
<h2>実GUI画像</h2>{''.join(gallery)}</html>'''
    (OUT/'index.html').write_text(text)
    print(OUT/'index.html')


if __name__=='__main__':main()
