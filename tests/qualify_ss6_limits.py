"""SS6.6 limit semantics and raw stress localization; no optional dependencies."""
import argparse
import copy
import json
import math
from pathlib import Path
import subprocess
from ss6_qualification_support import Qualification, ROOT
from membrane_qualification_models import tension, example
from plate_qualification_models import plate
from ss4.contracts import encode, digest, Refusal
from ss4.storage import Workspace
from ss4.engine import run_study
from ss4.dispatch import Workbench


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--binary', required=True)
    ap.add_argument('--output', required=True)
    args = ap.parse_args()
    with Qualification(args.binary, args.output, 'SS6.6') as q:
        frame = json.loads((ROOT/'examples/uniform_supported_span.json').read_text())
        frame['members'][0]['deflection_limit_m'] = 0
        membrane = tension()
        bending = plate(8, 4, length=2, thickness=.02, support='cantilever')
        bending['materials'][0]['poisson_ratio'] = 0
        bending['loads'] = [dict(id='couple',target='edge1',kind='edge_line',
                                components=[0,0,0,0,0,-1],pressure_pa=0)]
        for model in [membrane, bending]:
            model['panels'][0]['displacement_limit_m'] = 0
        for model in [frame, membrane, bending]:
            profile = model['profile']
            baseline = q.solve(model, profile+'_baseline')
            item = baseline['members'][0] if profile=='frame_2d' else baseline['panels'][0]
            displacement = item['max_chord_deflection_m'] if profile=='frame_2d' else item['max_relative_displacement_m']
            stress_ratio = max(item[k] for k in ['tension_utilization','compression_utilization','shear_utilization']) if profile=='frame_2d' else item['max_utilization']
            for factor in [.99,1,1.01,2]:
                for quantity in ['deflection','stress']:
                    value = copy.deepcopy(model)
                    if quantity=='deflection':
                        target = value['members'][0] if profile=='frame_2d' else value['panels'][0]
                        target['deflection_limit_m' if profile=='frame_2d' else 'displacement_limit_m'] = displacement/factor
                    else:
                        for material in value['materials']:
                            for key in ['allowable_tension_pa','allowable_compression_pa','allowable_shear_pa']:
                                material[key] *= stress_ratio/factor
                    result = q.solve(value, f'{profile}_{quantity}_{factor}')
                    item = result['members'][0] if profile=='frame_2d' else result['panels'][0]
                    ratio = (item['deflection_utilization' if profile=='frame_2d' else 'displacement_utilization']
                             if quantity=='deflection' else max(item[k] for k in ['tension_utilization','compression_utilization','shear_utilization']) if profile=='frame_2d' else item['max_utilization'])
                    q.close(ratio,factor)
                    q.check(item['limits_exceeded']==(ratio>1), 'Exceedance follows reported ratio >1')
                    q.check(result['status']=='ok','Exceeded limits remain accepted equilibrium')
                    q.rows.append(dict(case=profile+'_'+quantity,target_ratio=factor,reported_ratio=ratio,limits_exceeded=item['limits_exceeded']))
        # Exact analytical quantities along the member and plate, including interior extrema.
        r=q.solve(frame,'frame_interior_extremum')
        e=frame['materials'][0]['youngs_modulus_pa'];section=frame['sections'][0];inertia=section['width_m']*section['height_m']**3/12
        q.close(r['members'][0]['max_chord_deflection_m'],5*1000*2**4/(384*e*inertia))
        q.close(r['members'][0]['deflection_location_m'],1)
        q.rows.append(dict(case='frame_interior_chord_extremum',location_m=1))
        joined=example('two_panel');joined['panels'][1].update(displacement_reference_region='join_b',displacement_limit_m=.0003)
        r=q.solve(joined,'reference_relative_panel');p=r['panels'][1]
        q.check(p['relative_reference'] and p['max_relative_displacement_m']<p['max_displacement_m'],'Relative reference excludes joint translation')
        q.close(p['displacement_utilization'],p['max_relative_displacement_m']/.0003)
        q.rows.append(dict(case='reference_relative_displacement',absolute_m=p['max_displacement_m'],relative_m=p['max_relative_displacement_m']))
        for factor in [.99,1.01]:
            m=example('two_panel');m['attachments'][0]['force_limits']=[20000/factor,0,0]
            r=q.solve(m,'elastic_joint_'+str(factor));joint=r['attachments'][0]
            q.close(joint['utilization'][0],factor);q.check(joint['force_assessed'] and joint['limits_exceeded']==(factor>1),'Joint limit semantics')
            q.rows.append(dict(case='elastic_joint_limit',ratio=factor))
        m=example('two_panel');m['attachments'][0].update(kind='rigid',stiffness=[0,0,0]);r=q.solve(m,'exact_joint_unassessed')
        q.check(not r['attachments'][0]['force_assessed'],'Exact individual force is unassessed')
        q.rows.append(dict(case='exact_joint_unassessed'))
        # Singular raw peak is retained as sampled evidence, never called converged strength.
        peaks=[]
        for n in [4,8,16]:
            m=plate(n,n,support='cantilever');m['loads']=[dict(id='point',target='c',kind='nodal',components=[0,0,0,-1,0,0],pressure_pa=0)]
            r=q.solve(m,'point_corner_'+str(n));points=[p for cell in r['cells'] for p in cell['points']]
            peak=max(abs(v) for p in points for v in p['top_stress_pa']);peaks.append(peak)
            q.check(not r['mesh_accuracy_verified'],'No arbitrary/singular mesh accuracy claim')
            q.rows.append(dict(case='point_corner_raw_peak',mesh=[n,n],peak_pa=peak,assessment='sampled_not_strength'))
        q.check(max(peaks)>min(peaks)*1.05,'Refinement changes localized point peak')
        # Real saved studies, offline regional read, byte preservation and actual MCP catalog/call.
        ws=Workspace(q.root);ws.directory('models');raw=encode(bending);ws.publish('models/plate.json',raw)
        spec=dict(schema='structural_sim_study_v1',request_id='region',failure_policy='stop',cases=[dict(id='one',model_path='models/plate.json',model_sha256=digest(raw),load_factor=1)])
        run_study(ws,q.binary,encode(spec));app=Workbench(q.root,Path('/nonexistent/native'))
        before={str(p):digest(p.read_bytes()) for p in (q.root/'runs').rglob('*') if p.is_file()}
        arguments=dict(request_id='region',case_id='one',panel_id='panel',quantity='top_stress_pa',component=0,bounds=[.5,.25,1.5,.75])
        region=app.execute('read_field_region',arguments)
        q.check(region['sample_count']>0 and region['mesh_accuracy_verified'] is False,'Raw regional scope')
        for point in region['samples']:q.close(point['value'],-6/.02**2,.01)
        for bad in [dict(component=True),dict(bounds=[1,0,0,1]),dict(quantity='strength'),dict(panel_id='missing'),dict(bounds=[8,8,9,9])]:
            try:app.execute('read_field_region',{**arguments,**bad})
            except Refusal:q.check(True,'Region refusal')
            else:raise AssertionError('Invalid region accepted')
        command=[str(q.binary.parent/'structural_sim_workbench'),'--workspace',str(q.root),'mcp-stdio']
        messages=[dict(jsonrpc='2.0',id=1,method='initialize',params=dict(protocolVersion='2025-11-25',capabilities={},clientInfo=dict(name='ss6',version='1'))),dict(jsonrpc='2.0',method='notifications/initialized'),dict(jsonrpc='2.0',id=2,method='tools/list'),dict(jsonrpc='2.0',id=3,method='tools/call',params=dict(name='read_field_region',arguments=arguments))]
        response=subprocess.run(command,input=b''.join(encode(v) for v in messages),capture_output=True,timeout=30)
        q.check(response.returncode==0,'Real MCP process');replies=[json.loads(v) for v in response.stdout.splitlines()]
        q.check(any(t['name']=='read_field_region' and t['annotations']['readOnlyHint'] for t in replies[1]['result']['tools']),'Read-only MCP catalog')
        q.check(replies[2]['result']['structuredContent']==region,'MCP/dispatcher copied parity')
        q.check(before=={str(p):digest(p.read_bytes()) for p in (q.root/'runs').rglob('*') if p.is_file()},'Regional reads preserve all saved bytes')
        q.rows.append(dict(case='saved_field_region_cli_mcp',sample_count=region['sample_count'],peak=region['absolute_peak']))
        q.publish(dict(method='closed-form frame/plate fields; native threshold/refinement and saved-reader checks',singular_peaks='sampled only; no continuum-strength acceptance'))


if __name__=='__main__':main()
